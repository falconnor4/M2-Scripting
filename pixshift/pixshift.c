/* pixshift: opportunistic pixel shift for cameras without sensor shift.
 *
 * Magic Lantern can not tell the lens where to put its stabilizer group; it
 * can only switch IS on and off (half-shutter). So this module works in closed
 * loop: let IS move the image around, measure where each frame ended up, keep
 * only the ones that landed between the samples we already have, then fuse.
 *
 * With full-resolution LiveView, only a few frames fit in memory. In that case
 * they are kept on the card, and the image is rendered in strips.
 *
 * All the maths is in ps_core.c and ps_jpeg.c. License: GPL v2 or later.
 */

#include <module.h>
#include <dryos.h>
#include <bmp.h>
#include <menu.h>
#include <config.h>
#include <property.h>
#include <raw.h>
#include <shoot.h>
#include <lens.h>
#include <focus.h>
#include <fps.h>
#include <beep.h>
#include <powersave.h>
#include <string.h>
#include "ps_core.h"
#include "ps_jpeg.h"

#define MIN_FRAMES   4
#define WRITE_SIZE   (512 * 1024)
#define EVICT_SIZE   (256 * 1024)

static CONFIG_INT("pixshift.frames", cfg_frames, 16);
static CONFIG_INT("pixshift.dither", cfg_dither, 2);
static CONFIG_INT("pixshift.timeout", cfg_timeout, 120);
static CONFIG_INT("pixshift.delay", cfg_delay, 2);
static CONFIG_INT("pixshift.sources", cfg_sources, 0);
static CONFIG_INT("pixshift.format", cfg_format, 2);
static CONFIG_INT("pixshift.sharpen", cfg_sharpen, 5);
#define WANT_DNG  (cfg_format != 1)
#define WANT_JPEG (cfg_format != 0)
#define JPEG_QUALITY 95

enum { DITHER_OFF, DITHER_HOLD, DITHER_PULSE };

static volatile int running = 0;
static volatile int abort_req = 0;

/* ---------------------------------------------------------------- capture */

/* 0 = idle, 1 = requested, 2..3 = being written by EDMAC */
static volatile int cap_state = 0;
static void * volatile cap_ptr = 0;

static unsigned int pixshift_vsync(unsigned int ctx)
{
    if (cap_state == 0) return 0;

    if (!raw_lv_settings_still_valid())
    {
        /* video mode changed: a frame might not fit in our buffer any more */
        abort_req = 1;
        cap_state = 0;
        return 0;
    }

    switch (cap_state)
    {
        case 1:
            raw_lv_redirect_edmac(cap_ptr);     /* affects the next frame */
            cap_state = 2;
            break;
        case 2:
            cap_state = 3;
            break;
        case 3:
            cap_state = 0;                      /* certainly complete now */
            break;
    }
    return 0;
}

static int capture_frame(void * ptr)
{
    cap_ptr = ptr;
    cap_state = 1;
    for (int t = 0; cap_state && t < 5000; t += 10)
    {
        if (!lv) abort_req = 1;
        if (abort_req && cap_state == 1) cap_state = 0;
        msleep(10);
    }
    if (cap_state) { cap_state = 0; abort_req = 1; }
    return !abort_req;
}

/* EDMAC writes to RAM behind the CPU's back. The data cache is only 8K, so
 * reading a lot of unrelated memory throws out any stale (or dirty) lines;
 * unlike cache control functions, this works in every ML version.
 * Don't use memory that is a DMA target itself, unless it's the last use. */
static void evict_cache(const void * mem)
{
    const volatile uint32_t * p = CACHEABLE(mem);
    for (int i = 0; i < EVICT_SIZE / 4; i += 8) (void) p[i];
}

/* Other features that get in the way. They are switched off through the menu,
 * as scripts do, and restored at the end; missing entries are ignored. */
static struct { const char * menu, * entry; int always; int old; } conflicts[] =
{
    /* keeps all the memory allocated, even when not recording;
     * may also start recording on half-shutter */
    { "Movie", "RAW video", 1, 0 },
    /* these react to half-shutter, which we use for controlling IS */
    { "Customize buttons", "Half-Shutter", 0, 0 },          /* Crop mood: x10 zoom */
    { "LiveView zoom tweaks", "Zoom on HalfShutter", 0, 0 },
    { "Shoot", "Silent Picture", 0, 0 },
};

static void disable_conflicts()
{
    for (int i = 0; i < COUNT(conflicts); i++)
    {
        conflicts[i].old = 0;
        if (!conflicts[i].always && cfg_dither == DITHER_OFF) continue;
        int v = menu_get_value_from_script(conflicts[i].menu, conflicts[i].entry);
        if (v <= 0) continue;           /* already off, or not present */
        conflicts[i].old = v;
        menu_set_str_value_from_script(conflicts[i].menu, conflicts[i].entry, "OFF", 0);
    }
    /* RAW video frees its buffers from a background task */
    if (conflicts[0].old) msleep(2000);
}

static void restore_conflicts()
{
    for (int i = 0; i < COUNT(conflicts); i++)
        if (conflicts[i].old)
            menu_set_str_value_from_script(conflicts[i].menu, conflicts[i].entry, "ON", conflicts[i].old);
}

/* add all frame-sized pieces of this suite to the list */
static int add_slots(struct memSuite * suite, void ** slots, int count, int max, int frame_size)
{
    int size1 = (frame_size + 511) & ~511;
    struct memChunk * chunk = suite ? GetFirstChunkFromSuite(suite) : 0;
    while (chunk)
    {
        int size = GetSizeOfMemoryChunk(chunk);
        uint32_t start = (uint32_t) GetMemoryAddressOfMemoryChunk(chunk);
        uint32_t ptr = (start + 63) & ~63;
        size -= ptr - start;
        while (size >= size1 && count < max)
        {
            slots[count++] = (void *) ptr;
            ptr += size1;
            size -= size1;
        }
        chunk = GetNextMemoryChunk(suite, chunk);
    }
    return count;
}

/* everything needed for one picture */
static struct
{
    struct raw_info ri;
    struct ps_geom g;
    void * slots[PS_MAX_FRAMES];
    int target;                         /* how many frames we want */
    int frame_stride;                   /* in the temporary file */
    FILE * spill;                       /* temporary file, if frames don't fit in memory */
    struct ps_motion motion[PS_MAX_FRAMES];
    int n;                              /* how many frames we have */
    int tried;
    struct ps_render render;
    struct ps_plan plan;
    struct ps_jplan jplan;
    struct ps_color color;
    struct ps_jpeg jpeg;
} P;

static void progress(const char * what, int percent)
{
    powersave_prolong();                /* rendering may take minutes */
    bmp_printf(FONT_MED, 0, 60, "Pixel shift: %s %d%%  (MENU: cancel)      ", what, percent);
}

/* measure all windows; the outer ones only if the frame is otherwise useful */
static int measure(void * frame, struct ps_cells * ref, struct ps_cells * cur, int win, struct ps_motion * m)
{
    ps_extract_cells(&P.g, CACHEABLE(frame), win, cur);
    return ps_register(&ref[win], cur, &m->s[win]);
}

static const char * collect(uint16_t * cells_mem)
{
    struct ps_cells ref[PS_WINDOWS], cur;
    for (int w = 0; w < PS_WINDOWS; w++) ref[w].px = cells_mem + w * PS_CELLS_W * PS_CELLS_H;
    cur.px = cells_mem + PS_WINDOWS * PS_CELLS_W * PS_CELLS_H;

    static struct ps_shift centre[PS_MAX_FRAMES];
    memset(centre, 0, sizeof(centre));
    memset(P.motion, 0, sizeof(P.motion));
    P.n = P.tried = 0;

    int unusable = 0, rejected = 0, best_err = 0;
    int t0 = get_ms_clock();

    while (P.n < P.target && !abort_req && get_ms_clock() - t0 < cfg_timeout * 1000)
    {
        void * slot = P.slots[P.spill ? 0 : P.n];
        if (!capture_frame(slot)) break;
        evict_cache(cells_mem);
        P.tried++;

        struct ps_motion * m = &P.motion[P.n];
        int wanted = 1;
        if (P.n == 0)
        {
            for (int w = 0; w < PS_WINDOWS; w++) ps_extract_cells(&P.g, CACHEABLE(slot), w, &ref[w]);
        }
        else
        {
            int ok = measure(slot, ref, &cur, 1, m);
            int err = m->s[1].err;

            /* much worse match than usual: motion blur, or something moved */
            if (ok && best_err && err > best_err * 2 + 8) ok = 0;
            if (ok && (!best_err || err < best_err)) best_err = err;

            wanted = ok && ps_wanted(centre, P.n, &m->s[1], P.target, rejected);
            if (wanted)
                ok = wanted = measure(slot, ref, &cur, 0, m) && measure(slot, ref, &cur, 2, m) && ps_motion_ok(m);
            if (!ok) unusable++;
        }

        if (wanted)
        {
            if (P.spill && FIO_WriteFile(P.spill, slot, P.frame_stride) != P.frame_stride)
                return "Write error (card full?)";
            centre[P.n++] = m->s[1];
            rejected = 0;
        }
        else
        {
            rejected++;
            if (cfg_dither == DITHER_PULSE && rejected % 8 == 0)
            {
                /* parked in one place; release and restart the stabilizer */
                SW1(0, 300);
                SW1(1, 500);
            }
        }
        powersave_prolong();
        bmp_printf(FONT_MED, 0, 60, "Pixel shift: %d/%d frames (%d tried, %d unusable)  ",
            P.n, P.target, P.tried, unusable);
    }

    if (abort_req) return "Pixel shift cancelled";
    if (P.n < MIN_FRAMES) return "Not enough usable motion or detail";
    return 0;
}

/* ----------------------------------------------------------------- output */

struct output
{
    FILE * f;
    char name[100];
    uint8_t * buf;                      /* WRITE_SIZE bytes */
    int used;
    int ok;
};

static int out_open(struct output * o, const char * dir, int num, const char * ext)
{
    snprintf(o->name, sizeof(o->name), "%s/PSH_%04d.%s", dir, num, ext);
    o->used = 0;
    o->ok = 0;
    o->buf = fio_malloc(WRITE_SIZE);
    o->f = o->buf ? FIO_CreateFile(o->name) : 0;
    o->ok = o->f != 0;
    return o->ok;
}

static void out_flush(struct output * o)
{
    if (o->ok && o->used && FIO_WriteFile(o->f, o->buf, o->used) != o->used) o->ok = 0;
    o->used = 0;
}

static void out_close(struct output * o, int keep)
{
    if (o->f)
    {
        if (keep) out_flush(o);
        FIO_CloseFile(o->f);
        if (!keep || !o->ok) FIO_RemoveFile(o->name);
        o->f = 0;
    }
    if (o->buf) fio_free(o->buf);
    o->buf = 0;
}

static void shifts_at(int row, struct ps_shift * s)
{
    for (int k = 0; k < P.n; k++) ps_shift_at(&P.g, &P.motion[k], row, &s[k]);
}

/* Read the part of each frame needed for sensor lines y ... y + return value - 1.
 * All frames share the memory of a single one. */
static int load_strip(int y, const void * evict_mem)
{
    int share = P.ri.frame_size / P.n & ~63;
    int lines = share / P.g.pitch;
    int rows = (lines - 16) & ~(PS_BAND - 1);   /* filters and drift need some margin */
    if (rows < PS_BAND) return 0;

    struct ps_shift a[PS_MAX_FRAMES], b[PS_MAX_FRAMES];
    shifts_at(y, a);
    shifts_at(y + rows, b);

    for (int k = 0; k < P.n; k++)
    {
        int first = COERCE(y + (MIN(a[k].dy, b[k].dy) >> 8) - 4, 0, P.g.height - 1);
        int count = MIN(lines, P.g.height - first);
        void * buf = P.slots[0] + k * share;
        FIO_SeekSkipFile(P.spill, (int64_t) k * P.frame_stride + first * P.g.pitch, SEEK_SET);
        if (FIO_ReadFile(P.spill, buf, count * P.g.pitch) != count * P.g.pitch) return 0;
        P.render.data[k] = CACHEABLE(buf);
        P.render.first[k] = first;
    }
    evict_cache(evict_mem);
    return rows;
}

static void jpeg_flush(struct output * o)
{
    o->used = P.jpeg.out - o->buf;
    out_flush(o);
    P.jpeg.out = o->buf;
}

/* PS_BAND sensor lines -> 2 rows of JPEG blocks */
static void jpeg_band(struct output * o, int Y, int W, int8_t * planes)
{
    int8_t * py = planes, * cb = planes + 16 * W, * cr = cb + 4 * W;
    for (int y = Y; y < Y + PS_BAND * PS_SCALE; y += 16)
    {
        for (int i = 0; i < 16; i += 2)
        {
            const uint16_t * g0 = ps_render_green(&P.render, &P.jplan, y + i, 0);
            const uint16_t * g1 = ps_render_green(&P.render, &P.jplan, y + i + 1, 1);
            const uint16_t * r = ps_render_rb(&P.render, &P.jplan, 0, (y + i) / 2);
            const uint16_t * b = ps_render_rb(&P.render, &P.jplan, 1, (y + i) / 2);
            ps_color_rows(&P.color, g0, g1, r, b, W, py + i * W, py + (i + 1) * W, cb + i / 2 * W / 2, cr + i / 2 * W / 2);
        }
        for (int x = 0; x < W; x += 16)
        {
            int16_t by[4][64], bb[64], br[64];
            if (P.jpeg.out - o->buf > WRITE_SIZE - PS_JPEG_MCU_MAX) jpeg_flush(o);
            ps_jpeg_get_mcu(py, cb, cr, W, x, by, bb, br);
            ps_jpeg_mcu(&P.jpeg, by, bb, br);
        }
    }
}

static void get_white_balance(int * gain_r, int * gain_b, int16_t * line_buf)
{
    int kelvin = 0;
    switch (lens_info.wb_mode)
    {
        case WB_SUNNY:       kelvin = 5200; break;
        case WB_SHADE:       kelvin = 7000; break;
        case WB_CLOUDY:      kelvin = 6000; break;
        case WB_TUNGSTEN:    kelvin = 3200; break;
        case WB_FLUORESCENT: kelvin = 4000; break;
        case WB_FLASH:       kelvin = 6000; break;
        case WB_KELVIN:      kelvin = lens_info.kelvin; break;
    }
    if (kelvin < 2000)
    {
        /* auto (or custom): from the last captured frame, which is still in memory */
        int m[3];
        ps_channel_means(&P.g, CACHEABLE(P.slots[0]), P.ri.black_level, P.ri.white_level, line_buf, m);
        kelvin = ps_auto_kelvin(P.ri.color_matrix1, m[0], m[1], m[2]);
    }
    ps_wb_from_kelvin(P.ri.color_matrix1, kelvin, gain_r, gain_b);
}

static const char * render_all(void * work, int8_t * planes, int num, int * W, int * H, int * gap)
{
    static struct output dng, jpg;
    memset(&dng, 0, sizeof(dng));
    memset(&jpg, 0, sizeof(jpg));

    struct ps_area area;
    if (!ps_find_area(&P.g, P.motion, P.n, &area)) return "Too much motion";
    *W = area.w * PS_SCALE;
    *H = area.h * PS_SCALE;

    int gain_r, gain_b;
    get_white_balance(&gain_r, &gain_b, work);
    ps_render_init(&P.render, &P.g, &area, P.n, work);

    const char * msg = "Can't create file";
    const char * dir = get_dcim_dir();
    if (WANT_DNG && !out_open(&dng, dir, num, "DNG")) goto end;
    if (WANT_JPEG && !out_open(&jpg, dir, num, "JPG")) goto end;

    if (WANT_DNG)
    {
        struct ps_dng_info d = {
            .width = *W, .height = *H,
            .black = P.ri.black_level, .white = P.ri.white_level, .cfa = P.ri.cfa_pattern,
            .color_matrix = P.ri.color_matrix1, .gain_r = gain_r, .gain_b = gain_b,
            .model = camera_model,
            .iso = raw2iso(lens_info.raw_iso),
            .aperture_x10 = lens_info.aperture,
            .focal_mm = lens_info.focal_len,
        };
        int tvr = get_current_shutter_reciprocal_x1000();
        if (tvr > 0) d.shutter_us = 1000000000 / tvr;
        ps_dng_header(&d, dng.buf);
        dng.used = PS_DNG_HEADER_SIZE;
    }
    if (WANT_JPEG)
    {
        ps_color_init(&P.color, P.ri.color_matrix1, gain_r, gain_b, P.ri.black_level, P.ri.white_level);
        P.jpeg.out = jpg.buf;
        ps_jpeg_begin(&P.jpeg, *W, *H, JPEG_QUALITY);
    }

    int row_size = *W / 8 * 14;
    int loaded = 0;
    *gap = 0;
    if (!P.spill)
    {
        for (int k = 0; k < P.n; k++) { P.render.data[k] = CACHEABLE(P.slots[k]); P.render.first[k] = 0; }
        loaded = area.h;
    }

    for (int y = 0; y < area.h; y += PS_BAND)
    {
        msg = "Pixel shift cancelled";
        if (abort_req) goto end;
        progress("rendering", y * 100 / area.h);

        if (y >= loaded)
        {
            int rows = load_strip(area.y0 + y, work);
            msg = "Error reading temporary file";
            if (!rows) goto end;
            loaded = y + rows;
        }

        struct ps_shift s[PS_MAX_FRAMES];
        shifts_at(area.y0 + y + PS_BAND / 2, s);
        msg = "Planning error";

        if (WANT_DNG)
        {
            if (!ps_make_plan(P.ri.cfa_pattern, s, P.n, 0, &P.plan)) goto end;
            *gap = MAX(*gap, P.plan.worst);
            for (int i = 0; i < PS_BAND * PS_SCALE; i++)
            {
                if (dng.used + row_size > WRITE_SIZE) out_flush(&dng);
                ps_pack_line_dng(ps_render_row(&P.render, &P.plan, y * PS_SCALE + i), *W, dng.buf + dng.used);
                dng.used += row_size;
            }
        }
        if (WANT_JPEG)
        {
            if (!ps_make_jplan(P.ri.cfa_pattern, s, P.n, cfg_sharpen * 10, &P.jplan)) goto end;
            jpeg_band(&jpg, y * PS_SCALE, *W, planes);
        }
        msg = "Write error (card full?)";
        if ((WANT_DNG && !dng.ok) || (WANT_JPEG && !jpg.ok)) goto end;
    }

    if (WANT_JPEG)
    {
        jpeg_flush(&jpg);
        ps_jpeg_end(&P.jpeg);
        jpeg_flush(&jpg);
    }
    out_flush(&dng);
    msg = (WANT_DNG && !dng.ok) || (WANT_JPEG && !jpg.ok) ? "Write error (card full?)" : 0;

end:
    out_close(&dng, !msg);
    out_close(&jpg, !msg);
    return msg;
}

/* DNG code may modify the buffers, so this comes last */
static const char * save_sources(int num)
{
    for (int k = 0; k < P.n && !abort_req; k++)
    {
        char filename[100];
        progress("source frames", k * 100 / P.n);
        snprintf(filename, sizeof(filename), "%s/PS%04d%02d.DNG", get_dcim_dir(), num, k);
        struct raw_info src = P.ri;
        src.buffer = P.slots[P.spill ? 0 : k];
        if (P.spill)
        {
            FIO_SeekSkipFile(P.spill, (int64_t) k * P.frame_stride, SEEK_SET);
            if (FIO_ReadFile(P.spill, src.buffer, P.frame_stride) != P.frame_stride) return "Error reading temporary file";
        }
        if (!save_dng(filename, &src)) return "Source frame write error";
    }
    return 0;
}

static int next_number()
{
    for (int num = 1; num < 9999; num++)
    {
        char a[100], b[100];
        snprintf(a, sizeof(a), "%s/PSH_%04d.DNG", get_dcim_dir(), num);
        snprintf(b, sizeof(b), "%s/PSH_%04d.JPG", get_dcim_dir(), num);
        if (!is_file(a) && !is_file(b)) return num;
    }
    return 9999;
}

static void pixshift_task()
{
    if (running) return;
    running = 1;
    abort_req = 0;

    const char * msg = 0;
    struct memSuite * suite1 = 0, * suite2 = 0;
    void * work = 0, * planes = 0;
    char spill_name[100];
    int sw1 = 0, raw_on = 0;
    memset(&P, 0, sizeof(P));

    msleep(cfg_delay * 1000 + 500);     /* let menus close and vibrations settle */

    if (!lv || lens_info.job_state) msg = "Pixel shift needs LiveView";
    else if (RECORDING) msg = "Stop recording first";
    else if (menu_get_value_from_script("Expo", "Dual ISO") > 0) msg = "Turn off Dual ISO first";
    if (msg)
    {
        NotifyBox(3000, "%s", msg);
        running = 0;
        return;
    }

    raw_lv_request();                   /* before RAW video releases it, to avoid a restart */
    raw_on = 1;
    disable_conflicts();

    if (!raw_update_params()) { msg = "Raw error"; goto end; }

    P.ri = raw_info;
    if (P.ri.bits_per_pixel != 14 || (P.ri.width & 7) || P.ri.pitch != P.ri.width / 8 * 14)
    {
        msg = "Unsupported raw format";
        goto end;
    }
    P.g = (struct ps_geom) {
        .width = P.ri.width, .height = P.ri.height, .pitch = P.ri.pitch,
        .x1 = P.ri.active_area.x1, .y1 = P.ri.active_area.y1,
        .x2 = P.ri.active_area.x2, .y2 = P.ri.active_area.y2,
        .cfa = P.ri.cfa_pattern,
    };
    P.frame_stride = (P.ri.frame_size + 511) & ~511;
    P.target = cfg_frames;

    if (cfg_dither != DITHER_OFF)
    {
        /* before taking all the memory, as that may lock the shutter button;
         * the stabilizer needs some time to spin up */
        sw1 = 1;
        SW1(1, 1000);
    }

    /* Small buffers first, as the frame buffers will take everything that's
     * left. Registration and rendering share the same memory. */
    int work_size = MAX(PS_CELLS_W * PS_CELLS_H * 2 * (PS_WINDOWS + 1), ps_render_mem(&P.g, PS_MAX_FRAMES));
    work = fio_malloc(work_size);
    planes = fio_malloc(P.g.width * PS_SCALE * 24);
    void * reserve1 = fio_malloc(WRITE_SIZE);       /* for the output files */
    void * reserve2 = fio_malloc(WRITE_SIZE);
    int count = 0;
    if (work && planes)
    {
        suite1 = srm_malloc_suite(0);
        count = add_slots(suite1, P.slots, 0, P.target, P.ri.frame_size);
        if (count < P.target && !lens_info.job_state)
        {
            suite2 = shoot_malloc_suite(0);
            count = add_slots(suite2, P.slots, count, P.target, P.ri.frame_size);
        }
    }
    if (reserve1) fio_free(reserve1);
    if (reserve2) fio_free(reserve2);
    if (!count) { msg = "Not enough memory"; goto end; }

    int num = next_number();

    /* 32K units; assume 0.75 bytes per pixel for JPEG */
    int mpix = P.g.width * P.g.height / 32768 * PS_SCALE * PS_SCALE;
    int need = (WANT_DNG ? mpix * 7 / 4 : 0) + (WANT_JPEG ? mpix * 3 / 4 : 0) + 100;
    int frames_size = P.frame_stride / 32768 * P.target;
    if (count < P.target) need += frames_size;
    if (cfg_sources) need += frames_size;
    if (get_free_space_32k(get_shooting_card()) < need) { msg = "Not enough space on card"; goto end; }

    if (count < P.target)
    {
        snprintf(spill_name, sizeof(spill_name), "%s/PSHIFT.TMP", get_dcim_dir());
        P.spill = FIO_CreateFile(spill_name);
        if (!P.spill) { msg = "Can't create temporary file"; goto end; }
    }

    int t0 = get_ms_clock();
    msg = collect(CACHEABLE(work));
    int t1 = get_ms_clock();
    if (sw1) { SW1(0, 0); sw1 = 0; }

    /* no longer needed, and it takes a lot of memory bandwidth */
    raw_lv_release();
    raw_on = 0;
    msleep(500);
    if (msg) goto end;
    beep();                             /* camera may be moved now */

    if (P.spill)
    {
        /* reopen for reading */
        FIO_CloseFile(P.spill);
        P.spill = FIO_OpenFile(spill_name, O_RDONLY | O_SYNC);
        if (!P.spill) { FIO_RemoveFile(spill_name); msg = "Error reading temporary file"; goto end; }
    }

    int W = 0, H = 0, gap = 0;
    msg = render_all(CACHEABLE(work), CACHEABLE(planes), num, &W, &H, &gap);
    int t2 = get_ms_clock();
    if (!msg && cfg_sources) msg = save_sources(num);

    if (!msg)
    {
        /* gap: distance from the worst output pixel to a real sample */
        char gap_msg[32] = "";
        if (WANT_DNG) snprintf(gap_msg, sizeof(gap_msg), ", largest gap 0.%02d px", MIN(gap * 100 / 256, 99));
        NotifyBox(10000, "PSH_%04d: %dx%d, %d MP\n%d frames (%d tried)%s\ncapture %ds, render %ds",
            num, W, H, W * H / 1000000, P.n, P.tried, gap_msg, (t1 - t0) / 1000, (t2 - t1) / 1000);
    }

end:
    if (sw1) SW1(0, 0);
    if (raw_on) raw_lv_release();
    msleep(500);                        /* no DMA into memory we're about to free */
    if (P.spill)
    {
        FIO_CloseFile(P.spill);
        FIO_RemoveFile(spill_name);
    }
    /* don't leave dirty cache lines in memory that somebody else will use */
    if (P.slots[0]) evict_cache(P.slots[0]);
    if (work) fio_free(work);
    if (planes) fio_free(planes);
    if (suite2) shoot_free_suite(suite2);
    if (suite1) srm_free_suite(suite1);
    restore_conflicts();
    beep();
    if (msg) NotifyBox(5000, "%s", msg);
    running = 0;
}

static unsigned int pixshift_keypress(unsigned int key)
{
    if (!running) return 1;
    switch (key)
    {
        case MODULE_KEY_PRESS_SET:
        case MODULE_KEY_MENU:
        case MODULE_KEY_PLAY:
        case MODULE_KEY_TRASH:
            abort_req = 1;
            return 0;
        case MODULE_KEY_PRESS_ZOOMIN:   /* would change the raw geometry */
            return 0;
    }
    return 1;
}

/* ------------------------------------------------------------------- menu */

static MENU_UPDATE_FUNC(start_update)
{
    if (running)
        MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Already running.");
    else if (!lv)
        MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Requires LiveView.");
    else if (!is_manual_focus())
        MENU_SET_WARNING(MENU_WARN_ADVICE, "Use manual focus, or half-shutter will refocus every time.");
    else if (raw_capture_info.binning_x + raw_capture_info.skipping_x != 1
          || raw_capture_info.binning_y + raw_capture_info.skipping_y != 1)
        MENU_SET_WARNING(MENU_WARN_ADVICE, "Not a 1:1 mode. For 72 MP: Crop mode 1:1, preset Full-Res LV.");
}

static MENU_UPDATE_FUNC(main_update)
{
    start_update(entry, info);
    if (raw_info.width > 0 && raw_info.width < 8192)
        MENU_SET_RINFO("%d MP", (raw_info.active_area.x2 - raw_info.active_area.x1) / 100
            * (raw_info.active_area.y2 - raw_info.active_area.y1) / 100 * PS_SCALE * PS_SCALE / 100);
}

static struct menu_entry pixshift_menu[] =
{
    {
        .name = "Pixel shift",
        .select = menu_open_submenu,
        .update = main_update,
        .help = "2x resolution photo from many raw LiveView frames, moved by lens IS.",
        .help2 = "Static scenes only. M mode, manual focus, IS lens, fast shutter.",
        .children = (struct menu_entry[]) {
            {
                .name = "Take picture",
                .select = run_in_separate_task,
                .priv = pixshift_task,
                .update = start_update,
                .help = "Capture, align, fuse and save. MENU cancels.",
            },
            {
                .name = "Frames",
                .priv = &cfg_frames,
                .min = MIN_FRAMES,
                .max = PS_MAX_FRAMES,
                .help = "Frames to fuse. More: cleaner and sharper, but slower.",
                .help2 = "If they don't fit in memory, they are kept on the card meanwhile.",
            },
            {
                .name = "File format",
                .priv = &cfg_format,
                .max = 2,
                .choices = CHOICES("DNG", "JPEG", "DNG+JPEG"),
                .help = "Raw, ready-to-use, or both. JPEG uses Canon white balance setting.",
            },
            {
                .name = "JPEG sharpening",
                .priv = &cfg_sharpen,
                .max = 10,
                .help = "5: fine detail gets back the contrast lost to pixel size.",
            },
            {
                .name = "IS dither",
                .priv = &cfg_dither,
                .max = 2,
                .choices = CHOICES("OFF", "Hold", "Pulse"),
                .help = "How to get some motion out of the lens stabilizer:",
                .help2 = "Don't touch IS: handheld, or motion from elsewhere.\n"
                         "Keep half-shutter pressed, let IS drift.\n"
                         "Also restart IS when it gets stuck in one place.\n",
            },
            {
                .name = "Time limit",
                .priv = &cfg_timeout,
                .min = 5,
                .max = 300,
                .unit = UNIT_TIME,
                .help = "Stop looking for useful frames after this time.",
            },
            {
                .name = "Start delay",
                .priv = &cfg_delay,
                .max = 10,
                .unit = UNIT_TIME,
                .help = "Let the tripod settle after closing the menu.",
            },
            {
                .name = "Save source frames",
                .priv = &cfg_sources,
                .max = 1,
                .help = "Also save each frame as DNG, for fusing on a computer.",
            },
            MENU_EOL,
        },
    },
};

static unsigned int pixshift_init()
{
    menu_add("Shoot", pixshift_menu, COUNT(pixshift_menu));
    return 0;
}

static unsigned int pixshift_deinit()
{
    return 0;
}

MODULE_INFO_START()
    MODULE_INIT(pixshift_init)
    MODULE_DEINIT(pixshift_deinit)
MODULE_INFO_END()

MODULE_CBRS_START()
    MODULE_CBR(CBR_VSYNC, pixshift_vsync, 0)
    MODULE_CBR(CBR_KEYPRESS, pixshift_keypress, 0)
MODULE_CBRS_END()

MODULE_CONFIGS_START()
    MODULE_CONFIG(cfg_frames)
    MODULE_CONFIG(cfg_dither)
    MODULE_CONFIG(cfg_timeout)
    MODULE_CONFIG(cfg_delay)
    MODULE_CONFIG(cfg_sources)
    MODULE_CONFIG(cfg_format)
    MODULE_CONFIG(cfg_sharpen)
MODULE_CONFIGS_END()
