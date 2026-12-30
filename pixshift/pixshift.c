/* pixshift: opportunistic pixel shift for cameras without sensor shift.
 *
 * Magic Lantern can not tell the lens where to put its stabilizer group; it
 * can only switch IS on and off (half-shutter). So this module works in closed
 * loop: let IS move the image around, measure where each frame ended up, keep
 * only the ones that landed between the samples we already have, then fuse.
 *
 * All the maths is in ps_core.c. License: GPL v2 or later.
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
#include <string.h>
#include "ps_core.h"

#define MIN_FRAMES   4
#define WRITE_SIZE   (512 * 1024)
#define EVICT_SIZE   (256 * 1024)

static CONFIG_INT("pixshift.frames", cfg_frames, 16);
static CONFIG_INT("pixshift.dither", cfg_dither, 2);
static CONFIG_INT("pixshift.timeout", cfg_timeout, 30);
static CONFIG_INT("pixshift.delay", cfg_delay, 2);
static CONFIG_INT("pixshift.sources", cfg_sources, 0);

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
 * unlike cache control functions, this works in every ML version. */
static void evict_cache(const void * mem)
{
    const volatile uint32_t * p = CACHEABLE(mem);
    for (int i = 0; i < EVICT_SIZE / 4; i += 8) (void) p[i];
}

/* add all frame-sized pieces of this suite to the list */
static int add_slots(struct memSuite * suite, void ** slots, int count, int max, int frame_size)
{
    int size1 = (frame_size + 255) & ~255;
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

/* Collects frames in slots[0 .. return value - 1] */
static int collect(const struct ps_geom * g, void ** slots, int target,
                   uint16_t * cells_mem, struct ps_shift * shifts)
{
    struct ps_cells ref = { .px = cells_mem };
    struct ps_cells cur = { .px = cells_mem + PS_CELLS_W * PS_CELLS_H };

    if (!capture_frame(slots[0])) return 0;
    evict_cache(cells_mem);
    ps_extract_cells(g, CACHEABLE(slots[0]), &ref);
    shifts[0].dx = shifts[0].dy = shifts[0].err = 0;

    int n = 1, tried = 1, unaligned = 0, rejected = 0, best_err = 0;
    int t0 = get_ms_clock();

    while (n < target && !abort_req && get_ms_clock() - t0 < cfg_timeout * 1000)
    {
        if (!capture_frame(slots[n])) break;
        evict_cache(cells_mem);
        ps_extract_cells(g, CACHEABLE(slots[n]), &cur);
        tried++;

        struct ps_shift s;
        int ok = ps_register(&ref, &cur, &s);
        if (!ok) unaligned++;

        /* much worse match than usual: motion blur, or something moved */
        if (ok && best_err && s.err > best_err * 2 + 8) ok = 0;
        if (ok && (!best_err || s.err < best_err)) best_err = s.err;

        if (ok && ps_wanted(shifts, n, &s, target, rejected))
        {
            shifts[n++] = s;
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
        bmp_printf(FONT_MED, 0, 60, "Pixel shift: %d/%d frames (%d tried, %d unusable)  ",
            n, target, tried, unaligned);
    }
    return n;
}

/* ----------------------------------------------------------------- output */

static int save_result(struct ps_render * r, const struct ps_plan * plan, const struct raw_info * ri, char * filename)
{
    int W = plan->w * 2, H = plan->h * 2;
    int row_size = W / 8 * 14;
    int ok = 0;

    uint8_t * buf = fio_malloc(WRITE_SIZE);
    if (!buf) return 0;

    FILE * f = FIO_CreateFile(filename);
    if (!f) goto end;

    struct ps_dng_info d = {
        .width = W, .height = H,
        .black = ri->black_level, .white = ri->white_level, .cfa = ri->cfa_pattern,
        .color_matrix = ri->color_matrix1,
        .model = camera_model,
        .iso = raw2iso(lens_info.raw_iso),
        .aperture_x10 = lens_info.aperture,
        .focal_mm = lens_info.focal_len,
    };
    int tvr = get_current_shutter_reciprocal_x1000();
    if (tvr > 0) d.shutter_us = 1000000000 / tvr;
    ps_dng_header(&d, buf);

    int used = PS_DNG_HEADER_SIZE;
    ok = 1;
    for (int y = 0; y < H && ok; y++)
    {
        ps_pack_line_dng(ps_render_row(r, y), W, buf + used);
        used += row_size;
        if (used + row_size > WRITE_SIZE || y == H - 1)
        {
            ok = FIO_WriteFile(f, buf, used) == used && !abort_req;
            used = 0;
            bmp_printf(FONT_MED, 0, 60, "Pixel shift: writing %dx%d, %d%%        ", W, H, (y + 1) * 100 / H);
        }
    }
    FIO_CloseFile(f);
    if (!ok) FIO_RemoveFile(filename);

end:
    fio_free(buf);
    return ok;
}

static void pixshift_task()
{
    if (running) return;
    running = 1;
    abort_req = 0;

    const char * msg = 0;
    struct memSuite * suite1 = 0, * suite2 = 0;
    void * work = 0;
    int sw1 = 0;
    static struct ps_plan plan;         /* too large for the stack */
    static struct ps_render render;
    static struct ps_shift shifts[PS_MAX_FRAMES];
    static void * slots[PS_MAX_FRAMES];
    static const void * frames[PS_MAX_FRAMES];

    msleep(cfg_delay * 1000 + 500);     /* let menus close and vibrations settle */

    if (!lv || lens_info.job_state)
    {
        NotifyBox(3000, "Pixel shift needs LiveView");
        running = 0;
        return;
    }

    raw_lv_request();
    if (!raw_update_params()) { msg = "Raw error"; goto end; }

    struct raw_info ri = raw_info;
    if (ri.bits_per_pixel != 14 || (ri.width & 7) || ri.pitch != ri.width / 8 * 14)
    {
        msg = "Unsupported raw format";
        goto end;
    }

    struct ps_geom g = {
        .width = ri.width, .height = ri.height, .pitch = ri.pitch,
        .x1 = ri.active_area.x1, .y1 = ri.active_area.y1,
        .x2 = ri.active_area.x2, .y2 = ri.active_area.y2,
        .cfa = ri.cfa_pattern,
    };

    /* the registration and rendering stages can share memory; get it first,
     * as the frame buffers will take everything that's left */
    int work_size = MAX(PS_CELLS_W * PS_CELLS_H * 2 * 2, ps_render_mem(&g, PS_MAX_FRAMES));
    work = fio_malloc(work_size);
    if (!work) { msg = "Out of memory"; goto end; }

    if (cfg_dither != DITHER_OFF)
    {
        /* before taking all the memory, as that may lock the shutter button;
         * the stabilizer needs some time to spin up */
        sw1 = 1;
        SW1(1, 1000);
    }

    /* leave room for the write buffer */
    void * reserve = fio_malloc(WRITE_SIZE);
    suite1 = srm_malloc_suite(0);
    int count = add_slots(suite1, slots, 0, cfg_frames, ri.frame_size);
    if (count < cfg_frames && !lens_info.job_state)
    {
        suite2 = shoot_malloc_suite(0);
        count = add_slots(suite2, slots, count, cfg_frames, ri.frame_size);
    }
    if (reserve) fio_free(reserve);
    if (count < MIN_FRAMES) { msg = "Not enough memory for 4 frames"; goto end; }

    int t0 = get_ms_clock();
    int n = collect(&g, slots, count, CACHEABLE(work), shifts);
    int t1 = get_ms_clock();

    if (sw1) { SW1(0, 0); sw1 = 0; }
    if (abort_req) { msg = "Pixel shift cancelled"; goto end; }
    if (n < MIN_FRAMES) { msg = "Not enough usable motion or detail"; goto end; }
    if (!ps_make_plan(&g, shifts, n, PS_MAX_TAPS, &plan)) { msg = "Planning error"; goto end; }

    for (int i = 0; i < n; i++) frames[i] = CACHEABLE(slots[i]);
    ps_render_init(&render, &g, &plan, frames, n, CACHEABLE(work));

    char pattern[100], filename[100];
    snprintf(pattern, sizeof(pattern), "%s/PSH_%%04d.DNG", get_dcim_dir());
    int num = get_numbered_file_name(pattern, 9999, filename, sizeof(filename));

    if (!save_result(&render, &plan, &ri, filename))
    {
        msg = abort_req ? "Pixel shift cancelled" : "Write error (card full?)";
        goto end;
    }
    int t2 = get_ms_clock();

    if (cfg_sources)
    {
        /* DNG code may touch the buffers, so this comes last */
        for (int i = 0; i < n && !abort_req; i++)
        {
            bmp_printf(FONT_MED, 0, 60, "Pixel shift: source frame %d/%d          ", i + 1, n);
            snprintf(filename, sizeof(filename), "%s/PS%04d%02d.DNG", get_dcim_dir(), num, i);
            struct raw_info src = ri;
            src.buffer = slots[i];
            if (!save_dng(filename, &src)) { msg = "Source frame write error"; break; }
        }
    }

    if (!msg)
    {
        /* gap: distance from the worst output pixel to a real sample */
        NotifyBox(8000, "PSH_%04d.DNG %dx%d\n%d frames, largest gap 0.%02d px\ncapture %ds, render %ds",
            num, plan.w * 2, plan.h * 2, n, MIN(plan.worst * 100 / 256, 99), (t1 - t0) / 1000, (t2 - t1) / 1000);
    }

end:
    if (sw1) SW1(0, 0);
    raw_lv_release();
    msleep(500);                        /* no DMA into memory we're about to free */
    if (work)
    {
        /* don't leave dirty cache lines in memory that somebody else will use */
        if (slots[0] && (suite1 || suite2)) evict_cache(slots[0]);
        fio_free(work);
    }
    if (suite2) shoot_free_suite(suite2);
    if (suite1) srm_free_suite(suite1);
    memset(slots, 0, sizeof(slots));
    if (msg) { beep(); NotifyBox(5000, "%s", msg); }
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
        MENU_SET_WARNING(MENU_WARN_ADVICE, "Not a 1:1 mode; choose a 1:1 crop preset for real detail.");
}

static struct menu_entry pixshift_menu[] =
{
    {
        .name = "Pixel shift",
        .select = menu_open_submenu,
        .update = start_update,
        .help = "2x resolution DNG from many raw LiveView frames, moved by lens IS.",
        .help2 = "Static scenes only. M mode, manual focus, IS lens, fast shutter.",
        .children = (struct menu_entry[]) {
            {
                .name = "Take picture",
                .select = run_in_separate_task,
                .priv = pixshift_task,
                .update = start_update,
                .help = "Capture, align, fuse and save. SET, MENU or PLAY cancels.",
            },
            {
                .name = "Frames",
                .priv = &cfg_frames,
                .min = MIN_FRAMES,
                .max = PS_MAX_FRAMES,
                .help = "Frames to fuse; fewer will be used if they don't fit in memory.",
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
                .max = 120,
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
MODULE_CONFIGS_END()
