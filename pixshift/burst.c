/* pixshift: any photo -> burst -> one better picture.
 *
 * As soon as you take a photo, a few more are taken automatically. Hands always
 * move by a fraction of a pixel or more, so each has different samples of the
 * scene. Later, when the camera is idle, they are read back from the card,
 * aligned (ps_tiles.c) and fused in the background, and only the result is kept
 * (unless you want all of them). Touching the shutter button
 * interrupts that, so the camera is always ready for the next photo.
 */

#include <module.h>
#include <dryos.h>
#include <bmp.h>
#include <property.h>
#include <raw.h>
#include <shoot.h>
#include <lens.h>
#include <beep.h>
#include <powersave.h>
#include <menu.h>
#include <fileprefix.h>
#include <string.h>
#include "glue.h"
#include "ps_cr2.h"
#include "ps_tiles.h"
#include "ps_hw.h"

#define IDLE_MS       2000              /* start working after this long */
#define SAVED_MS      1500              /* everything on the card, and nothing new for this long */
#define SAVE_LIMIT_MS 30000             /* no progress at all */
#define MAX_JOBS      8
#define STAGING       2048
#define MAX_PIECES    32
#define CHECK_ROWS    16
#define HW_TRYING     "ML/SETTINGS/PSHIFT.HW"
#define PROVEN        3                 /* results to be looked at before originals are deleted */
#define MAX_TRIES     3                 /* if something else keeps interrupting us */
#define LOG_NAME      "ML/SETTINGS/PSHIFT.LOG"
#define DBG_NAME      "ML/SETTINGS/PSHIFT.DBG"
#define ALIGN(x, n)   (((x) + (n) - 1) & ~((n) - 1))

volatile int ps_burst_fusing = 0;

static struct job { int first, count, ours, tries; } jobs[MAX_JOBS];         /* file numbers */
static volatile int num_jobs = 0;
static volatile int photo_started = 0;
static volatile int shots = 0;          /* since the camera was last idle */
static volatile int step_aside = 0;
static int stuck = 0;                   /* camera didn't finish saving: do nothing at all until it has */
static int manual = 0;                  /* user is waiting for the result */

/* ---------------------------------------------------------- taking photos */

static int last_file() { return get_shooting_card()->file_number; }
static int files_since(int before) { return MOD(last_file() - before, 9999); }

/* What happened during the last fusions, for finding problems. The file is written
 * after each step, so that it's also there when the camera had to be restarted. */
static char log_text[8192];
#define LOG_LINE 180
static int log_len = 0;

static void log_save()
{
    char * buf = fio_malloc(sizeof(log_text));
    if (!buf) return;
    memcpy(buf, log_text, log_len);
    FILE * f = FIO_CreateFile(LOG_NAME);
    if (f)
    {
        FIO_WriteFile(f, buf, log_len);
        FIO_CloseFile(f);
    }
    fio_free(buf);
}

#define LOG(fmt, ...) do { LOG_LATER(fmt, ## __VA_ARGS__); log_save(); } while (0)
/* without touching the card, which may be in use */
#define LOG_LATER(fmt, ...) do { \
        if (log_len < (int) sizeof(log_text) - LOG_LINE) \
            log_len += snprintf(log_text + log_len, LOG_LINE, "%d.%03d " fmt "\n", get_ms_clock() / 1000, get_ms_clock() % 1000, ## __VA_ARGS__); \
        log_len = MIN(log_len, (int) sizeof(log_text) - 1); \
    } while (0)

/* Canon needs memory for photos until they are on the card. Taking it away meanwhile
 * can block the camera for good, so make sure that there is nothing left to do. */
static int saving() { return lens_info.job_state || ps_hw_unsaved() > 0; }

/* The camera wants its memory and CPU back; returns the reason */
static int busy()
{
    return get_halfshutter_pressed() ? 1 : saving() ? 2 : RECORDING ? 3
        : is_movie_mode() ? 4 : gui_state == GUISTATE_PLAYMENU ? 5 : ml_shutdown_requested ? 6 : 0;
}

/* Job state is highest during the exposure, and gets lower while the photo is
 * processed and saved; so, whenever it goes up, that's a new photo. */
void ps_burst_job_state(int state)
{
    static int old = 0;
    if (state > old) { photo_started = 1; shots++; }
    old = state;
}

int  ps_burst_waiting(void) { return num_jobs; }

static int mode_ok()
{
    if (is_movie_mode() || is_bulb_mode()) return 0;
    /* these combine several photos by themselves */
    if (shooting_mode == SHOOTMODE_NIGHTH || shooting_mode == SHOOTMODE_HDR) return 0;
    if (is_intervalometer_running() || is_hdr_bracketing_enabled()) return 0;
    if (lens_info.raw_shutter && raw2shutter_ms(lens_info.raw_shutter) > 1000) return 0;
    if ((pic_quality & 0x60000) && !(pic_quality & 0xF)) return 1;

    static int told = 0;
    if (!told) NotifyBox(5000, "Pixel shift needs image quality\nRAW or RAW+JPEG (Canon menu)");
    told = 1;
    return 0;
}

/* ours: taken by us, so extra shots are not needed any more when done */
static void add_job(int first, int count, int ours)
{
    if (num_jobs == MAX_JOBS)
    {
        /* too many: forget the oldest one */
        memmove(jobs, jobs + 1, sizeof(jobs) - sizeof(jobs[0]));
        num_jobs--;
    }
    jobs[num_jobs] = (struct job) { first, count, ours, 0 };
    num_jobs++;
}


/* Returns 0 if the camera doesn't get any further. */
static int wait_until_saved(int before, int quiet_ms)
{
    int last = -1;
    for (int quiet = 0; quiet < SAVE_LIMIT_MS; quiet += 50)
    {
        if (ml_shutdown_requested) return 0;
        int left = ps_hw_unsaved(), files = files_since(before);
        int now = files * 10000 + (left & 0xFF) * 32 + (lens_info.job_state & 31);
        if (now != last) quiet = 0;
        last = now;
        /* without Canon's count: every shot must have become a file */
        if (!saving() && files && (left == 0 || files >= shots) && quiet >= quiet_ms) return 1;
        if (!gui_menu_shown() && quiet % 500 == 0)
            bmp_printf(FONT_MED, 0, 60, "Pixel shift: %d saved, %d left. Hold still     ", files, MAX(left, 0));
        msleep(50);
    }
    return 0;
}

/* The user has just taken a photo; file number was "before" until then.
 *
 * The camera crashed when we changed drive mode and AF button and then held the shutter
 * button by software, all that while the first photo was still being processed. So:
 * no settings are changed, and nothing is done before the camera has finished. */
static void take_the_rest(int before)
{
    /* Canon's own burst, if the user holds the button in continuous mode */
    while (get_halfshutter_pressed() && !ml_shutdown_requested) msleep(20);
    int ok = wait_until_saved(before, SAVED_MS);

    if (ok && files_since(before) < 2)
        for (int n = 1; ok && n < ps_burst_frames && !ml_shutdown_requested; n++)
        {
            /* the card is not in use now, so if this is the last line of the log, we know why */
            LOG("taking photo %d of %d", n + 1, ps_burst_frames);
            take_a_pic(AF_DONT_CHANGE);
            ok = wait_until_saved(before, 200);
            if (files_since(before) <= n) break;        /* it didn't; no focus? */
        }

    int count = MIN(files_since(before), PT_MAX_FRAMES);
    LOG_LATER("burst: %s, %d files, %d unsaved, job state %d", ok ? "yes" : "NO", count, ps_hw_unsaved(), lens_info.job_state);
    stuck = !ok;
    if (!ok) NotifyBox(10000, "Camera is stuck while saving (%d left)\nPixel shift will leave these photos alone", ps_hw_unsaved());
    else log_save();
    if (ok && count < 2) NotifyBox(3000, "Pixel shift: no burst (%d photo)", count);
    if (ok && count >= 2)
    {
        NotifyBox(2000, "Pixel shift: %d photos taken", count);
        add_job(DCIM_WRAP(before + 1), count, 1);
    }
}

static void fuse_task();

/* called several times per second from shoot task */
void ps_burst_poll(void)
{
    static int known = -1, idle_since = 0;
    int now = get_ms_clock();

    if (known < 0) known = last_file();

    if (stuck)
    {
        /* when it goes on after all, that's not a new photo */
        photo_started = shots = 0;
        known = last_file();
        idle_since = now;
        if (!saving() && ps_hw_unsaved() == 0) stuck = 0;
        return;
    }

    if (photo_started && !ps_running && ps_burst_mode && mode_ok())
    {
        take_the_rest(known);
        photo_started = shots = 0;
        known = last_file();
        idle_since = now = get_ms_clock();
    }
    else if (photo_started && ps_burst_fusing) step_aside = 1;  /* next time */
    else if (!lens_info.job_state)
    {
        photo_started = shots = 0;
        known = last_file();
    }

    if (busy() || ps_running || gui_menu_shown()) idle_since = now;
    else if (num_jobs && !ps_burst_later && now - idle_since > IDLE_MS)
    {
        idle_since = now;
        task_create("pixshift_fuse", 0x1e, 0x8000, fuse_task, (void *) 0);
    }
}

/* ----------------------------------------------------------- reading files */

static struct
{
    struct ps_cr2 cr2[PT_MAX_FRAMES];
    struct pt_set s;
    struct pt_out out;
    struct ps_color color;
    struct ps_jpeg jpeg;
    uint8_t lut[PT_CODES];
    struct piece { uint8_t * start, * p; int left; } mem[MAX_PIECES];
    int pieces;
    void * slots[PT_MAX_FRAMES];
    int num_slots;
    int frame_size, stride;             /* 8 bits per pixel; stride: in the temporary file */
    FILE * spill;
    int place[PT_MAX_FRAMES];           /* where each frame is: slot, or index in temporary file */
    /* card -> buf (uncached) -> staging (cached) */
    FILE * f;
    uint8_t * buf;
    int buf_pos, buf_len;
    int frame, frames;                  /* for progress */
} B;

/* for the log: where the time goes, in ms */
static struct { int read, wait, decode, check, map, align, codes, encoder, write; } T;
#define TIMED(what, code) do { int start_ms = get_ms_clock(); code; T.what += get_ms_clock() - start_ms; } while (0)

static int stop_reason = 0;             /* the first one; see busy() */
static int stop()
{
    int why = ps_abort_req ? 8 : step_aside ? 7 : busy();
    if (why && !stop_reason) stop_reason = why;
    return why;
}

static void cr2_name(char * name, int size, int num, const char * ext)
{
    snprintf(name, size, "%s/%s%04d.%s", get_dcim_dir(), get_file_prefix(), num, ext);
}

static int read_header(int num, struct ps_cr2 * c)
{
    char name[100];
    cr2_name(name, sizeof(name), num, "CR2");
    if (!is_file(name)) return 0;
    FILE * f = FIO_OpenFile(name, O_RDONLY | O_SYNC);
    if (!f) return 0;
    int n = FIO_ReadFile(f, B.buf, PS_CR2_HEAD);
    FIO_CloseFile(f);
    return n > 0 && ps_cr2_parse(B.buf, n, c);
}

static int read_some(void * ctx, uint8_t * dst, int size)
{
    if (B.buf_pos == B.buf_len)
    {
        B.buf_len = FIO_ReadFile(B.f, B.buf, WRITE_SIZE);
        B.buf_pos = 0;
        if (B.buf_len <= 0) { B.buf_len = 0; return 0; }
    }
    size = MIN(size, B.buf_len - B.buf_pos);
    memcpy(dst, B.buf + B.buf_pos, size);
    B.buf_pos += size;
    return size;
}

/* LiveView uses the same hardware, and takes a lot of CPU time and memory bandwidth, too.
 * It's off while a photo is shown after taking it, but comes back later. */
static int lv_was_paused = 0;
static void no_liveview()
{
    if (!lv) return;
    PauseLiveView();
    lv_was_paused = 1;
    LOG("LiveView paused: lv %d, busy %d", lv, busy());
}

static int decode_progress(int percent)
{
    no_liveview();
    ps_progress("reading", (B.frame * 100 + percent) / B.frames);
    return !stop();
}

/* compressed data that is in memory already */
static int read_nothing(void * ctx, uint8_t * buf, int size)
{
    (void) ctx; (void) buf;
    return size;
}

/* If the camera ever hangs in there, it must not happen again: this file is still there after a restart */
static int hw_tried = 0, enc_tried = 0, hw_reads;

static int hw_try()
{
    FILE * f = FIO_CreateFile(HW_TRYING);
    if (!f) return 0;
    FIO_CloseFile(f);
    return 1;
}

static int hw_allowed()
{
    if (!ps_burst_hw || !ps_hw_ready()) return 0;
    if (hw_tried || enc_tried) return 1;
    if (is_file(HW_TRYING))
    {
        FIO_RemoveFile(HW_TRYING);
        ps_burst_hw = 0;
        NotifyBox(5000, "Pixel shift: Canon hardware caused\na problem, not used any more");
        return 0;
    }
    return 1;
}

static int decode_hw(const struct ps_cr2 * c, uint8_t * src, uint8_t * frame, uint8_t * mem, const void * evict_mem)
{
    if (!hw_tried && !hw_try()) return 0;
    /* the last pixels must change */
    volatile uint32_t * end = (volatile uint32_t *)(frame + c->width / 8 * 14 * c->height) - 1;
    *end = 0x5A5AA5A5;
    ps_evict_cache(evict_mem);
    int ok;
    TIMED(decode, ok = ps_hw_decode(c, src, frame) && *end != 0x5A5AA5A5);
    ps_evict_cache(evict_mem);

    /* never trust it blindly */
    if (ok)
    {
        struct ps_cr2_in in = { read_nothing, 0, CACHEABLE(src), c->size };
        TIMED(check, ok = ps_cr2_check(c, &in, CACHEABLE(frame), mem, CHECK_ROWS));
    }
    if (!hw_tried) FIO_RemoveFile(HW_TRYING);
    hw_tried = 1;
    return ok;
}

/* compressed data of one photo -> dst; returns 0 if interrupted, too */
static int read_photo(int num, const struct ps_cr2 * c, uint8_t * dst, int (*go_on)(int percent))
{
    char name[100];
    cr2_name(name, sizeof(name), num, "CR2");
    FILE * f = FIO_OpenFile(name, O_RDONLY | O_SYNC);
    if (!f) return 0;
    FIO_SeekSkipFile(f, c->offset, SEEK_SET);
    int size = c->size, pos = 0, start_ms = get_ms_clock();
    while (pos < size)
    {
        int n = MIN(size - pos, 4 * 1024 * 1024);
        if (!go_on(50 * (pos / 1024) / (size / 1024 + 1)) || FIO_ReadFile(f, dst + pos, n) != n) break;
        pos += n;
    }
    FIO_CloseFile(f);
    T.read += get_ms_clock() - start_ms;
    return pos == size;
}

/* Once a photo is decoded, its compressed data is not needed any more. So the next one is
 * read into the same memory, while the CPU is busy with this one. */
static struct
{
    volatile int state;                 /* 0 = nothing, 1 = reading, 2 = done */
    volatile int cancel;
    int num, ok;
    const struct ps_cr2 * c;
    uint8_t * dst;
} ahead;

static int ahead_go_on(int percent) { (void) percent; return !ahead.cancel; }

static void read_task()
{
    ahead.ok = read_photo(ahead.num, ahead.c, ahead.dst, ahead_go_on);
    ahead.state = 2;
}

static void ahead_start(int num, const struct ps_cr2 * c, uint8_t * dst)
{
    ahead.num = num; ahead.c = c; ahead.dst = dst;
    ahead.ok = ahead.cancel = 0;
    ahead.state = 1;
    task_create("pixshift_read", 0x1d, 0x4000, read_task, (void *) 0);
}

/* The memory must not be used for anything else before this returns */
static int ahead_finish(int cancel)
{
    if (!ahead.state) return 0;
    if (cancel) ahead.cancel = 1;
    while (ahead.state == 1)
    {
        msleep(10);
        if (!ahead.cancel && !decode_progress(25)) ahead.cancel = 1;
    }
    ahead.state = 0;
    return ahead.ok && !ahead.cancel;
}

/* src: room for compressed data, or 0; frame: 14 bits per pixel, uncached */
static int decode(int num, const struct ps_cr2 * c, uint8_t * src, uint8_t * frame, uint8_t * mem /* PS_CR2_WORK + STAGING */, const void * evict_mem)
{
    char name[100];
    int ok = 0;
    if (src)
    {
        int have;
        TIMED(wait, have = ahead.state ? ahead_finish(ahead.num != num) : read_photo(num, c, src, decode_progress));
        if (!have) return 0;
        int hw = hw_allowed();
        if (hw && decode_hw(c, src, frame, mem, evict_mem)) { hw_reads++; return 1; }
        struct ps_cr2_in in = { read_nothing, 0, CACHEABLE(src), c->size };
        ps_evict_cache(evict_mem);
        ok = ps_cr2_decode(c, &in, CACHEABLE(frame), mem, decode_progress);
        if (hw && ok) ps_burst_hw = 0;      /* so it wasn't the file: don't try again */
        return ok;
    }
    cr2_name(name, sizeof(name), num, "CR2");
    B.f = FIO_OpenFile(name, O_RDONLY | O_SYNC);
    if (!B.f) return 0;
    FIO_SeekSkipFile(B.f, c->offset, SEEK_SET);
    B.buf_pos = B.buf_len = 0;
    struct ps_cr2_in in = { read_some, 0, mem + PS_CR2_WORK, STAGING };
    ok = ps_cr2_decode(c, &in, CACHEABLE(frame), mem, decode_progress);
    FIO_CloseFile(B.f);
    return ok;
}

/* from masked columns at the left, and from clipped highlights, if any */
static void find_levels(const struct ps_cr2 * c, const uint8_t * frame, int16_t * line)
{
    int hist[256], total = 0, dark = 0, ndark = 0, dev = 0;
    memset(hist, 0, sizeof(hist));
    for (int y = c->y1; y < c->y2; y += 16)
    {
        ps_unpack_line(frame + y * (c->width / 8 * 14), c->width, line);
        /* noise: differences between neighbours of the same colour */
        for (int x = 8; x < c->x1 - 8; x++) { dark += line[x]; dev += ABS(line[x] - line[x-2]); ndark++; }
        for (int x = c->x1; x < c->x2; x++) hist[line[x] >> 6]++;
        total += c->x2 - c->x1;
    }
    int black = ndark > 1000 ? (dark + ndark / 2) / ndark : 0;
    int noise = ndark > 1000 ? dev / ndark * 7 / 8 + 1 : 32;            /* mean difference -> deviation */

    int i = 255;
    for (int sum = 0; i > 0; i--)
    {
        sum += hist[i];
        if (sum > total / 5000) break;
    }
    pt_set_levels(&B.s, black > 900 && black < 2600 ? black : 2048, i * 64 > 12500 ? i * 64 : 15000, noise);
    pt_make_codes(&B.s, B.lut);
}

/* ------------------------------------------------------------------ memory */

static void find_memory(struct memSuite * suite)
{
    struct memChunk * chunk = suite ? GetFirstChunkFromSuite(suite) : 0;
    for (; chunk && B.pieces < MAX_PIECES; chunk = GetNextMemoryChunk(suite, chunk))
    {
        uint8_t * start = GetMemoryAddressOfMemoryChunk(chunk);
        int skip = -(uintptr_t) start & 63;
        B.mem[B.pieces++] = (struct piece) { start + skip, start + skip, GetSizeOfMemoryChunk(chunk) - skip };
    }
}

static void reset_memory()
{
    for (int i = 0; i < B.pieces; i++)
    {
        struct piece * m = &B.mem[i];
        m->left += m->p - m->start;
        m->p = m->start;
    }
}

/* from the smallest piece where it fits */
static uint8_t * take(int size)
{
    struct piece * best = 0;
    size = ALIGN(size, 512);
    for (int i = 0; i < B.pieces; i++)
        if (B.mem[i].left >= size && (!best || B.mem[i].left < best->left)) best = &B.mem[i];
    if (!best) return 0;
    uint8_t * p = best->p;
    best->p += size;
    best->left -= size;
    return p;
}

static void take_slots(int max)
{
    for (B.num_slots = 0; B.num_slots < max; B.num_slots++)
        if (!(B.slots[B.num_slots] = take(B.frame_size))) break;
}

/* bring in the sensor lines needed for as many rows as possible, starting at y;
 * returns how many. */
static int load_strip(int y, int y_end, const void * evict_mem)
{
    struct pt_set * s = &B.s;
    int used = 0;
    for (int k = 0; k < s->n; k++) used += s->usable[k];
    int per_slot = (used + B.num_slots - 1) / B.num_slots;
    int share = B.frame_size / per_slot & ~63;
    int pitch = s->g.width, lines = MIN(share / pitch, s->g.height);
    int rows = MIN(ALIGN(y_end - y, PT_TILE_H), lines & ~(PT_TILE_H - 1));
    int first[PT_MAX_FRAMES], last[PT_MAX_FRAMES];

    for (;; rows -= PT_TILE_H)
    {
        int fits = 1;
        if (rows <= 0) return 0;
        for (int k = 0; k < s->n; k++)
        {
            if (!s->usable[k]) continue;
            pt_line_range(s, k, y, y + rows, &first[k], &last[k]);
            if (last[k] - first[k] > lines) fits = 0;
        }
        if (fits) break;
        /* Strongly rotated? Render what we can; parts that are not in memory are skipped. */
        if (rows == PT_TILE_H && lines >= PT_TILE_H + 24) break;
    }

    int i = 0;
    for (int k = 0; k < s->n; k++)
    {
        if (!s->usable[k]) continue;
        uint8_t * buf = (uint8_t *) B.slots[i / per_slot] + i % per_slot * share;
        i++;
        int count = COERCE(last[k] - first[k], 0, lines);
        int size = count * pitch;
        if (size)
        {
            FIO_SeekSkipFile(B.spill, (int64_t) B.place[k] * B.stride + first[k] * pitch, SEEK_SET);
            if (FIO_ReadFile(B.spill, buf, size) != size) return 0;
        }
        s->data[k] = CACHEABLE(buf);
        s->first[k] = first[k];
        s->lines[k] = count;
    }
    ps_evict_cache(evict_mem);
    return rows;
}

/* ------------------------------------------------------------------ fusing */

/* JPEG with the camera's hardware: one band is being encoded, while we work on the next one */
#define BAND_LINES 128
static struct
{
    uint8_t * yuv[2], * out[2];
    int on, failed;                     /* on: use it for this picture */
    int band, running;                  /* the one we work on; is the one before that being encoded? */
    int W, H, orientation;
} hj;

static int hj_size(int W) { return ALIGN(BAND_LINES * W * 2 + 4096, 512) * 4; }

static void hj_init(uint8_t * mem, int W, int H, int orientation)
{
    memset(&hj, 0, sizeof(hj));
    for (int i = 0; i < 4; i++) (i & 1 ? hj.out : hj.yuv)[i / 2] = mem + hj_size(W) / 4 * i;
    hj.on = mem != 0;
    hj.W = W; hj.H = H; hj.orientation = orientation;
}

static int hj_lines(int band) { return MIN(BAND_LINES, hj.H - band * BAND_LINES); }

/* start encoding band n, if there is one, and write the one before it */
static int hj_next(struct ps_output * o, int n)
{
    int size = 0, start, end;
    if (!n && !enc_tried && !hw_try()) return 0;
    if (hj.running) TIMED(encoder, size = ps_hw_jpeg_finish());
    int had = hj.running;
    hj.running = 0;
    if (had && !size) return 0;
    if (had && !enc_tried) { enc_tried = 1; FIO_RemoveFile(HW_TRYING); }
    if (hj_lines(n) > 0)
    {
        if (!ps_hw_jpeg_start(hj.yuv[n & 1], hj.W, hj_lines(n), hj.out[n & 1])) return 0;
        hj.running = 1;
    }
    if (!had) return 1;

    const uint8_t * p = hj.out[(n - 1) & 1];
    if (!ps_jpeg_find_data(p, size, hj.W, hj_lines(n - 1), &start, &end)) return 0;
    if (n == 1) o->used = ps_jpeg_join_header(p, start, hj.W, hj.H, BAND_LINES, hj.orientation, o->buf);

    /* most of it goes directly to the card, from an aligned address */
    while (start < end && ((uintptr_t)(p + start) & 63)) o->buf[o->used++] = p[start++];
    int len = (end - start) & ~511;
    TIMED(write, ps_out_flush(o); if (o->ok && len && FIO_WriteFile(o->f, p + start, len) != len) o->ok = 0);
    for (start += len; start < end; ) o->buf[o->used++] = p[start++];
    o->buf[o->used++] = 0xFF;
    o->buf[o->used++] = hj_lines(n) > 0 ? 0xD0 + ((n - 1) & 7) : 0xD9;
    return 1;
}

static const char * render(int num, uint8_t * work, uint8_t * work2, int W, int H)
{
    static struct ps_output dng, jpg;
    memset(&dng, 0, sizeof(dng));
    memset(&jpg, 0, sizeof(jpg));
    int want_dng = ps_out_format != 1, want_jpeg = ps_out_format != 0;
    const int S = B.out.scale;
    const struct ps_cr2 * c = &B.cr2[B.s.ref];

    const char * msg = "Can't create file";
    const char * dir = get_dcim_dir();
    if (want_dng && !ps_out_open(&dng, dir, num, "DNG")) goto end;
    if (want_jpeg && !ps_out_open(&jpg, dir, num, "JPG")) goto end;

    int gain_r = c->gain_r, gain_b = c->gain_b;
    if (!gain_r || !gain_b) ps_wb_from_kelvin(raw_info.color_matrix1, 5200, &gain_r, &gain_b);

    if (want_dng)
    {
        struct ps_dng_info d = {
            .width = W, .height = H,
            .black = B.s.black, .white = B.s.out_white, .cfa = B.s.g.cfa,
            .color_matrix = raw_info.color_matrix1, .gain_r = gain_r, .gain_b = gain_b,
            .model = camera_model, .iso = c->iso, .shutter_us = c->shutter_us,
            .aperture_x10 = c->aperture_x10, .focal_mm = c->focal_mm, .orientation = c->orientation,
        };
        ps_dng_header(&d, dng.buf);
        dng.used = PS_DNG_HEADER_SIZE;
    }

    /* work: tiles, green, red, blue; work2: raw, JPEG planes */
    int band = PT_TILE_H * S * W;       /* pixels */
    uint16_t * green = (uint16_t *)(work + ALIGN(PT_TILE_MEM, 64));
    B.out.raw = want_dng ? (uint16_t *) work2 : 0;
    uint8_t * planes = (uint8_t *)(work2 + (want_dng ? band * 2 : 0));
    if (want_jpeg)
    {
        /* the hardware takes finished colours, directly from the CPU's cache */
        B.out.green = hj.on ? 0 : green;
        B.out.rb[0] = green + band;
        B.out.rb[1] = green + band + band / 4;
        B.out.color = &B.color;
        B.out.sharpen = ps_out_sharpen * 10;
        ps_color_init(&B.color, raw_info.color_matrix1, gain_r, gain_b, B.s.black, B.s.out_white);
        ps_color_init_codes(&B.color, B.s.offset, B.s.white - B.s.black + B.s.offset);
        if (!hj.on)
        {
            B.jpeg.out = jpg.buf;
            B.jpeg.orientation = c->orientation;
            ps_jpeg_begin(&B.jpeg, W, H, JPEG_QUALITY);
        }
    }

    pt_init_mem(&B.out, work);
    int row_size = W / 8 * 14, loaded = B.spill ? 0 : B.out.h;
    for (int y = 0; y < B.out.h; y += PT_TILE_H)
    {
        msg = "";
        if (stop()) goto end;
        no_liveview();
        ps_progress("combining", y * 100 / B.out.h);

        if (y >= loaded)
        {
            int rows = load_strip(B.out.y0 + y, B.out.y0 + B.out.h, work);
            msg = "Error reading temporary file";
            if (!rows) goto end;
            loaded = y + rows;
        }

        int line = y * S % BAND_LINES;
        B.out.yuv = want_jpeg && hj.on ? (uint32_t *) hj.yuv[hj.band & 1] + line * (W / 2) : 0;
        pt_render_band(&B.s, &B.out, y, work);

        if (want_dng)
            for (int i = 0; i < PT_TILE_H * S; i++)
            {
                if (dng.used + row_size > WRITE_SIZE) ps_out_flush(&dng);
                pt_decode_row(&B.s, B.out.raw + i * W, W);
                ps_pack_line_dng(B.out.raw + i * W, W, dng.buf + dng.used);
                dng.used += row_size;
            }
        if (want_jpeg && hj.on)
        {
            int last = y + PT_TILE_H >= B.out.h;
            msg = "";
            if ((line + PT_TILE_H * S == BAND_LINES || last)
                && (!hj_next(&jpg, hj.band++) || (last && !hj_next(&jpg, hj.band)))) { hj.failed = 1; goto end; }
        }
        else if (want_jpeg)
            for (int Y = 0; Y < PT_TILE_H * S; Y += 16)
            {
                uint8_t * cb = planes + 16 * W, * cr = cb + 4 * W;
                for (int i = 0; i < 16; i += 2)
                    ps_color_codes(&B.color, green + (Y + i) * W, green + (Y + i + 1) * W,
                        B.out.rb[0] + (Y + i) / 2 * (W / 2), B.out.rb[1] + (Y + i) / 2 * (W / 2), W,
                        planes + i * W, planes + (i + 1) * W, cb + i / 2 * W / 2, cr + i / 2 * W / 2);
                ps_jpeg_blocks(&jpg, &B.jpeg, planes, W);
            }

        msg = "Write error (card full?)";
        if ((want_dng && !dng.ok) || (want_jpeg && !jpg.ok)) goto end;
    }

    if (want_jpeg && !hj.on)
    {
        ps_jpeg_flush(&jpg, &B.jpeg);
        ps_jpeg_end(&B.jpeg);
        ps_jpeg_flush(&jpg, &B.jpeg);
    }
    ps_out_flush(&dng);
    ps_out_flush(&jpg);
    msg = (want_dng && !dng.ok) || (want_jpeg && !jpg.ok) ? "Write error (card full?)" : 0;

end:
    if (hj.running) ps_hw_jpeg_finish();
    hj.running = 0;
    if (hj.on && !enc_tried && is_file(HW_TRYING)) FIO_RemoveFile(HW_TRYING);   /* it didn't hang */
    ps_out_close(&dng, !msg);
    ps_out_close(&jpg, !msg);
    return msg;
}

/* How fast are CPU and memory? For the log. mem: uncached, contents are lost */
static void measure_speed(uint8_t * mem, int size, const void * evict_mem)
{
    const int N = MIN(size, 4 * 1024 * 1024) / 128 * 32;
    int t[5];
    volatile uint32_t result;
    uint32_t x = 1;
    t[0] = get_ms_clock();
    for (int i = 0; i < 4 * 1024 * 1024; i++) { x = x * 5 + i; __asm__ __volatile__("" : "+r"(x)); }
    t[1] = get_ms_clock();
    for (uint32_t * p = CACHEABLE(mem), * end = p + N; p < end; p += 8) x += p[0] + p[1] + p[2] + p[3] + p[4] + p[5] + p[6] + p[7];
    t[2] = get_ms_clock();
    for (volatile uint32_t * p = (uint32_t *) mem, * end = p + N / 4; p < end; p++) x += *p;
    t[3] = get_ms_clock();
    for (volatile uint32_t * p = CACHEABLE(mem), * end = p + N; p < end; p++) *p = x;
    t[4] = get_ms_clock();
    ps_evict_cache(evict_mem);
    result = x; (void) result;
    LOG("speed, ms: cpu %d, read 4M cached %d, 1M uncached %d, write 4M %d", t[1] - t[0], t[2] - t[1], t[3] - t[2], t[4] - t[3]);
}

/* While this is new: what the alignment has seen (overview pictures of 330x220 and small parts,
 * 450 KB per photo), to find out what went wrong. */
static FILE * debug_file = 0;

static void debug_end()
{
    if (debug_file) FIO_CloseFile(debug_file);
    debug_file = 0;
}

static void debug_dump(int k, const struct pt_map * map, const uint16_t * cells)
{
    enum { CELLS = PT_ALIGN_MEM / 2, HEAD = 2048 };
    if (ps_proven >= PROVEN) return;
    if (k == 0) debug_file = FIO_CreateFile(DBG_NAME);
    if (!debug_file) return;
    int map_size = map->w * map->h * 2, n = HEAD + map_size;
    uint8_t * buf = fio_malloc(n + CELLS);
    if (buf)
    {
        int head[8] = { 0x42445350, k, map->w, map->h, PT_WIN_W, PT_WIN_H, B.s.black, sizeof(pt_debug) };
        memset(buf, 0, HEAD);
        memcpy(buf, head, sizeof(head));
        memcpy(buf + sizeof(head), &pt_debug, sizeof(pt_debug));
        memcpy(buf + sizeof(head) + sizeof(pt_debug), &B.s.g, sizeof(B.s.g));
        memcpy(buf + HEAD, map->px, map_size);
        memcpy(buf + n, (const uint8_t *) cells + (k ? CELLS : 0), CELLS);
        FIO_WriteFile(debug_file, buf, n + CELLS);
        fio_free(buf);
    }
}

/* returns 0 = done, "" = interrupted, or an error message */
static const char * fuse(const struct job * job)
{
    const char * msg = 0;
    struct memSuite * srm = 0, * shoot = 0;
    void * mem1 = 0, * mem2 = 0, * maps = 0;
    uint8_t * first = 0, * packed_mem = 0;
    char spill_name[100];
    int mem_total = 0;
    int num[PT_MAX_FRAMES];
    struct pt_set * s = &B.s;
    int t0 = get_ms_clock();
    int S = ps_burst_size ? 2 : 1;

    memset(&B, 0, sizeof(B));
    hw_reads = 0;
    memset(&T, 0, sizeof(T));
    hw_allowed();                       /* did it hang the last time? */
    B.buf = fio_malloc(WRITE_SIZE);
    if (!B.buf) return "Not enough memory";

    /* anything that is not a full-size raw photo is left out */
    for (int i = 0; i < job->count && s->n < PT_MAX_FRAMES; i++)
    {
        struct ps_cr2 * c = &B.cr2[s->n];
        num[s->n] = DCIM_WRAP(job->first + i);
        if (!read_header(num[s->n], c)) continue;
        if (s->n && (c->width != B.cr2[0].width || c->height != B.cr2[0].height)) continue;
        s->n++;
    }
    LOG("job %d+%d: %d raw, %dx%d", job->first, job->count, s->n, B.cr2[0].width, B.cr2[0].height);
    if (s->n < 2) { msg = "No raw photos (CR2) found"; goto end; }
    B.frames = s->n;

    const struct ps_cr2 * c = &B.cr2[0];
    s->g = (struct ps_geom) {
        .width = c->width, .height = c->height, .pitch = c->width / 8 * 14,
        .x1 = c->x1, .y1 = c->y1, .x2 = c->x2, .y2 = c->y2,
        .cfa = 0x02010100,              /* RGGB, as in all Canon photos */
    };
    B.frame_size = c->width * c->height;
    B.stride = ALIGN(B.frame_size, 512);

    /* small things first */
    int band = PT_TILE_H * S * c->width * S;
    int map_size = ALIGN(pt_map_size(&s->g), 64);
    int work_size = MAX(PT_ALIGN_MEM, ALIGN(PT_TILE_MEM, 64) + band * 3);
    int work2_size = MAX(band * 2 + c->width * S * 24, PS_CR2_WORK + STAGING + c->width * 4);
    mem1 = fio_malloc(MAX(work_size, EVICT_SIZE));
    mem2 = fio_malloc(work2_size);
    maps = fio_malloc(map_size * s->n);
    void * reserve1 = fio_malloc(WRITE_SIZE);       /* for the output files */
    void * reserve2 = fio_malloc(WRITE_SIZE);
    if (mem1 && mem2 && maps && reserve1 && reserve2)
    {
        /* This kind of memory doesn't block the shutter button; the other kind does.
         * One frame is needed with 14 bits, as it comes from the decoder; the last one stays there. */
        if (stop()) { fio_free(reserve1); fio_free(reserve2); msg = ""; goto end; }
        int size = 0;
        for (int k = 0; k < s->n; k++) size = MAX(size, (int) B.cr2[k].size);
        shoot = shoot_malloc_suite(0);
        find_memory(shoot);
        for (int more = 0; more < 2; more++)
        {
            /* these must be in one piece: a photo, as it is on the card, and after decoding */
            first = take(s->g.pitch * s->g.height);
            packed_mem = first ? take(size) : 0;
            take_slots(packed_mem ? s->n - 1 : 0);
            if (more || B.num_slots == s->n - 1 || lens_info.job_state) break;
            reset_memory();
            srm = srm_malloc_suite(0);
            find_memory(srm);
        }
        if (first && !packed_mem) take_slots(s->n - 1);
    }
    if (reserve1) fio_free(reserve1);
    if (reserve2) fio_free(reserve2);
    for (int i = 0; i < B.pieces; i++) mem_total += (B.mem[i].left + (B.mem[i].p - B.mem[i].start)) / 1024;
    LOG("memory: %d pieces, %d MB, %d slots%s%s", B.pieces, mem_total / 1024, B.num_slots, first ? "" : ", NO FRAME", packed_mem ? "" : ", no input buffer");
    for (int i = 0; i < B.pieces; i++) LOG("  %x: %d KB", B.mem[i].start, (B.mem[i].left + (B.mem[i].p - B.mem[i].start)) / 1024);
    if (!first) { msg = "Not enough memory"; goto end; }
    measure_speed(first, s->g.pitch * s->g.height, mem1);
    uint8_t * work = CACHEABLE(mem1), * work2 = CACHEABLE(mem2);

    int use_spill = B.num_slots < s->n - 1;
    int mpix = c->width * c->height / 32768 * S * S;                    /* 32K units */
    int need = (ps_out_format != 1 ? mpix * 7 / 4 : 0) + (ps_out_format != 0 ? mpix * 3 / 4 : 0) + 100;
    if (use_spill) need += B.stride / 32768 * s->n;
    if (get_free_space_32k(get_shooting_card()) < need) { msg = "Not enough space on card"; goto end; }
    if (use_spill)
    {
        snprintf(spill_name, sizeof(spill_name), "%s/PSHIFT.TMP", get_dcim_dir());
        B.spill = FIO_CreateFile(spill_name);
        if (!B.spill) { msg = "Can't create temporary file"; goto end; }
    }

    int placed = 0;
    for (int k = 0; k < s->n; k++)
    {
        uint8_t * slot = use_spill || placed == B.num_slots ? first : B.slots[placed];
        uint8_t * frame = CACHEABLE(first);
        B.frame = k;
        s->map[k].px = CACHEABLE((uint8_t *) maps + k * map_size);

        int hw0 = hw_reads, t = get_ms_clock();
        int ok = decode(num[k], &B.cr2[k], packed_mem, first, work2, work);
        LOG("photo %d: %s, %s, %d ms", num[k], ok ? "ok" : "FAILED", hw_reads > hw0 ? "hardware" : "software", get_ms_clock() - t);
        if (stop()) { msg = ""; goto end; }
        if (packed_mem && !use_spill && k + 1 < s->n) ahead_start(num[k + 1], &B.cr2[k + 1], packed_mem);
        if (ok)
        {
            int16_t * line = (int16_t *)(work2 + PS_CR2_WORK + STAGING);
            if (k == 0) find_levels(c, frame, line);
            TIMED(map, pt_make_map(&s->g, frame, s->black, &s->map[k], line));
            TIMED(align, ok = pt_align(s, k, frame, (uint16_t *) work));
            struct pt_debug * d = &pt_debug;
            if (k == 0) LOG("  levels: %d, %d; f/%d, 1/%d s, iso %d, %d mm", s->black, s->white, B.cr2[0].aperture_x10, 1000000 / MAX(B.cr2[0].shutter_us, 1), B.cr2[0].iso, B.cr2[0].focal_mm);
            else LOG("  moved %d,%d px; %d of 20 parts found, %d left after %d passes, error %d; %s %d", d->sx, d->sy, d->found, d->left, d->passes, d->err, ok ? "ok" : "NO, reason", d->reason);
            LOG("  detail %d, brightness %d", s->sharp[k], s->map[k].px[s->map[k].w * (s->map[k].h / 2) + s->map[k].w / 2]);
            debug_dump(k, &s->map[k], (uint16_t *) work);
        }
        s->usable[k] = ok;
        if (!ok)
        {
            /* everything is measured from the first one */
            if (k == 0) { msg = "Can't read the first photo"; goto end; }
            continue;
        }
        TIMED(codes, pt_encode(&s->g, frame, CACHEABLE(slot), B.lut));
        s->data[k] = CACHEABLE(slot);
        s->first[k] = 0;
        s->lines[k] = s->g.height;
        if (use_spill)
        {
            ps_evict_cache(work);
            if (FIO_WriteFile(B.spill, slot, B.stride) != B.stride) { msg = "Write error (card full?)"; goto end; }
        }
        B.place[k] = placed++;
    }

    /* the 14-bit frame was larger than the 8-bit one that is there now, if any */
    int use_hj = ps_out_format != 0 && ps_burst_hw && ps_hw_jpeg_ready();
    uint8_t * hj_mem = first + ALIGN(B.frame_size, 512);
    if (hj_mem + hj_size(s->g.width * S) > first + s->g.pitch * s->g.height) hj_mem = take(hj_size(s->g.width * S));
    if (!use_hj) hj_mem = 0;

    int used = pt_prepare(s);
    LOG("ms: read %d (waited %d), decode %d, check %d, map %d, align %d, convert %d",
        T.read, T.wait, T.decode, T.check, T.map, T.align, T.codes);
    LOG("aligned: %d of %d%s", used, s->n, B.spill ? ", frames on card" : "");
    if (used < 2) { msg = "Photos could not be aligned\n(blurred, or moved too much). Better:\ncontinuous drive mode, hold the button"; goto end; }

    if (B.spill)
    {
        /* all memory is free again */
        reset_memory();
        hj_mem = use_hj ? take(hj_size(s->g.width * S)) : 0;
        take_slots(used);
        if (!B.num_slots)
        {
            /* frames are more important */
            reset_memory();
            hj_mem = 0;
            take_slots(used);
        }
        FIO_CloseFile(B.spill);
        B.spill = FIO_OpenFile(spill_name, O_RDONLY | O_SYNC);
        if (!B.spill) { FIO_RemoveFile(spill_name); msg = "Error reading temporary file"; goto end; }
    }

    pt_out_init(s, &B.out, S);
    int W = B.out.w * S, H = B.out.h * S;
    int t1 = get_ms_clock();
    int out_num = ps_next_number();
    hj_init(hj_mem, W, H, B.cr2[s->ref].orientation);
    LOG("render %dx%d, JPEG: %s", W, H, ps_out_format == 0 ? "no" : hj.on ? "hardware" : "software");
    msg = render(out_num, work, work2, W, H);
    if (hj.failed && !stop())
    {
        LOG("JPEG hardware FAILED in band %d", hj.band);
        ps_burst_hw = 0;
        hj_init(0, W, H, 0);
        msg = render(out_num, work, work2, W, H);
    }
    int t2 = get_ms_clock();
    LOG("render: %s, %d ms; waited for encoder %d, card %d; tile %d", msg ? msg : "ok", t2 - t1, T.encoder, T.write, B.out.tile_w);

    if (!msg)
    {
        /* one press, one photo; but only when it is safely on the card. The first few times,
         * somebody has to look at the result before anything is deleted. */
        int keep = !ps_save_all && ps_proven < PROVEN;
        if (keep) ps_proven++;
        if (job->ours && !ps_save_all && !keep)
            for (int i = 0; i < job->count; i++)
            {
                char name[100];
                cr2_name(name, sizeof(name), DCIM_WRAP(job->first + i), "CR2");
                FIO_RemoveFile(name);
                cr2_name(name, sizeof(name), DCIM_WRAP(job->first + i), "JPG");
                if (is_file(name)) FIO_RemoveFile(name);
            }
        /* +: with the camera's hardware */
        NotifyBox(10000, "PSH_%04d: %dx%d, %d MP\n%d of %d photos, from %s%04d\nread%s %ds, combine%s %ds%s",
            out_num, W, H, W / 100 * H / 10000, used, s->n, get_file_prefix(), num[0],
            hw_reads == s->n ? "+" : "", (t1 - t0) / 1000, hj.on ? "+" : "", (t2 - t1) / 1000,
            keep && job->ours ? "\nFirst photos: originals are kept" : "");
    }

end:
    ahead_finish(1);
    debug_end();
    if (B.spill)
    {
        FIO_CloseFile(B.spill);
        FIO_RemoveFile(spill_name);
    }
    /* don't leave dirty cache lines in memory that somebody else will use */
    if (mem1) ps_evict_cache(mem1);
    fio_free(B.buf);
    if (mem1) fio_free(mem1);
    if (mem2) fio_free(mem2);
    if (maps) fio_free(maps);
    if (srm) srm_free_suite(srm);
    if (shoot) shoot_free_suite(shoot);
    return msg;
}

/* the group of photos that ends with the last one: no pause of more than 3 seconds */
static int find_last_burst(struct job * job)
{
    struct ps_cr2 c;
    int last = last_file(), time = 0, count = 0;
    B.buf = fio_malloc(WRITE_SIZE);
    if (!B.buf) return 0;
    for (; count < PT_MAX_FRAMES; count++)
    {
        if (!read_header(DCIM_WRAP(last - count), &c)) break;
        if (count && (time - c.time > 3 || time < c.time)) break;
        time = c.time;
    }
    fio_free(B.buf);
    job->first = DCIM_WRAP(last - count + 1);
    job->count = count;
    return count >= 2;
}

static void fuse_task()
{
    if (ps_running) return;
    ps_running = 1;
    ps_burst_fusing = 1;
    ps_abort_req = 0;
    step_aside = 0;

    if (manual && !num_jobs)
    {
        struct job j;
        if (find_last_burst(&j)) add_job(j.first, j.count, 0);
        else NotifyBox(3000, "The last photo is not part of a raw burst");
    }

    static char stopped[100];
    if (log_len > (int) sizeof(log_text) / 2) log_len = 0;
    LOG("start: %d jobs, lv %d, hw decode %d, encode %d, enabled %d", num_jobs, lv, ps_hw_ready(), ps_hw_jpeg_ready(), ps_burst_hw);
    lv_was_paused = 0;
    if (num_jobs) no_liveview();

    while (num_jobs)
    {
        struct job j = jobs[0];
        stop_reason = 0;
        const char * msg = fuse(&j);
        LOG("end: %s, stop reason %d", !msg ? "ok" : msg[0] ? msg : "interrupted", stop_reason);
        if (ps_abort_req) msg = "Pixel shift cancelled\nMenu: More options > Combine last burst";
        else if (msg && !msg[0])
        {
            /* the camera is needed for something else; starts again later */
            if (manual) NotifyBox(3000, "Pixel shift interrupted");
            /* reasons other than the user or a new photo might be there forever */
            if (stop_reason == 1 || stop_reason == 7 || ++jobs[0].tries < MAX_TRIES) break;
            snprintf(stopped, sizeof(stopped), "Pixel shift gave up (reason %d)\nPhotos are kept", stop_reason);
            msg = stopped;
        }

        /* done, for better or worse; the list may have changed meanwhile, but only at the end */
        num_jobs--;
        memmove(jobs, jobs + 1, sizeof(jobs) - sizeof(jobs[0]));
        if (msg) NotifyBox(5000, "%s", msg);
        beep();
        if (ps_abort_req) break;
    }

    if (lv_was_paused) ResumeLiveView();
    manual = 0;
    ps_burst_fusing = 0;
    ps_running = 0;
}

void ps_burst_fuse_now(void)
{
    if (ps_running) { NotifyBox(2000, "Already working on it"); return; }
    msleep(500);                        /* let the menu close */
    manual = 1;
    fuse_task();
}

int ps_burst_step_aside(void)
{
    if (ps_burst_fusing) step_aside = 1;
    for (int t = 0; ps_burst_fusing && t < 10000; t += 50) msleep(50);
    return !ps_burst_fusing;
}
