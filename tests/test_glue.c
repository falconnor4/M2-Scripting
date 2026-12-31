/* Runs the real pixshift.c against a simulated camera: vsync, EDMAC, memory
 * suites, card, menus. Built by run_tests.sh (32-bit, as on the camera). */
#include "../pixshift/pixshift.c"
#include "../pixshift/ps_hw.h"
#undef FILE
#include <stdarg.h>

#define W 512
#define H 1104
#define S 4                             /* scene resolution */
#define M 24                            /* margin, sensor pixels */
#define SW ((W + 2 * M) * S)
#define SH ((H + 2 * M) * S)

/* ---- state */
struct raw_info raw_info; struct raw_capture_info raw_capture_info = {1, 0, 1, 0}; struct lens_info lens_info;
int lv = 1, RECORDING = 0; char camera_model[] = "Canon EOS M2";
static uint8_t * scene; static uint8_t frame_buf[W / 8 * 14 * H];
static int clock_ms, sw1_state, raw_users, allocs, menu_video, menu_half, removed_tmp;
static int chunk_size = sizeof(frame_buf) + 1024;
static int slots_srm, slots_shoot, moving, abort_at_render, abort_after_frames, frames_seen, sources, mode_change_at;
static int card_free, mx, my, tx, ty; static uint32_t rnd;
static char last_msg[300]; static const char * photo_dir; static void * edmac_ptr; static int edmac_half;
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAILED line %d: %s (message: %s)\n", __LINE__, #c, last_msg); fails++; } } while (0)

static uint32_t hash(uint32_t x) { x ^= x >> 16; x *= 0x45d9f3b; x ^= x >> 16; x *= 0x45d9f3b; return x ^ (x >> 16); }
static int rand_n(int n) { rnd = hash(rnd + 0x9e3779b9); return rnd % n; }

static void make_scene(void)
{
    scene = malloc(SW * SH);
    for (int y = 0; y < SH; y++) for (int x = 0; x < SW; x++)
    {
        int v = 30;
        for (int o = 3; o <= 7; o++)
        {
            int s = 1 << o, i = x >> o, j = y >> o, fx = x & (s-1), fy = y & (s-1);
            #define R(a,b) (int)(hash((a) * 7919 + (b) * 104729 + o) & 31)
            v += ((R(i,j) * (s-fx) + R(i+1,j) * fx) * (s-fy) + (R(i,j+1) * (s-fx) + R(i+1,j+1) * fx) * fy) >> (2 * o);
        }
        scene[y * SW + x] = v;
    }
}

/* grey scene in warm light, moved by (mx,my)/S; the bottom has moved further than the top */
static void make_frame(void)
{
    static const int gain[3] = {30, 50, 20};
    int skx = rand_n(7) - 3, sky = rand_n(7) - 3;
    if (!frames_seen || !moving) skx = sky = 0;
    for (int y = 0; y < H; y++)
    {
        uint16_t line[W], * p = (uint16_t *)(frame_buf + y * (W / 8 * 14));
        int dx = mx + skx * (2 * y - H) / (2 * H), dy = my + sky * (2 * y - H) / (2 * H);
        const uint8_t * s = scene + ((y + M) * S - dy) * SW + M * S - dx;
        for (int x = 0; x < W; x++)
            line[x] = 2048 + s[x * S] * gain[(raw_info.cfa_pattern >> (((y & 1) * 2 + (x & 1)) * 8)) & 3] + rand_n(5);
        ps_pack_line_dng(line, W, p);
        for (int i = 0; i < W / 8 * 7; i++) p[i] = (p[i] << 8) | (p[i] >> 8);
    }
    frames_seen++;
}

/* ---- time; a new frame every 50 ms */
static void vsync(void)
{
    if (edmac_ptr && raw_users > 0)
    {
        /* The old frame is being replaced from top to bottom */
        int half = sizeof(frame_buf) / 2;
        if (!edmac_half) { make_frame(); memcpy(edmac_ptr, frame_buf, half); edmac_half = 1; }
        else { memcpy((char *) edmac_ptr + half, frame_buf + half, half); edmac_ptr = 0; edmac_half = 0; }
    }
    if (moving && sw1_state)
    {
        if (!rand_n(8)) { tx = rand_n(80) - 40; ty = rand_n(80) - 40; }
        mx += COERCE(tx - mx, -3, 3); my += COERCE(ty - my, -3, 3);
    }
    pixshift_vsync(0);
    if (abort_after_frames && frames_seen >= abort_after_frames) CHECK(pixshift_keypress(MODULE_KEY_MENU) == 0);
}
static void photo_step(void);
/* the task that reads ahead: at once, or only when somebody waits for it */
static void (*late_task)(void); static int late;
void msleep(int ms) { if (late_task) { void (*f)(void) = late_task; late_task = 0; f(); } while (ms > 0) { clock_ms += 10; ms -= 10; photo_step(); if (clock_ms % 50 == 0 && !photo_dir) vsync(); } }
/* combining takes time */
int get_ms_clock(void) { if (ps_running && !raw_users) clock_ms += 120; return clock_ms; }
void SW1(int v, int wait) { sw1_state = v; msleep(wait); }
int raw_lv_settings_still_valid(void) { return !(mode_change_at && frames_seen >= mode_change_at); }
void raw_lv_redirect_edmac(void * p) { edmac_ptr = p; edmac_half = 0; }
void raw_lv_request(void) { raw_users++; }
void raw_lv_release(void) { raw_users--; edmac_ptr = 0; }
int raw_update_params(void) { return raw_users > 0; }

/* ---- memory */
struct memChunk { void * p; int size; struct memChunk * next; };
struct memSuite { struct memChunk * first; };
void * fio_malloc(size_t n) { allocs++; char * p = malloc(n + 64); memset(p, 0xA5, n + 64); return p; }
void fio_free(void * p) { for (int i = 0; i < 1; i++) allocs--; free(p); }
static struct memSuite * suite(int n)
{
    if (!n) return 0;
    struct memSuite * s = calloc(1, sizeof(*s)); allocs++;
    for (int i = 0; i < n; i++)
    {
        struct memChunk * c = calloc(1, sizeof(*c));
        c->size = chunk_size; c->p = malloc(c->size); c->next = s->first; s->first = c;
    }
    return s;
}
static void free_suite(struct memSuite * s) { CHECK(!late_task); /* or it would be read into */ while (s->first) { struct memChunk * c = s->first; s->first = c->next; free(c->p); free(c); } free(s); allocs--; }
struct memSuite * srm_malloc_suite(int n) { (void) n; CHECK(!menu_video); return suite(slots_srm); }
static int must_be_saved(void);
struct memSuite * shoot_malloc_suite(size_t n) { (void) n; CHECK(must_be_saved()); return suite(slots_shoot); }
void srm_free_suite(struct memSuite * s) { free_suite(s); }
void shoot_free_suite(struct memSuite * s) { free_suite(s); }
struct memChunk * GetFirstChunkFromSuite(struct memSuite * s) { return s->first; }
struct memChunk * GetNextMemoryChunk(struct memSuite * s, struct memChunk * c) { (void) s; return c->next; }
int GetSizeOfMemoryChunk(struct memChunk * c) { return c->size; }
void * GetMemoryAddressOfMemoryChunk(struct memChunk * c) { return c->p; }

/* ---- card */
#define BLK (1 << 20)
struct mock_file { char name[100]; uint8_t * blk[64]; int size, pos, open; };
static void file_free(struct mock_file * f) { for (int i = 0; i < 64; i++) free(f->blk[i]); memset(f, 0, sizeof(*f)); }
static void file_copy(struct mock_file * f, int pos, void * p, int n, int write)
{
    for (int m; n > 0; n -= m, pos += m, p = (char *) p + m)
    {
        uint8_t ** b = &f->blk[pos / BLK]; m = MIN(n, BLK - pos % BLK);
        if (!*b && !(*b = malloc(BLK))) { printf("simulator out of memory\n"); exit(1); }
        if (write) memcpy(*b + pos % BLK, p, m); else memcpy(p, *b + pos % BLK, m);
    }
}
#define FILES 40
static struct mock_file files[FILES];
static struct mock_file * find(const char * n) { for (int i = 0; i < FILES; i++) if (files[i].name[0] && !strcmp(files[i].name, n)) return &files[i]; return 0; }
struct mock_file * FIO_CreateFile(const char * n)
{
    struct mock_file * f = find(n);
    for (int i = 0; !f && i < FILES; i++) if (!files[i].name[0]) f = &files[i];
    if (!f) abort();
    file_free(f); strcpy(f->name, n); f->open = 1; return f;
}
struct mock_file * FIO_OpenFile(const char * n, unsigned m) { (void) m; struct mock_file * f = find(n); if (f) { CHECK(!f->open); f->open = 1; f->pos = 0; } return f; }
void FIO_CloseFile(struct mock_file * f) { CHECK(f->open); f->open = 0; }
int FIO_ReadFile(struct mock_file * f, void * p, size_t n) { CHECK(f->open); n = MIN((int) n, f->size - f->pos); file_copy(f, f->pos, p, n, 0); f->pos += n; return n; }
int FIO_WriteFile(struct mock_file * f, const void * p, size_t n)
{
    CHECK(f->open);
    if ((int) n > card_free) return -1;
    card_free -= n;
    file_copy(f, f->pos, (void *) p, n, 1); f->pos += n; f->size = MAX(f->size, f->pos); return n;
}
int64_t FIO_SeekSkipFile(struct mock_file * f, int64_t o, int w) { CHECK(f->open && w == SEEK_SET && o >= 0 && o <= f->size); return f->pos = o; }
int FIO_RemoveFile(const char * n) { struct mock_file * f = find(n); if (!f) return -1; CHECK(!f->open); if (strstr(n, ".TMP")) removed_tmp++; file_free(f); return 0; }
int is_file(const char * n) { return find(n) != 0; }
const char * get_dcim_dir(void) { return "B:/DCIM/100CANON"; }
static struct card_info card = {9997};
struct card_info * get_shooting_card(void) { return &card; }
int get_free_space_32k(const struct card_info * c) { (void) c; return 100000; }

/* ---- rest */
int raw2iso(int x) { (void) x; return 100; }
int get_current_shutter_reciprocal_x1000(void) { return 100000; }
int save_dng(char * n, struct raw_info * r)
{
    /* all sources must be intact, and byte swapped here as the real one does */
    int16_t line[W]; ps_unpack_line((uint8_t *) r->buffer + 100 * r->pitch, W, line);
    CHECK(line[0] > 2048 && line[0] < 12000 && strstr(n, ".DNG"));
    memset(r->buffer, 0, r->frame_size); sources++; return 1;
}
static void burst_shown(const char *);
void beep(void) {}
/* a message to another processor: not too many */
static int prolonged, prolonged_ms = -10000;
void powersave_prolong(void) { CHECK(clock_ms - prolonged_ms >= 900 || ++prolonged < 6); if (clock_ms - prolonged_ms >= 900) prolonged = 0; prolonged_ms = clock_ms; }
int is_manual_focus(void) { return 1; }
void bmp_printf(int f, int x, int y, const char * fmt, ...)
{
    (void) f; (void) x; (void) y; char b[200]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
    int p;
    if (photo_dir) { burst_shown(b); return; }
    if (abort_at_render && sscanf(b, "Pixel shift: rendering %d", &p) == 1 && p >= 50) pixshift_keypress(MODULE_KEY_MENU);
}
void NotifyBox(int t, const char * fmt, ...) { (void) t; va_list a; va_start(a, fmt); vsnprintf(last_msg, sizeof(last_msg), fmt, a); va_end(a); }
int menu_get_value_from_script(const char * m, const char * e)
{
    (void) m; if (!strcmp(e, "RAW video")) return menu_video; if (!strcmp(e, "Half-Shutter")) return menu_half; return -1;
}
int menu_set_str_value_from_script(const char * m, const char * e, char * s, int v)
{
    (void) m; (void) s; if (!strcmp(e, "RAW video")) menu_video = v; if (!strcmp(e, "Half-Shutter")) menu_half = v; return 1;
}
void menu_add(const char * n, struct menu_entry * e, int c) { (void) n; (void) e; (void) c; }

/* ---- Canon's decoder */
enum { HW_NONE, HW_GOOD, HW_WRONG, HW_LAZY, HW_FAILS };
static int hw, hw_calls;
int ps_hw_ready(void) { return hw != HW_NONE; }
static const uint8_t * hw_src; static int hw_left;
static int hw_read(void * ctx, uint8_t * p, int n) { (void) ctx; n = MIN(n, hw_left); memcpy(p, hw_src, n); hw_src += n; hw_left -= n; return n; }
int ps_hw_decode(const struct ps_cr2 * c, void * src, void * dst)
{
    static uint8_t work[PS_CR2_WORK], buf[4096];
    struct ps_cr2_in in = { hw_read, 0, buf, sizeof(buf) };
    hw_calls++; hw_src = src; hw_left = c->size;
    CHECK(((uintptr_t) src & 63) == 0 && ((uintptr_t) dst & 63) == 0 && is_file("ML/SETTINGS/PSHIFT.HW") == (hw_calls == 1));
    if (hw == HW_FAILS) return 0;
    if (hw == HW_LAZY) return 1;
    int ok = ps_cr2_decode(c, &in, dst, work, 0);
    if (hw == HW_WRONG) ((uint8_t *) dst)[c->width / 8 * 14 * 3 + 20] ^= 1;
    return ok;
}

/* its JPEG encoder; shares hardware with LiveView */
int hw_encode(const uint8_t *, int, int, uint8_t *);
static int jhw, jhw_running, jhw_size, jhw_calls, jhw_fail_at, lv_paused;
void PauseLiveView(void) { CHECK(lv && !lv_paused); lv = 0; lv_paused = 1; }
int ResumeLiveView(void) { CHECK(lv_paused && !jhw_running); lv = 1; lv_paused = 0; return 1; }
int ps_hw_jpeg_ready(void) { return jhw; }
int ps_hw_jpeg_start(const void * yuv, int w, int h, void * out)
{
    CHECK(!jhw_running && !(w & 15) && !(h & 7) && !((uintptr_t) yuv & 63) && !((uintptr_t) out & 63));
    if (lv) return 0;
    jhw_running = 1; jhw_calls++;
    jhw_size = jhw_calls == jhw_fail_at ? 0 : hw_encode(yuv, w, h, out);
    memset((void *) yuv, 0x55, w * h * 2);     /* nobody may count on it afterwards */
    if (jhw_size) memset((char *) out + jhw_size, 0xFF, 7), jhw_size += 7;
    return 1;
}
int ps_hw_jpeg_finish(void) { CHECK(jhw_running); jhw_running = 0; return jhw_size; }

/* ---- scenarios */
static int count_files(void);
static void run(const char * title, int srm, int shoot)
{
    static const int32_t cm[18] = {6602,10000, -841,10000, -939,10000, -4472,10000, 12458,10000, 2247,10000, -975,10000, 2039,10000, 6148,10000};
    raw_info = (struct raw_info) { .width = W, .height = H, .pitch = W / 8 * 14, .frame_size = sizeof(frame_buf), .bits_per_pixel = 14,
        .black_level = 2048, .white_level = 15000, .cfa_pattern = 0x02010100, .active_area = {0, 0, W, H} };
    memcpy(raw_info.color_matrix1, cm, sizeof(cm));
    slots_srm = srm; slots_shoot = shoot; card_free = card_free ? card_free : 0x7fffffff;
    menu_video = 3; menu_half = 2; frames_seen = mx = my = tx = ty = sources = removed_tmp = 0; rnd = 1; last_msg[0] = 0; clock_ms = 0;
    pixshift_task();
    printf("-- %s: %s\n", title, last_msg);
    /* always left as found */
    CHECK(!ps_running); CHECK(allocs == 0); CHECK(raw_users == 0); CHECK(sw1_state == 0); CHECK(menu_video == 3 && menu_half == 2); CHECK(!cap_state);
    for (int i = 0; i < FILES; i++) CHECK(!files[i].open);
    CHECK(!is_file("B:/DCIM/100CANON/PSHIFT.TMP"));
    abort_at_render = abort_after_frames = card_free = mode_change_at = 0; moving = 1;
}
/* ---- photos: from files made by test_burst.py */
int shooting_mode, drive_mode, pic_quality = 0x4060000, gui_state, ml_shutdown_requested;
static int stuck, half, busy_until, shots, next_shot, saved, touch_at, cancel_at, menu_open, tasks;
static int hold, no_focus;
int get_halfshutter_pressed(void) { return half || sw1_state || hold; }
static int sw2_state, af_off;
void SW2(int v, int wait) { (void) wait; (void) v; CHECK(!"button pressed by software"); }
int lens_setup_af(int x) { (void) x; CHECK(!"setting changed"); return 1; }
void lens_cleanup_af(void) { af_off = 0; }
int is_movie_mode(void) { return 0; }
int is_bulb_mode(void) { return 0; }
int is_intervalometer_running(void) { return 0; }
int is_hdr_bracketing_enabled(void) { return 0; }
int raw2shutter_ms(int x) { return x; }
int is_continuous_drive(void) { return drive_mode == DRIVE_CONTINUOUS; }
int gui_menu_shown(void) { return menu_open; }
void lens_set_drivemode(int m) { (void) m; CHECK(!"setting changed"); }
char * get_file_prefix(void) { return "IMG_"; }
void task_create(const char * n, int p, int st, void * f, void * a) { (void) n; (void) p; (void) st; (void) a; if (!strcmp(n, "pixshift_read")) { CHECK(!late_task); if (late) { late_task = (void (*)(void)) f; return; } } else tasks++; ((void (*)(void)) f)(); CHECK(!late_task); }
static void job_state(uint32_t v) { lens_info.job_state = v; prop_PROP_LAST_JOB_STATE(0, 0, &v, 4); }
static void shoot(void) { CHECK(!ps_burst_fusing); if (lens_info.job_state == 3) job_state(2); shots++; busy_until = MAX(busy_until, clock_ms) + 400; job_state(3); }
/* files arrive some time after the shot */
static int jam, sleepy;
static void photo_step(void)
{
    if (!photo_dir) return;
    if (hold && drive_mode == 1 && clock_ms >= next_shot) { shoot(); next_shot = clock_ms + 250; hold--; }
    if (jam && saved >= jam) { if (lens_info.job_state) job_state(0); return; }
    if (sleepy && saved == 2 && clock_ms < sleepy) { if (lens_info.job_state) job_state(0); return; }
    if (saved == shots || clock_ms < busy_until - (shots - saved - 1) * 400) return;
    char name[200]; static uint8_t tmp[4096]; int n;
    snprintf(name, sizeof(name), "%s/%d.cr2", photo_dir, saved % 8);
    FILE_ * in = fopen(name, "rb");
    if (!in) { printf("missing %s\n", name); exit(1); }
    saved++; card.file_number = DCIM_WRAP(card.file_number + 1);
    snprintf(name, sizeof(name), "B:/DCIM/100CANON/IMG_%04d.CR2", card.file_number);
    struct mock_file * f = FIO_CreateFile(name);
    while ((n = fread(tmp, 1, sizeof(tmp), in)) > 0) FIO_WriteFile(f, tmp, n);
    FIO_CloseFile(f); fclose(in);
    job_state(saved == shots ? 0 : 2);
}
/* Canon's count of unfinished photos; jam: the camera stops saving after so many */
static int jam, no_count, sleepy;
int ps_hw_unsaved(void) { return no_count ? -1 : shots - saved; }
int take_a_pic(int af) { CHECK(af == AF_DONT_CHANGE && !half && saved == shots); if (!no_focus) { shoot(); msleep(100); } return 0; }
static void burst_shown(const char * b)
{
    int p;
    CHECK(!menu_open);
    if (stuck) gui_state = GUISTATE_PLAYMENU;
    if (sscanf(b, "Pixel shift: combining %d", &p) != 1) p = -1;
    if (touch_at && p >= touch_at) { half = 1; touch_at = 0; }
    if (cancel_at && p >= cancel_at) { CHECK(pixshift_keypress(MODULE_KEY_PLAY) == 1); CHECK(pixshift_keypress(MODULE_KEY_MENU) == 0); cancel_at = 0; }
}
static void user_waits(int ms) { while (ms > 0) { msleep(50); ms -= 50; ps_burst_poll(); if (stuck && !ps_burst_fusing) gui_state = 0; if (half && !ps_burst_fusing && !lens_info.job_state) { half = 0; } } }
static void clear_card(void) { for (int i = 0; i < FILES; i++) file_free(&files[i]); }
static int photos(void) { int n = 0; for (int i = 0; i < FILES; i++) n += strstr(files[i].name, ".CR2") != 0; return n; }
static void tidy(const char * title)
{
    printf("-- %s: %s\n", title, last_msg);
    CHECK(!ps_running && !ps_burst_fusing && allocs == 0 && !is_file("B:/DCIM/100CANON/PSHIFT.TMP") && !sw1_state && !sw2_state && !af_off); drive_mode = 0;
    for (int i = 0; i < FILES; i++) CHECK(!files[i].open);
    last_msg[0] = 0;
}
#define OUT(n, e) is_file("B:/DCIM/100CANON/PSH_000" #n "." e)

static int must_be_saved(void) { return !photo_dir || shots == saved; }
static int count_files(void) { int n = 0; for (int i = 0; i < FILES; i++) n += files[i].name[0] && !strstr(files[i].name, ".LOG"); return n; }
static int same(const char * a, const char * b)
{
    struct mock_file * x = find(a), * y = find(b);
    if (!x || !y || x->size < 100000 || x->size != y->size) return 0;
    for (int i = 0; i < x->size; i++) if (x->blk[i / BLK][i % BLK] != y->blk[i / BLK][i % BLK]) return 0;
    return 1;
}
static void dump(const char * n, const char * dir)
{
    char path[300]; snprintf(path, sizeof(path), "%s/%s", dir, strrchr(n, '/') + 1);
    struct mock_file * f = find(n); FILE_ * o = fopen(path, "wb");
    if (o) { for (int i = 0; i < f->size; i += BLK) fwrite(f->blk[i / BLK], 1, MIN(BLK, f->size - i), o); fclose(o); }
}
#define D "B:/DCIM/100CANON/"

static int same(const char * a, const char * b);
static void dump(const char * n, const char * dir);
static void photo_tests(const char * dir)
{
    photo_dir = dir; clear_card(); card_free = 0x7fffffff; clock_ms = 0; chunk_size = 2200000;
    slots_shoot = 8; slots_srm = 0; ps_out_format = 2; cfg_sources = 0; last_msg[0] = 0;
    ps_burst_size = 1; ps_burst_mode = 0; ps_burst_poll();
    shoot(); user_waits(20000);
    CHECK(shots == 1 && photos() == 1); tidy("switched off");

    /* one photo -> burst -> picture, without doing anything else; file numbers wrap around */
    clear_card(); shots = saved = 0; ps_burst_mode = 1, ps_burst_later = 0; ps_save_all = 1;
    shoot(); user_waits(30000);
    CHECK(photos() >= 6 && photos() <= 7 && OUT(1, "DNG") && OUT(1, "JPG") && !OUT(2, "DNG")); tidy("one photo, all shots saved");
    dump("B:/DCIM/100CANON/PSH_0001.DNG", dir); dump("B:/DCIM/100CANON/PSH_0001.JPG", dir);

    /* the same photos again, with memory for a single frame, and this time while the menu is open.
     * These were not taken just now, so they stay, no matter what the setting is */
    ps_save_all = 0;
    #define SAME(n) (same("B:/DCIM/100CANON/PSH_0001.DNG", "B:/DCIM/100CANON/PSH_000" #n ".DNG") && same("B:/DCIM/100CANON/PSH_0001.JPG", "B:/DCIM/100CANON/PSH_000" #n ".JPG"))
    slots_shoot = 1; menu_open = 1; ps_burst_fuse_now(); menu_open = 0;
    CHECK(SAME(2) && photos() >= 6); tidy("again, one buffer, frames on card");
    slots_shoot = 3; ps_burst_fuse_now(); CHECK(SAME(3)); tidy("three buffers");

    /* hardware decoder: same result; if it doesn't work, we do without it, and only try once */
    slots_shoot = 8; hw = HW_GOOD; FIO_CloseFile(FIO_CreateFile("ML/SETTINGS/PSHIFT.HW")); hw_calls = 0;
    ps_burst_fuse_now(); CHECK(SAME(4) && !hw_calls && !ps_burst_hw && !is_file("ML/SETTINGS/PSHIFT.HW")); tidy("it hung the last time: not again");
    FIO_RemoveFile("B:/DCIM/100CANON/PSH_0004.DNG"); FIO_RemoveFile("B:/DCIM/100CANON/PSH_0004.JPG"); ps_burst_hw = 1;
    late = 1; ps_burst_fuse_now(); late = 0; CHECK(SAME(4) && hw_calls >= 6 && ps_burst_hw); tidy("Canon decoder");
    hw = HW_WRONG; hw_calls = 1; ps_burst_fuse_now(); CHECK(SAME(5) && hw_calls == 2 && !ps_burst_hw); tidy("wrong pixels");
    hw = HW_LAZY; ps_burst_hw = 1; ps_burst_fuse_now(); CHECK(SAME(6) && hw_calls == 3 && !ps_burst_hw); tidy("doesn't do anything");
    hw = HW_FAILS; ps_burst_hw = 1; ps_burst_fuse_now(); CHECK(SAME(7) && hw_calls == 4 && !ps_burst_hw); tidy("timeout");
    CHECK(!is_file("ML/SETTINGS/PSHIFT.HW")); hw = HW_GOOD; ps_burst_hw = 1;

    /* hardware JPEG encoder */
    chunk_size = 2700000; jhw = 1; ps_burst_fuse_now(); CHECK(jhw_calls == 1728 / 128 + 1 && lv && ps_burst_hw && is_file("B:/DCIM/100CANON/PSH_0008.JPG"));
    CHECK(same("B:/DCIM/100CANON/PSH_0001.DNG", "B:/DCIM/100CANON/PSH_0008.DNG")); dump("B:/DCIM/100CANON/PSH_0008.JPG", dir); tidy("Canon encoder");
    FIO_RemoveFile("B:/DCIM/100CANON/PSH_0007.DNG"); FIO_RemoveFile("B:/DCIM/100CANON/PSH_0008.DNG"); FIO_RemoveFile("B:/DCIM/100CANON/PSH_0006.DNG");
    slots_shoot = 3; ps_burst_fuse_now(); CHECK(same("B:/DCIM/100CANON/PSH_0008.JPG", "B:/DCIM/100CANON/PSH_0009.JPG")); tidy("Canon encoder, frames on card"); slots_shoot = 8;
    FIO_RemoveFile("B:/DCIM/100CANON/PSH_0009.JPG"); FIO_RemoveFile("B:/DCIM/100CANON/PSH_0009.DNG");
    jhw_fail_at = jhw_calls + 5; ps_burst_fuse_now(); CHECK(same("B:/DCIM/100CANON/PSH_0001.JPG", "B:/DCIM/100CANON/PSH_0009.JPG") && !ps_burst_hw && lv); tidy("Canon encoder fails in the middle");
    ps_burst_hw = 1; cancel_at = 50; ps_burst_fuse_now(); CHECK(!cancel_at && lv && !jhw_running && !is_file("B:/DCIM/100CANON/PSH_0010.JPG")); tidy("cancelled while encoding"); chunk_size = 2200000;

    /* nothing is deleted the first few times */
    clear_card(); shots = saved = 0; ps_burst_size = 0; ps_burst_frames = 3; ps_out_format = 1; ps_proven = 2;
    shoot(); user_waits(30000); CHECK(OUT(1, "JPG") && photos() == 3 && ps_proven == 3 && strstr(last_msg, "originals are kept")); tidy("first photos");

    /* only one photo in the end; new photo while fusing the last one */
    clear_card(); shots = saved = 0; ps_burst_size = 0; ps_burst_frames = 3; ps_out_format = 0;
    shoot(); touch_at = 50; for (int i = 0; i < 600 && touch_at; i++) user_waits(50);
    CHECK(!touch_at && !OUT(1, "DNG") && photos() == 3 && ps_burst_waiting() == 1); tidy("interrupted");
    shoot(); user_waits(1000);
    CHECK(photos() == 6 && ps_burst_waiting() == 2);
    user_waits(30000);
    CHECK(OUT(1, "DNG") && OUT(2, "DNG") && !OUT(3, "DNG") && photos() == 0 && count_files() == 2 && ps_burst_waiting() == 0); tidy("two bursts, done later");
    clear_card(); shots = saved = 0; ps_out_format = 1; shoot(); user_waits(30000);
    CHECK(OUT(1, "JPG") && count_files() == 1); tidy("one press, one file");

    /* fusing fails: nothing may be deleted */
    clear_card(); shots = saved = 0; shoot(); while (photos() < 3) user_waits(50);
    CHECK(!OUT(1, "JPG")); card_free = 100000; user_waits(30000);
    CHECK(!OUT(1, "JPG") && photos() == 3 && count_files() == 3); tidy("card full, all shots still there"); card_free = 0x7fffffff;

    /* the user holds the button in continuous mode: only those photos, whatever the setting is */
    clear_card(); shots = saved = 0; drive_mode = 1; hold = 5; user_waits(40000);
    CHECK(shots == 5 && OUT(1, "JPG") && count_files() == 1); tidy("Canon's own burst");
    /* no focus: use what we have, or leave the only one alone */
    clear_card(); shots = saved = 0; no_focus = 1; shoot(); user_waits(30000); no_focus = 0;
    CHECK(shots == 1 && photos() == 1 && count_files() == 1 && ps_burst_waiting() == 0); tidy("no focus");

    /* something in the camera is always busy: don't try forever, and don't delete anything */
    clear_card(); shots = saved = 0; shoot(); while (photos() < 3) user_waits(50);
    stuck = 1; user_waits(60000); stuck = 0;
    CHECK(!OUT(1, "JPG") && photos() == 3 && ps_burst_waiting() == 0 && strstr(last_msg, "reason 5")); tidy("always busy"); gui_state = 0;
    dump("ML/SETTINGS/PSHIFT.LOG", dir);

    /* The camera pauses while saving, job state says idle: must wait until all are there.
     * Then the same without Canon's count */
    for (no_count = 0; no_count < 2; no_count++)
    {
        clear_card(); shots = saved = 0; sleepy = clock_ms + 15000; shoot(); user_waits(60000);
        CHECK(shots == 3 && OUT(1, "JPG") && count_files() == 1); tidy("slow card"); sleepy = 0;

        /* it never finishes: hands off (memory is checked in shoot_malloc_suite) */
        clear_card(); shots = saved = 0; jam = 1; shoot(); user_waits(90000);
        CHECK(!OUT(1, "JPG") && photos() == 1 && ps_burst_waiting() == 0 && strstr(last_msg, "stuck")); tidy("stuck while saving"); jam = 0;
        /* it goes on after all: that's not a new photo */
        int s = shots; user_waits(20000); CHECK(shots == s && photos() == s && ps_burst_waiting() == 0);
        if (no_count) { no_count = 0; user_waits(100); no_count = 1; }
    }
    no_count = 0;

    /* fuse on demand only; cancel */
    clear_card(); shots = saved = 0; ps_burst_later = 1; ps_out_format = 1;
    shoot(); user_waits(30000);
    CHECK(!OUT(1, "JPG") && ps_burst_waiting() == 1);
    int before = photos();
    late = 1; cancel_at = 10; ps_burst_fuse_now(); CHECK(!cancel_at && !late_task && !OUT(1, "JPG")); late = 0;
    cancel_at = 30; ps_burst_fuse_now(); CHECK(!cancel_at && !OUT(1, "JPG") && ps_burst_waiting() == 0 && photos() == before); tidy("cancelled");
    ps_burst_fuse_now(); CHECK(OUT(1, "JPG") && !OUT(1, "DNG") && photos() == before); tidy("last burst on card");

    /* things that go wrong */
    card_free = 100000; ps_burst_fuse_now(); CHECK(!OUT(2, "JPG")); tidy("card full"); card_free = 0x7fffffff;
    slots_shoot = 0; ps_burst_fuse_now(); CHECK(!OUT(2, "JPG")); tidy("no memory");
    slots_srm = 1; menu_video = 0; ps_burst_fuse_now(); CHECK(OUT(2, "JPG")); tidy("other kind of memory"); slots_shoot = 8;
    char n[60]; snprintf(n, sizeof(n), "B:/DCIM/100CANON/IMG_%04d.CR2", DCIM_WRAP(card.file_number - 1));
    struct mock_file * f = find(n);
    f->size /= 2; late = 1; ps_burst_fuse_now(); late = 0; CHECK(OUT(3, "JPG") && ps_burst_hw); tidy("damaged photo in the middle");
    shoot(); while (saved < shots) msleep(50);
    clear_card(); ps_burst_fuse_now(); tidy("nothing to do");
    shots = saved = 0; pic_quality = 0x3010000; ps_burst_mode = 1, ps_burst_later = 0; shoot(); user_waits(20000);
    CHECK(shots == 1); tidy("JPEG only");
}

int main(int argc, char ** argv)
{
    if (argc > 2) { photo_tests(argv[2]); printf(fails ? "PHOTO TEST FAILED\n" : "photo test OK\n"); return fails != 0; }
    make_scene(); ps_out_format = 2;
    moving = 1; lens_info.wb_mode = WB_KELVIN; lens_info.kelvin = 4500;
    run("in memory", 10, 10);
    CHECK(count_files() == 2 && !removed_tmp);
    CHECK(find(D "PSH_0001.DNG") && find(D "PSH_0001.DNG")->size > W * H * 6);
    run("one buffer, frames on card", 1, 0);
    CHECK(removed_tmp == 1);
    CHECK(same(D "PSH_0001.DNG", D "PSH_0002.DNG")); CHECK(same(D "PSH_0001.JPG", D "PSH_0002.JPG"));
    cfg_frames = 32; ps_out_format = 1; cfg_sources = 1; lens_info.wb_mode = WB_AUTO;
    run("32 frames on card, JPEG, auto WB, sources", 0, 2);
    CHECK(sources == 32 && count_files() == 5);
    cfg_frames = 16; ps_out_format = 2;
    abort_after_frames = 7; run("cancel while capturing", 1, 0);
    abort_at_render = 1; run("cancel while rendering", 1, 0);
    mode_change_at = 5; run("video mode changed", 10, 10);
    card_free = 5 * sizeof(frame_buf); run("card full while capturing", 1, 0);
    card_free = 17 * sizeof(frame_buf); run("card full while rendering", 1, 0);
    run("no memory", 0, 0);
    moving = 0; run("no motion", 1, 0);
    CHECK(count_files() == 5);
    if (argc > 1) { dump(D "PSH_0001.JPG", argv[1]); dump(D "PSH_0001.DNG", argv[1]); dump(D "PSH_0003.JPG", argv[1]); }
    printf(fails ? "GLUE TEST FAILED\n" : "glue test OK\n");
    return fails != 0;
}
