/* Runs the real pixshift.c against a simulated camera: vsync, EDMAC, memory
 * suites, card, menus. Built by run_tests.sh (32-bit, as on the camera). */
#include "../pixshift/pixshift.c"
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
static int slots_srm, slots_shoot, moving, abort_at_render, abort_after_frames, frames_seen, sources, mode_change_at;
static int card_free, mx, my, tx, ty; static uint32_t rnd;
static char last_msg[300]; static void * edmac_ptr; static int edmac_half;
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
void msleep(int ms) { while (ms > 0) { clock_ms += 10; ms -= 10; if (clock_ms % 50 == 0) vsync(); } }
int get_ms_clock(void) { return clock_ms; }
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
        c->size = sizeof(frame_buf) + 1024; c->p = malloc(c->size); c->next = s->first; s->first = c;
    }
    return s;
}
static void free_suite(struct memSuite * s) { while (s->first) { struct memChunk * c = s->first; s->first = c->next; free(c->p); free(c); } free(s); allocs--; }
struct memSuite * srm_malloc_suite(int n) { (void) n; CHECK(!menu_video); return suite(slots_srm); }
struct memSuite * shoot_malloc_suite(size_t n) { (void) n; return suite(slots_shoot); }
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
static struct mock_file files[16];
static struct mock_file * find(const char * n) { for (int i = 0; i < 16; i++) if (files[i].name[0] && !strcmp(files[i].name, n)) return &files[i]; return 0; }
struct mock_file * FIO_CreateFile(const char * n)
{
    struct mock_file * f = find(n);
    for (int i = 0; !f && i < 16; i++) if (!files[i].name[0]) f = &files[i];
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
struct card_info * get_shooting_card(void) { return 0; }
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
void beep(void) {}
void powersave_prolong(void) {}
int is_manual_focus(void) { return 1; }
void bmp_printf(int f, int x, int y, const char * fmt, ...)
{
    (void) f; (void) x; (void) y; char b[200]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
    int p; if (abort_at_render && sscanf(b, "Pixel shift: rendering %d", &p) == 1 && p >= 50) pixshift_keypress(MODULE_KEY_MENU);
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

/* ---- scenarios */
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
    CHECK(!running); CHECK(allocs == 0); CHECK(raw_users == 0); CHECK(sw1_state == 0); CHECK(menu_video == 3 && menu_half == 2); CHECK(!cap_state);
    for (int i = 0; i < 16; i++) CHECK(!files[i].open);
    CHECK(!is_file("B:/DCIM/100CANON/PSHIFT.TMP"));
    abort_at_render = abort_after_frames = card_free = mode_change_at = 0; moving = 1;
}
static int count_files(void) { int n = 0; for (int i = 0; i < 16; i++) n += files[i].name[0] != 0; return n; }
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

int main(int argc, char ** argv)
{
    make_scene();
    moving = 1; lens_info.wb_mode = WB_KELVIN; lens_info.kelvin = 4500;
    run("in memory", 10, 10);
    CHECK(count_files() == 2 && !removed_tmp);
    CHECK(find(D "PSH_0001.DNG") && find(D "PSH_0001.DNG")->size > W * H * 6);
    run("one buffer, frames on card", 1, 0);
    CHECK(removed_tmp == 1);
    CHECK(same(D "PSH_0001.DNG", D "PSH_0002.DNG")); CHECK(same(D "PSH_0001.JPG", D "PSH_0002.JPG"));
    cfg_frames = 32; cfg_format = 1; cfg_sources = 1; lens_info.wb_mode = WB_AUTO;
    run("32 frames on card, JPEG, auto WB, sources", 0, 2);
    CHECK(sources == 32 && count_files() == 5);
    cfg_frames = 16; cfg_format = 2;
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
