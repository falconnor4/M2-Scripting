/* Just enough of Magic Lantern to run pixshift.c on a PC; see test_glue.c. */
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define CONFIG_INT(name, var, val) int var = val
#define COUNT(x) ((int)(sizeof(x) / sizeof((x)[0])))
#define MIN(a,b) ((a) < (b) ? (a) : (b))
#define MAX(a,b) ((a) > (b) ? (a) : (b))
#define ABS(a) ((a) < 0 ? -(a) : (a))
#define COERCE(x,lo,hi) MAX(MIN((x),(hi)),(lo))
#define CACHEABLE(x) ((void *)(x))
#define FONT_MED 0
typedef FILE FILE_;
#undef FILE
#define FILE struct mock_file
struct mock_file;

struct raw_info { void * buffer; int width, height, pitch, frame_size, bits_per_pixel, black_level, white_level, cfa_pattern;
    struct { int x1, y1, x2, y2; } active_area; int32_t color_matrix1[18]; };
struct raw_capture_info { int binning_x, skipping_x, binning_y, skipping_y; };
struct lens_info { int job_state, raw_shutter, raw_iso, aperture, focal_len, wb_mode, kelvin; };
extern struct raw_info raw_info; extern struct raw_capture_info raw_capture_info; extern struct lens_info lens_info;
enum { WB_AUTO, WB_SUNNY, WB_SHADE, WB_CLOUDY, WB_TUNGSTEN, WB_FLUORESCENT, WB_FLASH, WB_KELVIN };
void PauseLiveView(void); int ResumeLiveView(void);
#define AF_DONT_CHANGE -1
extern int lv, RECORDING; extern char camera_model[];
int raw2iso(int); int get_current_shutter_reciprocal_x1000(void);
int raw_lv_settings_still_valid(void); void raw_lv_redirect_edmac(void *);
void raw_lv_request(void), raw_lv_release(void); int raw_update_params(void); int save_dng(char *, struct raw_info *);
void msleep(int); int get_ms_clock(void); void SW1(int, int); void beep(void); void powersave_prolong(void); int is_manual_focus(void);
void bmp_printf(int, int, int, const char *, ...); void NotifyBox(int, const char *, ...);
int menu_get_value_from_script(const char *, const char *);
int menu_set_str_value_from_script(const char *, const char *, char *, int);

struct memSuite; struct memChunk;
void * fio_malloc(size_t); void fio_free(void *);
struct memSuite * srm_malloc_suite(int); void srm_free_suite(struct memSuite *);
struct memSuite * shoot_malloc_suite(size_t); void shoot_free_suite(struct memSuite *);
struct memChunk * GetFirstChunkFromSuite(struct memSuite *); struct memChunk * GetNextMemoryChunk(struct memSuite *, struct memChunk *);
int GetSizeOfMemoryChunk(struct memChunk *); void * GetMemoryAddressOfMemoryChunk(struct memChunk *);

#define O_RDONLY 0
#define O_SYNC 0
FILE * FIO_CreateFile(const char *); FILE * FIO_OpenFile(const char *, unsigned); void FIO_CloseFile(FILE *);
int FIO_ReadFile(FILE *, void *, size_t); int FIO_WriteFile(FILE *, const void *, size_t);
int64_t FIO_SeekSkipFile(FILE *, int64_t, int); int FIO_RemoveFile(const char *); int is_file(const char *);
const char * get_dcim_dir(void);
struct card_info { int file_number; }; struct card_info * get_shooting_card(void); int get_free_space_32k(const struct card_info *);

/* taking photos */
#define MOD(x,m) ((((int)(x)) % ((int)(m)) + ((int)(m))) % ((int)(m)))
#define DCIM_WRAP(x) (MOD((x) - 1, 9999) + 1)
enum { SHOOTMODE_NIGHTH = 0x17, SHOOTMODE_HDR = 0x18, DRIVE_CONTINUOUS = 1, GUISTATE_PLAYMENU = 1 };
extern int shooting_mode, drive_mode, pic_quality, gui_state, ml_shutdown_requested;
int get_halfshutter_pressed(void), is_movie_mode(void), is_bulb_mode(void), is_intervalometer_running(void), is_hdr_bracketing_enabled(void);
int raw2shutter_ms(int), is_continuous_drive(void), take_a_pic(int), lens_setup_af(int), gui_menu_shown(void); void lens_set_drivemode(int), lens_cleanup_af(void), SW2(int, int);
enum { AF_ENABLE = 1, AF_DISABLE = 0 };
char * get_file_prefix(void); void task_create(const char *, int, int, void *, void *);
#define PROP_HANDLER(id) void prop_##id(unsigned int property, void * token, uint32_t * buf, unsigned int len)
#define MODULE_PROPHANDLERS_START()
#define MODULE_PROPHANDLER(id)
#define MODULE_PROPHANDLERS_END()

/* menus are only compiled */
struct menu_entry { const char * name, * help, * help2, * choices[8]; void * priv; void (*select)(void *, int); void (*update)(struct menu_entry *, void *);
    int min, max, unit, icon_type, submenu_width, depends_on, edit_mode; struct menu_entry * children; };
#define CHOICES(...) { __VA_ARGS__ }
#define MENU_UPDATE_FUNC(f) void f(struct menu_entry * entry, void * info)
#define MENU_SET_WARNING(l, ...) printf(__VA_ARGS__)
#define MENU_SET_RINFO(...) printf(__VA_ARGS__)
#define MENU_SET_VALUE(...) printf(__VA_ARGS__)
enum { MENU_WARN_NOT_WORKING, MENU_WARN_ADVICE, UNIT_TIME, IT_ACTION, IT_DICE, IT_SUBMENU };
#define MENU_EOL { 0 }
#define menu_open_submenu 0
#define run_in_separate_task 0
void menu_add(const char *, struct menu_entry *, int);
enum { MODULE_KEY_PRESS_SET, MODULE_KEY_MENU, MODULE_KEY_PLAY, MODULE_KEY_TRASH, MODULE_KEY_PRESS_ZOOMIN };
#define MODULE_INFO_START()
#define MODULE_INIT(x)   void * mock_init = x;
#define MODULE_DEINIT(x) void * mock_deinit = x;
#define MODULE_INFO_END()
#define MODULE_CBRS_START()
#define MODULE_CBR(t, f, a) void * mock_##t = f;
#define MODULE_CBRS_END()
#define MODULE_CONFIGS_START()
#define MODULE_CONFIG(x)
#define MODULE_CONFIGS_END()
