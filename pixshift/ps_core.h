/* pixshift: portable core (no Magic Lantern dependencies, tested on the host).
 * License: GPL v2 or later, like Magic Lantern. */
#ifndef _ps_core_h_
#define _ps_core_h_

#include <stdint.h>

#define PS_MAX_FRAMES 32
#define PS_WINDOWS    3     /* registration windows: top, centre, bottom */
#define PS_MAX_TAPS   8

/* Output scale. 3x was tried: in simulation it was at best 1 dB better than
 * enlarging the 2x image, and no better at all with noise, because the size of
 * the pixels blurs away anything finer. */
#define PS_SCALE      2
#define PS_PHASES     (2 * PS_SCALE)
#define PS_BAND       16    /* sensor lines rendered with the same filters */
#define PS_CELLS_W    512   /* registration window, in 2x2 Bayer cells */
#define PS_CELLS_H    384
#define PS_SEARCH     32    /* max shift in cells (= 64 sensor pixels) */
#define PS_ONE        256   /* shifts are in 1/256 sensor pixels */
#define PS_LINE_PAD   8

/* 14-bit packed raw frame geometry; x1/y1/x2/y2 = usable (active) area */
struct ps_geom
{
    int width, height, pitch;
    int x1, y1, x2, y2;
    int cfa;                /* DNG style: 0x02010100 = RGGB */
};

/* small luma image used for registration */
struct ps_cells
{
    int w, h;
    uint16_t * px;          /* PS_CELLS_W * PS_CELLS_H entries */
};

/* scene content at pixel p in the reference appears at p + (dx,dy) */
struct ps_shift
{
    int dx, dy;             /* 1/256 px */
    int err;                /* mean abs residual after alignment (cell units) */
};

/* LiveView reads the sensor line by line, for up to 1/3 second, while the
 * image keeps drifting; so each frame has a shift that depends on the row. */
struct ps_motion { struct ps_shift s[PS_WINDOWS]; };

struct ps_tap { int16_t frame, di, dj, w; };    /* w: Q13 */

struct ps_area { int x0, y0, w, h; };           /* sensor area being rendered */

/* Filters for raw (Bayer) output. Output pixels have the same position relative
 * to the sensor's Bayer pattern every PS_PHASES pixels: [Y % PS_PHASES][X % PS_PHASES] */
struct ps_plan
{
    int worst;              /* worst distance to nearest real sample, 1/256 px */
    int noise_pct;          /* mean output noise vs. a single frame, percent */
    struct ps_tap tap[PS_PHASES][PS_PHASES][PS_MAX_TAPS];
};

/* filters for JPEG: full green, red and blue at half resolution (chroma is subsampled) */
struct ps_jplan
{
    struct ps_tap g[PS_PHASES][PS_PHASES][PS_MAX_TAPS];
    struct ps_tap rb[2][PS_SCALE][PS_SCALE][PS_MAX_TAPS];   /* [0=R 1=B][y][x] */
};

struct ps_render
{
    const struct ps_geom * g;
    struct ps_area area;
    int nframes, line_len;
    /* raw data of each frame, starting with line "first" (only part of the
     * frame has to be in memory); may be changed between rows */
    const void * data[PS_MAX_FRAMES];
    int first[PS_MAX_FRAMES];
    int tag[PS_MAX_FRAMES][4];
    int16_t * lines;                            /* unpacked line cache */
    int32_t * acc;
    uint16_t * out;                             /* 4 output lines */
};

void ps_unpack_line(const void * src, int width, int16_t * dst);
void ps_pack_line(const uint16_t * src, int width, void * dst);
void ps_pack_line_dng(const uint16_t * src, int width, void * dst);

/* centre row of a registration window */
int  ps_window_row(const struct ps_geom * g, int win);
/* any position (even) and size */
void ps_extract_cells4(const struct ps_geom * g, const void * frame, int x0, int y0, int w, int h, struct ps_cells * c);
int  ps_register4(const struct ps_cells * ref, const struct ps_cells * cur, struct ps_shift * out);
void ps_extract_cells_at(const struct ps_geom * g, const void * frame, int x0, int y0, int w, int h, struct ps_cells * c);
void ps_extract_cells(const struct ps_geom * g, const void * frame, int win, struct ps_cells * c);

/* returns 1 = ok, 0 = could not be aligned (too far, or not enough detail) */
/* fine: slower; otherwise good enough for ps_refine to start from */
int  ps_register(const struct ps_cells * ref, const struct ps_cells * cur, int fine, struct ps_shift * out);

/* Improve an estimate, when the shift varies within the window (rotation): it is
 * out->dx,dy in the centre; grad[x/y][per cell to the right, down] in 1/65536 cells */
int  ps_refine(const struct ps_cells * ref, const struct ps_cells * cur, const int grad[2][2], struct ps_shift * out);

/* is the drift within this frame smooth enough to be corrected? */
int  ps_motion_ok(const struct ps_motion * m);
void ps_shift_at(const struct ps_geom * g, const struct ps_motion * m, int row, struct ps_shift * out);

/* distance (1/256 px) from s to the closest shift in list, modulo the Bayer period */
int  ps_novelty(const struct ps_shift * list, int n, const struct ps_shift * s);

/* is this shift useful, given what we already have? (rejected: since the last accepted one) */
int  ps_wanted(const struct ps_shift * list, int n, const struct ps_shift * s, int target, int rejected);

/* area covered by all frames; output size is PS_SCALE * w x PS_SCALE * h, a multiple of 16 */
int  ps_find_area(const struct ps_geom * g, const struct ps_motion * m, int n, struct ps_area * a);

/* sharpen: percent */
int  ps_make_plan(int cfa, const struct ps_shift * s, int n, int sharpen, struct ps_plan * plan);
int  ps_make_jplan(int cfa, const struct ps_shift * s, int n, int sharpen, struct ps_jplan * plan);

/* average level of each colour, ignoring clipped areas; line_buf: 2 * width entries */
void ps_channel_means(const struct ps_geom * g, const void * frame, int black, int white, int16_t * line_buf, int mean[3]);

int  ps_render_mem(const struct ps_geom * g, int nframes);      /* bytes needed by ps_render_init */
void ps_render_init(struct ps_render * r, const struct ps_geom * g, const struct ps_area * a, int nframes, void * mem);

/* render one output row (PS_SCALE * area.w pixels); returns pointer to 14-bit values */
const uint16_t * ps_render_row(struct ps_render * r, const struct ps_plan * p, int Y);
/* one row of green (0 <= buf < 2), or of red/blue (half resolution) */
const uint16_t * ps_render_green(struct ps_render * r, const struct ps_jplan * p, int Y, int buf);
const uint16_t * ps_render_rb(struct ps_render * r, const struct ps_jplan * p, int c, int y);

#define PS_DNG_HEADER_SIZE 1024
struct ps_dng_info
{
    int width, height, black, white, cfa;
    const int32_t * color_matrix;               /* 9 signed rationals */
    int gain_r, gain_b;                         /* white balance, Q12 */
    const char * model;
    int iso, shutter_us, aperture_x10, focal_mm;
    int orientation;                            /* as in EXIF; 0 = 1 = normal */
};
/* header is followed by one strip of packed 14-bit data */
void ps_dng_header(const struct ps_dng_info * d, uint8_t * buf);

#endif
