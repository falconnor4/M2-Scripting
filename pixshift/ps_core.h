/* pixshift: portable core (no Magic Lantern dependencies, tested on the host).
 * License: GPL v2 or later, like Magic Lantern. */
#ifndef _ps_core_h_
#define _ps_core_h_

#include <stdint.h>

#define PS_MAX_FRAMES 16
#define PS_MAX_TAPS   8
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

struct ps_tap { int16_t frame, di, dj, w; };    /* w: Q13 */

struct ps_plan
{
    int taps;
    int x0, y0, w, h;       /* sensor area being rendered; output is 2w x 2h */
    int worst;              /* worst distance to nearest real sample, 1/256 px */
    int noise_pct;          /* mean output noise vs. a single frame, percent */
    struct ps_tap tap[4][4][PS_MAX_TAPS];       /* [Y&3][X&3][] */
};

struct ps_render
{
    const struct ps_geom * g;
    const struct ps_plan * plan;
    const void * const * frames;
    int nframes;
    int line_len;
    int16_t * lines;                            /* unpacked line cache */
    int tag[PS_MAX_FRAMES][4];
    int32_t * acc;
    uint16_t * out;
};

void ps_unpack_line(const void * src, int width, int16_t * dst);
void ps_pack_line_dng(const uint16_t * src, int width, void * dst);

void ps_extract_cells(const struct ps_geom * g, const void * frame, struct ps_cells * c);

/* returns 1 = ok, 0 = could not be aligned (too far, or not enough detail) */
int  ps_register(const struct ps_cells * ref, const struct ps_cells * cur, struct ps_shift * out);

/* distance (1/256 px) from s to the closest shift in list, modulo the Bayer period */
int  ps_novelty(const struct ps_shift * list, int n, const struct ps_shift * s);

/* is this shift useful, given what we already have? (rejected: since the last accepted one) */
int  ps_wanted(const struct ps_shift * list, int n, const struct ps_shift * s, int target, int rejected);

int  ps_make_plan(const struct ps_geom * g, const struct ps_shift * s, int n, int taps, struct ps_plan * plan);

int  ps_render_mem(const struct ps_geom * g, int nframes);      /* bytes needed by ps_render_init */
void ps_render_init(struct ps_render * r, const struct ps_geom * g, const struct ps_plan * p,
                    const void * const * frames, int nframes, void * mem);
/* render one output row (2*plan->w pixels); returns pointer to 14-bit values */
const uint16_t * ps_render_row(struct ps_render * r, int Y);

#define PS_DNG_HEADER_SIZE 1024
struct ps_dng_info
{
    int width, height, black, white, cfa;
    const int32_t * color_matrix;               /* 9 signed rationals */
    const char * model;
    int iso, shutter_us, aperture_x10, focal_mm;
};
/* header is followed by one strip of packed 14-bit data */
void ps_dng_header(const struct ps_dng_info * d, uint8_t * buf);

#endif
