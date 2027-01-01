/* pixshift: alignment and fusion of handheld photos (portable). GPL v2 or later. */
#ifndef _ps_tiles_h_
#define _ps_tiles_h_

#include "ps_core.h"

#define PT_MAX_FRAMES 16
#define PT_BLOCK      16        /* sensor pixels per overview pixel */
#define PT_GRID_X     5         /* alignment windows */
#define PT_GRID_Y     4
#define PT_WIN_W      96        /* in cells of 4x4 pixels */
#define PT_WIN_H      80
#define PT_TILE_H     16
#define PT_TILE_MAX   64
#define PT_MAX_SCALE  2

/* 1/16 size brightness overview of a frame */
struct pt_map { int w, h; uint16_t * px; };

/* Displacement in 1/256 px as a quadratic function of position. That is enough
 * for small camera rotations around any axis, and for lens distortion. */
struct pt_warp
{
    float c[2][6];              /* 1, x, y, xx, xy, yy; -1..1 over the image */
    int windows;                /* how many windows agreed */
    int err;                    /* worst disagreement, 1/256 px */
};

struct pt_set
{
    struct ps_geom g;
    int black, white;
    int out_white;                      /* white level of the result */
    int n, ref;
    const void * data[PT_MAX_FRAMES];   /* 8-bit frames */
    int first[PT_MAX_FRAMES];           /* first sensor line in memory ... */
    int lines[PT_MAX_FRAMES];           /* ... and how many */
    struct pt_map map[PT_MAX_FRAMES];
    struct pt_warp warp[PT_MAX_FRAMES]; /* from frame 0 to this one */
    int usable[PT_MAX_FRAMES];
    int sharp[PT_MAX_FRAMES];
    int gain[PT_MAX_FRAMES];            /* Q12, to match brightness of the reference */
    int offset;                         /* of codes, see pt_encode */
};

/* What happened in the last pt_align, for finding problems. Windows: where in this frame
 * (relative to the reference), first and last measurement (1/256 px) */
struct pt_debug
{
    int sx, sy;                     /* rough movement, px */
    int found;                      /* windows with a first measurement */
    int reason;                     /* 0 = ok, 1 = these don't fit together, 2 = nor the better ones, 3 = doesn't settle, 4 = not accurate enough */
    int passes, left, err;
    struct { int x, y, ok0, d0[2], ok, d[2], err; } w[PT_GRID_X * PT_GRID_Y];
};
extern struct pt_debug pt_debug;
int  pt_map_size(const struct ps_geom * g);                 /* bytes */
void pt_make_map(const struct ps_geom * g, const void * frame, int black, struct pt_map * m, int16_t * line_buf /* 2 * width */);

/* bytes needed for alignment windows of the first frame, and one for the others */
#define PT_ALIGN_MEM (PT_GRID_X * PT_GRID_Y * 2 * PT_WIN_W * PT_WIN_H * 2)
/* Call for each frame in order, as soon as its map is ready. All of the frame must be in memory. */
int  pt_align(struct pt_set * s, int k, const void * frame, uint16_t * mem);
/* When done: choose the reference, match brightness. Returns number of usable frames. */
int  pt_prepare(struct pt_set * s);

/* For fusion, frames are converted to 8 bits per pixel (without padding; src == dst is allowed) */
#define PT_CODES 4096
void pt_set_levels(struct pt_set * s, int black, int white, int noise /* standard deviation */);
void pt_make_codes(const struct pt_set * s, uint8_t * lut);
void pt_encode(const struct ps_geom * g, const void * src, uint8_t * dst, const uint8_t * lut);
/* output of pt_render_band (code * 64) -> 14-bit levels */
void pt_decode_row(const struct pt_set * s, uint16_t * row, int n);

/* where is pixel (x,y) of the reference to be found in frame k? displacement in 1/256 px */
void pt_displacement(const struct pt_set * s, int x, int y, int (*d)[2]);
/* range of lines needed from frame k, for output lines y0 .. y1-1 */
void pt_line_range(const struct pt_set * s, int k, int y0, int y1, int * first, int * last);

struct pt_out
{
    int scale;                          /* 1 or 2 */
    int x0, y0, w, h;                   /* area of the reference that is rendered */
    int sharpen;                        /* for JPEG, percent */
    int tile_w;
    int total, rejected;                /* how many tiles were skipped because something had moved */
    uint16_t * raw;                     /* PT_TILE_H * scale rows of w * scale pixels, or 0; codes * 64 */
    uint16_t * green;                   /* same */
    uint16_t * rb[2];                   /* half of that in both directions */
    uint32_t * yuv;                     /* finished colours, UYVY (U, V signed), same size, or 0; needs color */
    const struct ps_color * color;
};

void pt_out_init(const struct pt_set * s, struct pt_out * o, int scale);
#define PT_TILE_MEM 10240
/* render lines y ... y + PT_TILE_H - 1 (sensor lines, relative to y0) */
void pt_render_band(const struct pt_set * s, struct pt_out * o, int y, void * mem);
/* after pt_out_init */
void pt_init_mem(const struct pt_out * o, void * mem);

#endif
