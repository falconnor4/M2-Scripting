/* pixshift: colour processing and baseline JPEG encoder. GPL v2 or later. */
#ifndef _ps_jpeg_h_
#define _ps_jpeg_h_

#include <stdint.h>

struct ps_color
{
    int black, range;           /* range = white - black */
    int wb[3];                  /* Q12 gains incl. normalization to 0..16383 */
    int m[3][3];                /* Q12 camera -> sRGB */
    uint8_t curve[4096];
};

/* matrix: 9 signed rationals, XYZ -> camera, as in DNG */
void ps_wb_from_kelvin(const int32_t * matrix, int kelvin, int * gain_r, int * gain_b);     /* Q12 */
/* picks the colour temperature that makes the average closest to grey */
int  ps_auto_kelvin(const int32_t * matrix, int r, int g, int b);
void ps_color_init(struct ps_color * c, const int32_t * matrix, int gain_r, int gain_b, int black, int white);

#define PS_JPEG_HEADER_MAX 1024
#define PS_JPEG_MCU_MAX    4096         /* worst case output per ps_jpeg_mcu */

struct ps_jpeg
{
    uint8_t * out;                      /* where the next byte goes */
    int orientation;                    /* as in EXIF; set before ps_jpeg_begin, 0 = none */
    uint32_t bits;
    int nbits;
    int dc[3];
    uint8_t q[2][64];                   /* natural order */
    uint32_t rq[2][64];                 /* reciprocals */
    uint16_t code[2][2][256];           /* [dc/ac][luma/chroma] */
    uint8_t size[2][2][256];
};

/* These write to j->out; the caller empties the buffer between calls. */
void ps_jpeg_begin(struct ps_jpeg * j, int width, int height, int quality);
void ps_jpeg_mcu(struct ps_jpeg * j, int16_t y[4][64], int16_t cb[64], int16_t cr[64]);
void ps_jpeg_end(struct ps_jpeg * j);

/* Two rows of green (2x) and one of red and blue (1x) -> Y, Cb, Cr (level shifted) */
void ps_color_rows(const struct ps_color * c, const uint16_t * g0, const uint16_t * g1,
                   const uint16_t * r, const uint16_t * b, int width,
                   int8_t * y0, int8_t * y1, int8_t * cb, int8_t * cr);

/* one row of 16x16 MCUs; y: 16 lines, cb/cr: 8 lines */
void ps_jpeg_get_mcu(const int8_t * y, const int8_t * cb, const int8_t * cr, int width, int x,
                     int16_t oy[4][64], int16_t ocb[64], int16_t ocr[64]);

#endif
