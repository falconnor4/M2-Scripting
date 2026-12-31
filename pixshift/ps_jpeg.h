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
    /* for square roots, see ps_color_codes */
    int sub[3], sq[3];
    int32_t k[10];              /* constants for ps_color_uyvy, right before the table */
    uint8_t tone[2048];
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
    int nbits;                          /* still free */
    int dc[3];
    uint8_t q[2][64];                   /* natural order */
    struct ps_zz { int32_t pos, rq; } zz[2][65];    /* zigzag order: where it is, 1 / quantizer */
    uint32_t huff[2][2][256];           /* [dc/ac][luma/chroma] */
};

/* These write to j->out; the caller empties the buffer between calls. */
void ps_jpeg_begin(struct ps_jpeg * j, int width, int height, int quality);
/* y: 16 lines of width pixels, cb and cr: 8 lines of width / 2; width is a multiple of 16, pointers of 4 */
void ps_jpeg_mcu(struct ps_jpeg * j, const uint8_t * y, const uint8_t * cb, const uint8_t * cr, int width);
void ps_jpeg_end(struct ps_jpeg * j);

/* A picture made of bands, each of them a complete 4:2:2 JPEG file from the camera's
 * hardware, with the same tables. They are joined with restart markers.
 * Where is the compressed data? Returns 0 if this is not what we expect */
int ps_jpeg_find_data(const uint8_t * file, int size, int width, int height, int * start, int * end);
/* Header for all bands, from the first one; returns its size, up to PS_JPEG_HEADER_MAX */
int ps_jpeg_join_header(const uint8_t * file, int start, int width, int height, int band_height, int orientation, uint8_t * out);
/* one row of pixels for the hardware; dst is only written, 32 bits at once */
void ps_jpeg_uyvy(const uint8_t * y, const uint8_t * cb, const uint8_t * cr, int width, uint32_t * dst);

/* Two rows of green (2x) and one of red and blue (1x) -> Y, Cb, Cr */
void ps_color_rows(const struct ps_color * c, const uint16_t * g0, const uint16_t * g1,
                   const uint16_t * r, const uint16_t * b, int width,
                   uint8_t * y0, uint8_t * y1, uint8_t * cb, uint8_t * cr);

/* The same for output of pt_render_band (square roots). Faster */
void ps_color_init_codes(struct ps_color * c, int offset, int range /* of levels, including offset */);   /* after ps_color_init */
void ps_color_codes(const struct ps_color * c, const uint16_t * g0, const uint16_t * g1,
                    const uint16_t * r, const uint16_t * b, int width,
                    uint8_t * y0, uint8_t * y1, uint8_t * cb, uint8_t * cr);
/* And the same again, for the camera's encoder: UYVY, U and V signed. Everything is in the cache:
 * two rows of green, PS_COLOR_ROW bytes apart; red, and blue half as far away; green aligned to 32 bits. n: blocks of 2x2 pixels; dst: two rows, stride bytes apart */
#define PS_COLOR_ROW 256
void ps_color_uyvy(const struct ps_color * c, const uint16_t * g, const uint16_t * rb, int n, uint32_t * dst, int stride);

#endif
