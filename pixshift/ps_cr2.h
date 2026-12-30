/* pixshift: Canon CR2 reader (portable). GPL v2 or later. */
#ifndef _ps_cr2_h_
#define _ps_cr2_h_

#include <stdint.h>

#define PS_CR2_HEAD (256 * 1024)        /* enough for all metadata */

struct ps_cr2
{
    int width, height;                  /* whole sensor, including masked areas */
    int x1, y1, x2, y2;                 /* image area */
    int slices, slice_w, last_w;
    uint32_t offset, size;              /* compressed raw data */
    int time;                           /* seconds, only good for comparing */
    int iso, shutter_us, aperture_x10, focal_mm, orientation;
    int gain_r, gain_b;                 /* white balance as shot, Q12; 0 = unknown */
};

/* returns 0 if this is not something we can decode */
int ps_cr2_parse(const uint8_t * head, uint32_t size, struct ps_cr2 * c);

/* Lossless JPEG, one or more vertical slices -> 14-bit packed, same layout as LiveView raw */
struct ps_cr2_in
{
    int (*read)(void * ctx, uint8_t * buf, int size);   /* returns number of bytes read */
    void * ctx;
    uint8_t * buf;
    int buf_size;
};
#define PS_CR2_WORK (32 * 1024)                          /* bytes of work memory */
/* percent: called now and then; return 0 to cancel. Returns 0 on error */
int ps_cr2_decode(const struct ps_cr2 * c, const struct ps_cr2_in * in, void * frame, void * work, int (*progress)(int percent));
/* are the first rows of this frame right? (it was decoded by somebody else) */
int ps_cr2_check(const struct ps_cr2 * c, const struct ps_cr2_in * in, const void * frame, void * work, int rows);

#endif
