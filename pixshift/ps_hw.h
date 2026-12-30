/* pixshift: the camera's hardware for compressed images. GPL v2 or later. */
#ifndef _ps_hw_h_
#define _ps_hw_h_

#include "ps_cr2.h"

/* is there one that we know how to use? */
int ps_hw_ready(void);
/* src: compressed data, dst: 14 bits per pixel; both uncached, aligned to 64 bytes.
 * Returns 0 if it didn't work; check the result anyway, with ps_cr2_check. */
int ps_hw_decode(const struct ps_cr2 * c, void * src, void * dst);

/* Photos taken, but not completely saved yet; -1 if we can't know */
int ps_hw_unsaved(void);

/* JPEG encoder. LiveView needs the same hardware, so it must be paused.
 * yuv: UYVY, U and V signed; everything uncached, aligned to 64 bytes. Width must
 * be a multiple of 16, height of 8. The result is a complete file, 4:2:2. */
int ps_hw_jpeg_ready(void);
int ps_hw_jpeg_start(const void * yuv, int width, int height, void * out);  /* returns 0 if it didn't work */
int ps_hw_jpeg_finish(void);                                    /* always call it after start; returns size, 0 = failed */

#endif
