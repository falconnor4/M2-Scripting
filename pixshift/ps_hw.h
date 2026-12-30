/* pixshift: Canon's own decoder for raw photos. GPL v2 or later. */
#ifndef _ps_hw_h_
#define _ps_hw_h_

#include "ps_cr2.h"

/* is there one that we know how to use? */
int ps_hw_ready(void);
/* src: compressed data, dst: 14 bits per pixel; both uncached, aligned to 64 bytes.
 * Returns 0 if it didn't work; check the result anyway, with ps_cr2_check. */
int ps_hw_decode(const struct ps_cr2 * c, void * src, void * dst);

#endif
