/* pixshift: things shared by the two capture modes (Magic Lantern side).
 * All modules live in one namespace, hence the prefixes. GPL v2 or later. */
#ifndef _glue_h_
#define _glue_h_

#include <dryos.h>
#include <raw.h>
#include "ps_core.h"
#include "ps_jpeg.h"

#define WRITE_SIZE   (512 * 1024)
#define EVICT_SIZE   (256 * 1024)
#define JPEG_QUALITY 95

extern volatile int ps_running;            /* one job at a time */
extern volatile int ps_abort_req;          /* user pressed a key */

void ps_progress(const char * what, int percent);
void ps_evict_cache(const void * mem);     /* mem: EVICT_SIZE bytes of ordinary memory */
int  ps_add_slots(struct memSuite * suite, void ** slots, int count, int max, int frame_size);
int  ps_next_number(void);

struct ps_output
{
    FILE * f;
    char name[100];
    uint8_t * buf;                      /* WRITE_SIZE bytes */
    int used;
    int ok;
};

int  ps_out_open(struct ps_output * o, const char * dir, int num, const char * ext);
void ps_out_flush(struct ps_output * o);
void ps_out_close(struct ps_output * o, int keep);
void ps_jpeg_flush(struct ps_output * o, struct ps_jpeg * j);
/* 16 lines of Y, 8 of Cb and Cr: one row of JPEG blocks */
void ps_jpeg_blocks(struct ps_output * o, struct ps_jpeg * j, const uint8_t * planes, int W);

/* burst.c: photos, handheld */
enum { PS_BURST_OFF, PS_BURST_AUTO, PS_BURST_MANUAL };
extern int ps_burst_mode, ps_burst_frames, ps_burst_size, ps_save_all, ps_burst_hw;     /* menu */
extern volatile int ps_burst_fusing;
extern int ps_out_format, ps_out_sharpen;     /* 0 = DNG, 1 = JPEG, 2 = both; 0 ... 10 */
void ps_burst_poll(void);                  /* from shoot task */
void ps_burst_job_state(int state);     /* from property handler */
void ps_burst_fuse_now(void);              /* task */
int  ps_burst_step_aside(void);            /* returns 1 when no fusion is running any more */
int  ps_burst_waiting(void);               /* how many are waiting */

#endif
