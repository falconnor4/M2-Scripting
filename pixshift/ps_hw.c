/* pixshift: the camera's hardware for compressed images. GPL v2 or later.
 *
 * RAW: The camera has hardware for lossless JPEG. Magic Lantern found it, and uses it
 * for playing compressed raw video (modules/silent/lossless.c). Canon's firmware
 * uses the same functions for developing CR2 photos in playback mode, and that is
 * where the meaning of the parameters comes from: tag 0xC640 (slices) goes
 * straight into them.
 *
 * JPEG: the functions are those that Canon's creative filters use, after changing
 * a photo in memory (./DevelopPath/JpegEncodePath.c). The hardware writes all
 * headers, too. */

#include <module.h>
#include <dryos.h>
#include <exmem.h>
#include "ps_hw.h"

struct decode_args
{
    void * dst;
    int depth;                          /* 4 = 14 bits */
    int packed;                         /* 0 = 16 bits per pixel */
    int slice_w, last_w, slices;        /* slices: without the last one */
    int y_2, height, y_mul;
};

/* EOS M2, 1.0.3 */
#define SETUP    0xFF44D5A0             /* locks the hardware, too */
#define START    0xFF44D668
#define CLEANUP  0xFF44D7CC
#define CANCEL   0xFF44D808             /* used by Canon after a timeout */
#define TRY_LOCK 0xFF2CB6F0             /* TryLockEngineResources; bit 0 set = failed */
#define UNLOCK   0xFF2CB380
#define STATE    0x9EE74                /* [3] = initialized, [4] = resources, [5] = 0 idle, 1 busy, 2 cancelled */

static struct semaphore * done_sem = 0;

/* the functions must be where they are supposed to be */
static int check_code(const uint32_t (*code)[2], int n)
{
    if (!is_camera("EOSM2", "1.0.3")) return 0;
    for (int i = 0; i < n; i++)
        if (*(volatile uint32_t *) code[i][0] != code[i][1]) return 0;
    return 1;
}

/* Canon's functions wait for as long as it takes; don't start that, if somebody else has the hardware */
static int wait_for_hardware(uint32_t entry, const volatile uint32_t * busy)
{
    int  (*try_lock)(uint32_t) = (void *) TRY_LOCK;
    void (*unlock)(uint32_t) = (void *) UNLOCK;
    for (int t = 0; *busy || (try_lock(entry) & 1); t++)
    {
        if (t == 100) return 0;
        msleep(20);
    }
    unlock(entry);
    return 1;
}

/* Canon's own count (./Job/Job.c); it says "Job Done" when this gets to 0. The job state
 * property is not enough: it can be 0 while there are still photos to be saved. */
#define JOBS        0x93D28             /* [8] = unfinished photos */
#define JOBS_CODE   0xFF22BD74          /* the code that counts down */
#define JOBS_CODE_2 0xFF22BD7C
#define JOBS_CODE_3 0xFF22BD80
#define JOBS_PTR    0xFF22C004

int ps_hw_unsaved(void)
{
    static int ready = -1;
    if (ready < 0)
    {
        static const uint32_t code[][2] = {
            {JOBS_CODE, 0xE5970020}, {JOBS_CODE_2, 0xE2400001}, {JOBS_CODE_3, 0xE5870020}, {JOBS_PTR, JOBS},
        };
        ready = check_code(code, COUNT(code));
    }
    if (!ready) return -1;
    int n = ((volatile uint32_t *) JOBS)[8];
    return n >= 0 && n < 1000 ? n : -1;
}

int ps_hw_ready(void)
{
    static int ready = -1;
    if (ready < 0)
    {
        static const uint32_t code[][2] = {
            {SETUP, 0xE92D407C}, {START, 0xE92D4070}, {CLEANUP, 0xE92D4070}, {CANCEL, 0xE92D407C}, {TRY_LOCK, 0xE92D4070}, {UNLOCK, 0xE92D47FC},
        };
        ready = check_code(code, COUNT(code));
        if (ready) done_sem = create_named_semaphore("pixshift_decode", 0);
        if (!done_sem) ready = 0;
    }
    volatile uint32_t * state = (volatile uint32_t *) STATE;
    return ready && state[3] == 1 && state[4];
}

static void read_cbr(int * ctx) { (void) ctx; }
static void done_cbr(int * ctx) { (void) ctx; give_semaphore(done_sem); }

int ps_hw_decode(const struct ps_cr2 * c, void * src, void * dst)
{
    void (*setup)(struct decode_args *, void (*)(int *), void (*)(int *), int *, int *) = (void *) SETUP;
    void (*start)(struct memSuite *) = (void *) START;
    void (*cleanup)(void) = (void *) CLEANUP;
    void (*cancel)(void) = (void *) CANCEL;
    volatile uint32_t * state = (volatile uint32_t *) STATE;
    if (!ps_hw_ready()) return 0;

    if (!wait_for_hardware(state[4], &state[5])) return 0;

    struct memSuite * suite = CreateMemorySuite(src, (c->size + 511) & ~511, 0);
    if (!suite) return 0;

    struct decode_args args = {
        .dst = dst, .depth = 4, .packed = 1,
        .slice_w = c->slice_w, .last_w = c->last_w, .slices = c->slices - 1,
        .height = c->height,
    };
    static int error;                   /* set from an interrupt */
    error = 0;
    while (take_semaphore(done_sem, 1) == 0);   /* left over? */
    setup(&args, read_cbr, done_cbr, &error, &error);
    start(suite);
    int ok = take_semaphore(done_sem, 3000) == 0;
    if (!ok) cancel();                  /* unlocks; cleanup then only resets the state */
    cleanup();
    DeleteMemorySuite(suite);
    return ok && !*(volatile int *) &error;
}

/* ------------------------------------------------------------------- JPEG */

struct encode_args
{
    int format;                         /* 1 = UYVY */
    const void * yuv;
    int pitch, x, y;                    /* in pixels */
    int width, height;
    int one1, one2;                     /* always the same */
    int bits1, bits2;
    void * out;
    int quality;                        /* 4, 8 or 10 in Canon code */
    int blocks_w, blocks_h;             /* computed */
    int size, error;                    /* result */
    int unused[8];
};

#define ENC_ARGS   0xFF7BB130
#define ENC_CBR    0xFF7BB868
#define ENC_START  0xFF7BB3DC           /* locks the hardware */
#define ENC_STOP   0xFF7BB7C0           /* unlocks; Canon calls it after a timeout as well */
#define ENC_NO_CBR 0xFF7BB878
#define ENC_STATE  0xAFF54              /* [0] = abort, [1] = working, [6] = initialized, [11] = resources, [21] = quality table */

static struct semaphore * enc_sem = 0;
static struct encode_args enc;          /* used by the hardware until ENC_STOP */

int ps_hw_jpeg_ready(void)
{
    static int ready = -1;
    if (ready < 0)
    {
        static const uint32_t code[][2] = {
            {ENC_ARGS, 0xE92D4070}, {ENC_CBR, 0xE51F257C}, {ENC_START, 0xE92D41F0}, {ENC_STOP, 0xE92D4010}, {ENC_NO_CBR, 0xE51F0534},
            {TRY_LOCK, 0xE92D4070}, {UNLOCK, 0xE92D47FC},
        };
        ready = check_code(code, COUNT(code));
        if (ready) enc_sem = create_named_semaphore("pixshift_encode", 0);
        if (!enc_sem) ready = 0;
    }
    volatile uint32_t * state = (volatile uint32_t *) ENC_STATE;
    return ready && state[6] == 1 && state[11] && state[21];
}

static void enc_done(int ctx) { (void) ctx; give_semaphore(enc_sem); }

int ps_hw_jpeg_start(const void * yuv, int width, int height, void * out)
{
    void (*set_args)(struct encode_args *) = (void *) ENC_ARGS;
    void (*set_cbr)(void (*)(int), int) = (void *) ENC_CBR;
    void (*start)(void) = (void *) ENC_START;
    volatile uint32_t * state = (volatile uint32_t *) ENC_STATE;
    if (!ps_hw_jpeg_ready() || state[0] || !wait_for_hardware(state[11], &state[1])) return 0;

    enc = (struct encode_args) {
        .format = 1, .yuv = yuv, .pitch = width, .width = width, .height = height,
        .one1 = 1, .one2 = 1, .bits1 = 8, .bits2 = 8, .out = out, .quality = 8,
    };
    while (take_semaphore(enc_sem, 1) == 0);    /* left over? */
    set_args(&enc);
    set_cbr(enc_done, 0);
    start();
    return 1;
}

int ps_hw_jpeg_finish(void)
{
    void (*stop)(void) = (void *) ENC_STOP;
    void (*no_cbr)(void) = (void *) ENC_NO_CBR;
    int ok = take_semaphore(enc_sem, 2000) == 0;
    stop();
    no_cbr();
    volatile struct encode_args * e = &enc;
    return ok && !e->error ? e->size : 0;
}
