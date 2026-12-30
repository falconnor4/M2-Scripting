/* pixshift: Canon's own decoder for raw photos. GPL v2 or later.
 *
 * The camera has hardware for lossless JPEG. Magic Lantern found it, and uses it
 * for playing compressed raw video (modules/silent/lossless.c). Canon's firmware
 * uses the same functions for developing CR2 photos in playback mode, and that is
 * where the meaning of the parameters comes from: tag 0xC640 (slices) goes
 * straight into them. */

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

int ps_hw_ready(void)
{
    static int ready = -1;
    if (ready < 0)
    {
        /* the functions must be where they are supposed to be */
        static const uint32_t code[][2] = {
            {SETUP, 0xE92D407C}, {START, 0xE92D4070}, {CLEANUP, 0xE92D4070}, {CANCEL, 0xE92D407C}, {TRY_LOCK, 0xE92D4070}, {UNLOCK, 0xE92D47FC},
        };
        ready = is_camera("EOSM2", "1.0.3");
        for (int i = 0; ready && i < COUNT(code); i++)
            if (*(volatile uint32_t *) code[i][0] != code[i][1]) ready = 0;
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
    int  (*try_lock)(uint32_t) = (void *) TRY_LOCK;
    void (*unlock)(uint32_t) = (void *) UNLOCK;
    volatile uint32_t * state = (volatile uint32_t *) STATE;
    if (!ps_hw_ready()) return 0;

    /* Setup waits for as long as it takes; don't start that, if somebody else has the hardware */
    int t = 0;
    for (; state[5] || (try_lock(state[4]) & 1); t++)
    {
        if (t == 100) return 0;
        msleep(20);
    }
    unlock(state[4]);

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
