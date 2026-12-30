/* Prints a checksum of the whole pipeline. Must be the same on ARM and host,
 * which catches alignment, overflow and compiler issues. See run_tests.sh. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../pixshift/ps_core.h"

#define W 512
#define H 400
#define N 6

static uint32_t hash(uint32_t x) { x ^= x >> 16; x *= 0x45d9f3b; x ^= x >> 16; x *= 0x45d9f3b; return x ^ (x >> 16); }

/* smooth value noise at 1/256 px positions */
static int scene(int x, int y)
{
    int v = 0;
    for (int o = 9; o <= 13; o++)
    {
        int s = 1 << o, i = x >> o, j = y >> o, fx = (x & (s-1)) >> (o-8), fy = (y & (s-1)) >> (o-8);
        #define P(a,b) (int)(hash((a) * 7919 + (b) * 104729 + o) & 1023)
        v += ((P(i,j) * (256-fx) + P(i+1,j) * fx) * (256-fy) + (P(i,j+1) * (256-fx) + P(i+1,j+1) * fx) * fy) >> 16;
    }
    return 2048 + v * 2;
}

int main(void)
{
    static uint16_t frames[N][W / 8 * 7 * H], c0[PS_CELLS_W * PS_CELLS_H], c1[PS_CELLS_W * PS_CELLS_H];
    static const int d[N][2] = {{0,0}, {300,-120}, {-900,640}, {2000,3000}, {77,1100}, {-4500,-2600}};
    static struct ps_plan plan; static struct ps_render r;
    const void * ptr[N];
    struct ps_shift s[N] = {{0,0,0}};
    struct ps_geom g = {W, H, W / 8 * 14, 0, 0, W, H, 0x02010100};
    struct ps_cells ref = {.px = c0}, cur = {.px = c1};
    uint32_t sum = 0;

    for (int k = 0; k < N; k++)
    {
        ptr[k] = frames[k];
        for (int y = 0; y < H; y++)
        {
            uint16_t line[W];
            for (int x = 0; x < W; x++) line[x] = scene((x + 100) * 256 - d[k][0], (y + 100) * 256 - d[k][1]);
            uint16_t * p = frames[k] + y * W / 8 * 7;
            ps_pack_line_dng(line, W, p);
            for (int i = 0; i < W / 8 * 7; i++) p[i] = (p[i] << 8) | (p[i] >> 8);
        }
        ps_extract_cells(&g, frames[k], k ? &cur : &ref);
        if (k && !ps_register(&ref, &cur, &s[k])) { printf("registration failed\n"); return 1; }
        if (abs(s[k].dx - d[k][0]) > 16 || abs(s[k].dy - d[k][1]) > 16) { printf("bad shift %d: %d,%d expected %d,%d\n", k, s[k].dx, s[k].dy, d[k][0], d[k][1]); return 1; }
    }
    if (!ps_make_plan(&g, s, N, 8, &plan)) return 1;
    void * mem = malloc(ps_render_mem(&g, N));
    ps_render_init(&r, &g, &plan, ptr, N, mem);
    for (int y = 0; y < plan.h * 2; y++)
    {
        const uint16_t * o = ps_render_row(&r, y);
        for (int x = 0; x < plan.w * 2; x++) sum = sum * 31 + (o[x] >> 3);
    }
    /* floats may round differently in the last bit, hence shifts and weights are shown separately */
    for (int k = 1; k < N; k++) printf("%d,%d ", s[k].dx, s[k].dy);
    printf("%dx%d checksum %08x\n", plan.w * 2, plan.h * 2, (unsigned) sum);
    return 0;
}
