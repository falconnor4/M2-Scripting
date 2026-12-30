/* Prints a checksum of the whole pipeline. Must be the same on ARM and host,
 * which catches alignment, overflow and compiler issues. See run_tests.sh. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../pixshift/ps_core.h"
#include "../pixshift/ps_jpeg.h"

#define W 512
#define H 1104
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
    static uint16_t frames[N][W / 8 * 7 * H], c0[PS_WINDOWS][PS_CELLS_W * PS_CELLS_H], c1[PS_CELLS_W * PS_CELLS_H];
    static const int d[N][2] = {{0,0}, {300,-120}, {-900,640}, {2000,3000}, {77,1100}, {-4500,-2600}};
    static struct ps_plan plan; static struct ps_jplan jplan; static struct ps_render r;
    static struct ps_color color; static struct ps_jpeg jpeg; static uint8_t jbuf[8192];
    static struct ps_motion mot[N]; struct ps_area area;
    struct ps_shift s[N];
    struct ps_geom g = {W, H, W / 8 * 14, 0, 0, W, H, 0x02010100};
    struct ps_cells ref[PS_WINDOWS], cur = {.px = c1};
    uint32_t sum = 0, jsum = 0;
    static const int32_t matrix[18] = {6602,10000, -841,10000, -939,10000, -4472,10000, 12458,10000, 2247,10000, -975,10000, 2039,10000, 6148,10000};

    for (int k = 0; k < N; k++)
    {
        for (int y = 0; y < H; y++)
        {
            uint16_t line[W];
            for (int x = 0; x < W; x++) line[x] = scene((x + 100) * 256 - d[k][0], (y + 100) * 256 - d[k][1]);
            uint16_t * p = frames[k] + y * W / 8 * 7;
            ps_pack_line_dng(line, W, p);
            for (int i = 0; i < W / 8 * 7; i++) p[i] = (p[i] << 8) | (p[i] >> 8);
        }
        for (int w = 0; w < PS_WINDOWS; w++)
        {
            struct ps_shift * m = &mot[k].s[w];
            ref[w].px = c0[w];
            ps_extract_cells(&g, frames[k], w, k ? &cur : &ref[w]);
            if (k && !ps_register(&ref[w], &cur, m)) { printf("registration failed\n"); return 1; }
            if (abs(m->dx - d[k][0]) > 16 || abs(m->dy - d[k][1]) > 16) { printf("bad shift %d/%d: %d,%d expected %d,%d\n", k, w, m->dx, m->dy, d[k][0], d[k][1]); return 1; }
        }
    }
    if (!ps_find_area(&g, mot, N, &area)) return 1;
    void * mem = malloc(ps_render_mem(&g, N));
    ps_render_init(&r, &g, &area, N, mem);
    for (int k = 0; k < N; k++) { r.data[k] = frames[k]; r.first[k] = 0; }
    ps_color_init(&color, matrix, 8000, 6000, 2048, 15000);
    jpeg.out = jbuf;
    ps_jpeg_begin(&jpeg, area.w * 2, area.h * 2, 95);
    static int8_t py[16 * W * 2], cb[8 * W], cr[8 * W];
    for (int y = 0; y < area.h * 2; y++)
    {
        if (y % (PS_BAND * PS_SCALE) == 0)
        {
            for (int k = 0; k < N; k++) ps_shift_at(&g, &mot[k], area.y0 + y / PS_SCALE + PS_BAND / 2, &s[k]);
            if (!ps_make_plan(g.cfa, s, N, 0, &plan) || !ps_make_jplan(g.cfa, s, N, 50, &jplan)) return 1;
        }
        const uint16_t * o = ps_render_row(&r, &plan, y);
        for (int x = 0; x < area.w * 2; x++) sum = sum * 31 + (o[x] >> 3);
        if (y & 1) continue;
        int i = y & 15, w = area.w * 2;
        ps_color_rows(&color, ps_render_green(&r, &jplan, y, 0), ps_render_green(&r, &jplan, y + 1, 1),
            ps_render_rb(&r, &jplan, 0, y / 2), ps_render_rb(&r, &jplan, 1, y / 2), w, py + i * w, py + (i + 1) * w, cb + i / 2 * w / 2, cr + i / 2 * w / 2);
        if (i == 14) for (int x = 0; x < w; x += 16)
        {
            int16_t by[4][64], bb[64], br[64];
            ps_jpeg_get_mcu(py, cb, cr, w, x, by, bb, br);
            ps_jpeg_mcu(&jpeg, by, bb, br);
            for (uint8_t * p = jbuf; p < jpeg.out; p++) jsum = jsum * 31 + *p;
            jpeg.out = jbuf;
        }
    }
    /* floats may round differently in the last bit, hence shifts and weights are shown separately */
    for (int k = 1; k < N; k++) printf("%d,%d ", mot[k].s[1].dx, mot[k].s[1].dy);
    printf("%dx%d raw %08x jpeg %08x\n", area.w * 2, area.h * 2, (unsigned) sum, (unsigned) jsum);
    return 0;
}
