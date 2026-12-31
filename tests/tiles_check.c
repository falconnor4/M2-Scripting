/* Alignment and fusion of rotated frames, with buffers of exactly the documented
 * size (for the address sanitizer), and results that must be the same on ARM. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../pixshift/ps_tiles.h"
#include "../pixshift/ps_jpeg.h"

#define N 5
static uint32_t hash(uint32_t x) { x ^= x >> 16; x *= 0x45d9f3b; x ^= x >> 16; x *= 0x45d9f3b; return x ^ (x >> 16); }
static int scene(int x, int y)          /* 1/256 px */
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

/* The fast way to finished colours must give the same as the slow one, except for rounding.
 * Colours out of range, too: contrast is much higher than in the scene. Returns the worst difference */
static int compare(const struct ps_color * c, const uint16_t * g, uint16_t * const rb[2], const uint32_t * yuv, int W, int H, int64_t * total)
{
    int worst = 0;
    uint8_t * y = malloc(W * 2), * cb = malloc(W / 2), * cr = malloc(W / 2); uint32_t * line = malloc(W * 2);
    for (int i = 0; i < H; i++)
    {
        int e = i & ~1;
        ps_color_codes(c, g + e * W, g + (e + 1) * W, rb[0] + e / 2 * (W / 2), rb[1] + e / 2 * (W / 2), W, y, y + W, cb, cr);
        ps_jpeg_uyvy(y + (i & 1) * W, cb, cr, W, line);
        for (int x = 0; x < W * 2; x++)
        {
            int d = abs(((int8_t *) line)[x] - ((const int8_t *)(yuv + i * (W / 2)))[x]);
            if (x & 1) d = abs(((uint8_t *) line)[x] - ((const uint8_t *)(yuv + i * (W / 2)))[x]);
            *total += d; if (d > worst) worst = d;
        }
    }
    free(y); free(cb); free(cr); free(line);
    return worst;
}

static int run(int W, int H, int x1, int y1, int partial)
{
    static const int m[N][3] = {{0,0,0}, {700,-300,40}, {-5000,2600,-90}, {1111,9000,150}, {-130,-80,-20}};   /* shift; rotation in 1/65536 */
    struct ps_geom g = {W, H, W / 8 * 14, x1, y1, W, H, 0x02010100};
    struct pt_set s; memset(&s, 0, sizeof(s));
    s.g = g; s.n = N; pt_set_levels(&s, 2048, 15000, 8);
    static uint8_t lut[PT_CODES]; pt_make_codes(&s, lut);
    int16_t * line = malloc(W * 4); uint16_t * al = malloc(PT_ALIGN_MEM); void * mem = malloc(PT_TILE_MEM); void * tmp[N * 2];
    for (int k = 0; k < N; k++)
    {
        uint8_t * f = tmp[k] = malloc(g.pitch * H); s.map[k].px = tmp[N + k] = malloc(pt_map_size(&g));
        for (int y = 0; y < H; y++)
        {
            for (int x = 0; x < W; x++)
                line[x] = x < x1 || y < y1 ? 2048 : scene((x + 100) * 256 - m[k][0] + (y - H / 2) * m[k][2] / 256, (y + 100) * 256 - m[k][1] - (x - W / 2) * m[k][2] / 256);
            ps_pack_line((uint16_t *) line, W, f + y * g.pitch);
        }
        s.data[k] = f; s.lines[k] = H;
        pt_make_map(&g, f, 2048, &s.map[k], line);
        pt_align(&s, k, f, al);
        if (!s.usable[k]) { printf("frame %d not aligned\n", k); return 0; }
        if (k & 1) pt_encode(&g, f, f, lut);            /* in place, or not */
        else { uint8_t * e = malloc(W * H); pt_encode(&g, f, e, lut); free(f); s.data[k] = tmp[k] = e; }
    }
    int used = pt_prepare(&s);
    printf("%dx%d: %d used, ref %d;", W, H, used, s.ref);
    if (used != N) return 0;
    int single = 0;
    for (int pass = 0; pass < 3; pass++)     /* 1x, 2x from one frame, 2x from all */
    {
        int scale = pass ? 2 : 1;
        for (int k = 0; k < N; k++) s.usable[k] = pass != 1 || k == s.ref;
        struct pt_out o; memset(&o, 0, sizeof(o)); pt_out_init(&s, &o, scale); o.sharpen = 50; pt_init_mem(&o, mem);
        int band = o.w * scale * PT_TILE_H * scale; uint32_t sum = 0; int64_t err = 0;
        o.raw = malloc(band * 2); o.green = malloc(band * 2); o.rb[0] = malloc(band / 2); o.rb[1] = malloc(band / 2);
        static const int32_t matrix[18] = {6602,10000, -841,10000, -939,10000, -4472,10000, 12458,10000, 2247,10000, -975,10000, 2039,10000, 6148,10000};
        static struct ps_color color;
        ps_color_init(&color, matrix, 8000, 6000, pass == 2 ? 4000 : 2048, pass == 2 ? 8000 : 15000);
        ps_color_init_codes(&color, s.offset + (pass == 2 ? 1952 : 0), s.white - s.black + s.offset);
        o.color = &color; o.yuv = malloc(band * 2); uint32_t ysum = 0; int64_t diff = 0; int worst = 0;
        for (int y = 0; y < o.h; y += PT_TILE_H)
        {
            uint8_t * part[N];
            for (int k = 0; k < N && partial; k++)      /* only the lines we asked for are there */
            {
                int a, b; pt_line_range(&s, k, o.y0 + y, o.y0 + y + PT_TILE_H, &a, &b);
                part[k] = malloc((b - a) * W); memcpy(part[k], (uint8_t *) tmp[k] + a * W, (b - a) * W);
                s.data[k] = part[k]; s.first[k] = a; s.lines[k] = b - a;
            }
            pt_render_band(&s, &o, y, mem);
            int d = compare(&color, o.green, o.rb, o.yuv, o.w * scale, PT_TILE_H * scale, &diff);
            if (d > worst) worst = d;
            for (int i = 0; i < band / 2; i++) ysum = ysum * 31 + o.yuv[i];
            for (int k = 0; k < N && partial; k++) { free(part[k]); s.data[k] = tmp[k]; s.first[k] = 0; s.lines[k] = H; }
            for (int i = 0; i < band; i++) sum += (o.raw[i] >> 4) + (o.green[i] >> 4);
            for (int i = 0; i < band / 4; i++) sum += (o.rb[0][i] >> 4) + (o.rb[1][i] >> 4);
            pt_decode_row(&s, o.raw, o.w * scale);
            for (int x = 0; x < o.w * scale; x += 7)
                err += abs(o.raw[x] - scene((o.x0 + 100) * 256 + ((2 * x + 1) * 128 / scale - 128) - m[s.ref][0] + (o.y0 + y - H / 2) * m[s.ref][2] / 256,
                    (o.y0 + y + 100) * 256 + (128 / scale - 128) - m[s.ref][1] - (o.x0 + x / scale - W / 2) * m[s.ref][2] / 256));
        }
        /* rounded a lot: floats may differ in the last bit */
        int mean = err / ((o.w * scale + 6) / 7 * (o.h / PT_TILE_H));
        printf(" x%d%s: %dx%d mean %u error %d rejected %d;", scale, pass == 1 ? " single" : "", o.w, o.h, (unsigned)(sum / (band * 5 / 2) * 4), mean, o.rejected);
        printf(" yuv %08x max diff %d avg %d/1000;", (unsigned) ysum, worst, (int)(diff * 1000 / ((int64_t) band * 2 * (o.h / PT_TILE_H))));
        free(o.yuv); free(o.raw); free(o.green); free(o.rb[0]); free(o.rb[1]);
        if (pass == 1) single = mean;
        if (pass == 2 && mean * 5 > single * 4) { printf(" not much better than a single frame\n"); return 0; }
    }
    printf("\n");
    for (int k = 0; k < 2 * N; k++) free(tmp[k]);
    free(line); free(al); free(mem);
    return 1;
}

int main(void) { return !(run(1016, 760, 72, 52, 1) && run(976, 720, 0, 0, 0)); }
