/* pixshift: portable core. License: GPL v2 or later.
 *
 * Why this is cheap enough for a DIGIC 5:
 *
 * All frames differ by a pure translation, so the position of every input
 * sample relative to the output grid repeats every 2x2 Bayer cell, i.e. every
 * 4x4 output pixels  Interpolation weights for irregularly spaced samples are
 * normally computed per pixel; here there are only 16 distinct sets. They are
 * solved once per strip (ps_make_plan), and rendering is a fixed-point FIR filter:
 * no per-pixel geometry, divisions, branches or accumulation buffers.
 */

#include "ps_core.h"

#pragma GCC optimize ("O2")

#define ABS(a)    ((a) < 0 ? -(a) : (a))
#define MIN(a,b)  ((a) < (b) ? (a) : (b))
#define MAX(a,b)  ((a) > (b) ? (a) : (b))

/* ---------------------------------------------------------------- packing */

/* 8 pixels in 7 little-endian halfwords, MSB first */
void ps_unpack_line(const void * src, int width, int16_t * dst)
{
    const uint16_t * p = src;
    for (int n = width / 8; n > 0; n--)
    {
        uint32_t a = p[0], b = p[1], c = p[2], d = p[3];
        dst[0] = a >> 2;
        dst[1] = ((a << 12) | (b >> 4)) & 0x3FFF;
        dst[2] = ((b << 10) | (c >> 6)) & 0x3FFF;
        dst[3] = ((c <<  8) | (d >> 8)) & 0x3FFF;
        a = p[4]; b = p[5]; c = p[6];
        dst[4] = ((d <<  6) | (a >> 10)) & 0x3FFF;
        dst[5] = ((a <<  4) | (b >> 12)) & 0x3FFF;
        dst[6] = ((b <<  2) | (c >> 14)) & 0x3FFF;
        dst[7] = c & 0x3FFF;
        p += 7;
        dst += 8;
    }
}

#define SWAP16(x) ((uint16_t)(((x) << 8) | (((x) >> 8) & 0xFF)))

/* same thing backwards */
void ps_pack_line(const uint16_t * s, int width, void * dst)
{
    uint16_t * p = dst;
    for (int n = width / 8; n > 0; n--)
    {
        uint32_t v;
        v = (s[0] <<  2) | (s[1] >> 12); p[0] = v;
        v = (s[1] <<  4) | (s[2] >> 10); p[1] = v;
        v = (s[2] <<  6) | (s[3] >>  8); p[2] = v;
        v = (s[3] <<  8) | (s[4] >>  6); p[3] = v;
        v = (s[4] << 10) | (s[5] >>  4); p[4] = v;
        v = (s[5] << 12) | (s[6] >>  2); p[5] = v;
        v = (s[6] << 14) |  s[7];        p[6] = v;
        p += 7;
        s += 8;
    }
}

/* same thing backwards, but big-endian, as DNG wants it */
void ps_pack_line_dng(const uint16_t * s, int width, void * dst)
{
    uint16_t * p = dst;
    for (int n = width / 8; n > 0; n--)
    {
        uint32_t v;
        v = (s[0] <<  2) | (s[1] >> 12); p[0] = SWAP16(v);
        v = (s[1] <<  4) | (s[2] >> 10); p[1] = SWAP16(v);
        v = (s[2] <<  6) | (s[3] >>  8); p[2] = SWAP16(v);
        v = (s[3] <<  8) | (s[4] >>  6); p[3] = SWAP16(v);
        v = (s[4] << 10) | (s[5] >>  4); p[4] = SWAP16(v);
        v = (s[5] << 12) | (s[6] >>  2); p[5] = SWAP16(v);
        v = (s[6] << 14) |  s[7];        p[6] = SWAP16(v);
        p += 7;
        s += 8;
    }
}

/* ----------------------------------------------------------- registration */

static void smooth(struct ps_cells * c);

/* cells per window, vertically */
static int window_h(const struct ps_geom * g)
{
    return MIN(PS_CELLS_H, ((g->y2 - g->y1) / 2 - 8) / PS_WINDOWS) & ~3;
}

int ps_window_row(const struct ps_geom * g, int win)
{
    int h = window_h(g);        /* the window is 2h lines tall */
    int top = g->y1 + 8 + h, bot = g->y2 - 8 - h;
    return (top + (bot - top) * win / (PS_WINDOWS - 1)) & ~1;
}

/* Each entry = R+G+G+B of one Bayer cell. This is colour
 * blind, and the 2x2 box suppresses most aliasing. */
void ps_extract_cells_at(const struct ps_geom * g, const void * frame, int x0, int y0, int w, int h, struct ps_cells * c)
{
    int16_t l0[PS_CELLS_W * 2 + 16], l1[PS_CELLS_W * 2 + 16];
    int skip = x0 & 7, len = (skip + w * 2 + 7) & ~7;
    const uint8_t * p = (const uint8_t *) frame + y0 * g->pitch + x0 / 8 * 14;
    uint16_t * out = c->px;

    c->w = w;
    c->h = h;
    for (int y = 0; y < h; y++)
    {
        ps_unpack_line(p, len, l0); p += g->pitch;
        ps_unpack_line(p, len, l1); p += g->pitch;
        const int16_t * a = l0 + skip, * b = l1 + skip;
        for (int x = 0; x < w; x++, a += 2, b += 2)
            *out++ = a[0] + a[1] + b[0] + b[1];
    }
    smooth(c);
}

/* one of the standard windows, horizontally centred */
void ps_extract_cells(const struct ps_geom * g, const void * frame, int win, struct ps_cells * c)
{
    int w = MIN(PS_CELLS_W, (g->x2 - g->x1) / 2 - 8) & ~3;
    int h = window_h(g);
    ps_extract_cells_at(g, frame, (((g->x1 + g->x2) / 2 - w) + 7) & ~7, ps_window_row(g, win) - h, w, h, c);
}

/* 3x3 binomial blur, in place. Detail near the sampling limit makes bilinear
 * interpolation prefer half-cell shifts, which biases the fine alignment. */
static void smooth(struct ps_cells * c)
{
    uint16_t prev[PS_CELLS_W];
    int w = c->w;
    for (int y = 0; y < c->h; y++)
    {
        uint16_t * p = c->px + y * w;
        uint32_t a = p[0], b = p[0];
        for (int x = 0; x < w; x++)
        {
            uint32_t n = p[x < w - 1 ? x + 1 : x];
            p[x] = (a + 2 * b + n + 2) >> 2;
            a = b; b = n;
        }
    }
    for (int x = 0; x < w; x++) prev[x] = c->px[x];
    for (int y = 0; y < c->h - 1; y++)
    {
        uint16_t * p = c->px + y * w;
        for (int x = 0; x < w; x++)
        {
            uint32_t b = p[x];
            p[x] = (prev[x] + 2 * b + p[x + w] + 2) >> 2;
            prev[x] = b;
        }
    }
}

/* derivative of the row/column sums; insensitive to brightness offset */
static void project(const struct ps_cells * c, int32_t * px, int32_t * py)
{
    const uint16_t * p = c->px;
    for (int x = 0; x < c->w; x++) px[x] = 0;
    for (int y = 0; y < c->h; y++)
    {
        int32_t sum = 0;
        for (int x = 0; x < c->w; x++)
        {
            int32_t v = *p++;
            px[x] += v;
            sum += v;
        }
        py[y] = sum;
    }
    for (int x = 0; x < c->w - 1; x++) px[x] = (px[x+1] - px[x]) >> 4;
    for (int y = 0; y < c->h - 1; y++) py[y] = (py[y+1] - py[y]) >> 4;
}

static int match_1d(const int32_t * a, const int32_t * b, int n)
{
    int range = MIN(PS_SEARCH, n / 4);
    uint64_t best = ~0ULL;
    int best_s = 0;
    for (int s = -range; s <= range; s++)
    {
        uint64_t sad = 0;
        for (int i = range; i < n - 1 - range; i++)
        {
            int32_t d = a[i] - b[i + s];
            sad += ABS(d);
        }
        if (sad < best) { best = sad; best_s = s; }
    }
    return best_s;
}

static uint32_t sad_2d(const struct ps_cells * r, const struct ps_cells * c, int sx, int sy, int m, int xstep, int step)
{
    uint32_t sad = 0;
    for (int y = m; y < r->h - m; y += step)
    {
        const uint16_t * a = r->px + y * r->w;
        const uint16_t * b = c->px + (y + sy) * c->w + sx;
        for (int x = m; x < r->w - m; x += xstep)
        {
            int d = a[x] - b[x];
            sad += ABS(d) >> 2;
        }
    }
    return sad;
}

/* projections may be one or two cells off; walk downhill in 2D; m = margin */
static void walk(const struct ps_cells * ref, const struct ps_cells * cur, int * px, int * py, int m, int xstep, int step)
{
    int sx = *px, sy = *py;
    uint32_t best = sad_2d(ref, cur, sx, sy, m, xstep, step);
    for (int iter = 0; iter < 6; iter++)
    {
        int bx0 = sx, by0 = sy;
        for (int j = -1; j <= 1; j++)
            for (int i = -1; i <= 1; i++)
            {
                int tx = bx0 + i, ty = by0 + j;
                if ((!i && !j) || ABS(tx) > PS_SEARCH || ABS(ty) > PS_SEARCH) continue;
                uint32_t s = sad_2d(ref, cur, tx, ty, m, xstep, step);
                if (s < best) { best = s; sx = tx; sy = ty; }
            }
        if (sx == bx0 && sy == by0) break;
    }
    *px = sx;
    *py = sy;
}

/* only uses the int32 -> float helper, which any ML core exports to modules */
static float i64f(int64_t v)
{
    int neg = v < 0;
    uint64_t u = neg ? -v : v;
    float f = (float)(int32_t)(u >> 31) * 2147483648.0f + (float)(int32_t)(u & 0x7FFFFFFF);
    return neg ? -f : f;
}

static int isqrt(uint32_t v)
{
    uint32_t r = 0, b = 1u << 30;
    while (b > v) b >>= 2;
    while (b)
    {
        if (v >= r + b) { v -= r + b; r = (r >> 1) + b; }
        else r >>= 1;
        b >>= 2;
    }
    return r;
}

/* One Gauss-Newton (Lucas-Kanade) step, accumulated over one or more rectangles */
struct lk { int64_t gxx, gxy, gyy, gxe, gye, ee; int e, gx, gy, n; };

/* gradients: x in the low half, y in the high half; then the difference */
static void lk_diff(const uint16_t * a, const uint16_t * b, int w, int dx, int n, uint32_t w00, uint32_t w01, uint32_t w10, uint32_t w11, int kx, int ky, int jx, int jy, int sh, uint32_t * out)
{
    const uint16_t * b1 = b + w;
    const uint16_t * up = a - w, * down = a + w;
    for (; n > 0; n--, a += dx, b += dx, b1 += dx, up += dx, down += dx)
    {
        uint32_t v = b[0] * w00 + b[1] * w01 + b1[0] * w10 + b1[1] * w11;
        int l = a[-1], r = a[1], u = *up, d = *down, m = a[0];
        int gx = (r - l) >> sh, gy = (d - u) >> sh;
        m += ((l + r - 2 * m) * kx + (u + d - 2 * m) * ky + (a[2] - a[-2] - 2 * (r - l)) * jx + (down[w] - up[-w] - 2 * (d - u)) * jy) >> 14;
        *out++ = (gx & 0xFFFF) | (uint32_t) gy << 16;
        *out++ = ((int)(v >> 14) - m) >> sh;
    }
}

static void lk_sum(struct lk * s, const uint32_t * p, int n)
{
    int32_t gx = 0, gy = 0, e = 0;
    while (n > 0)
    {
        int32_t xx = 0, xy = 0, yy = 0, xe = 0, ye = 0, ee = 0;
        const uint32_t * end = p + MIN(n, 8) * 2;
        n -= 8;
        do
        {
            uint32_t g = *p++;
            int16_t X = g, Y = g >> 16, E = *p++;
            xx += X * X; xy += X * Y; yy += Y * Y; xe += X * E; ye += Y * E;
            ee += E * E; gx += X; gy += Y; e += E;
        }
        while (p != end);
        s->gxx += xx; s->gxy += xy; s->gyy += yy; s->gxe += xe; s->gye += ye; s->ee += (uint32_t) ee;
    }
    s->gx += gx; s->gy += gy; s->e += e;
}

/* Rectangle in ref; dx,dy in cells, with a fraction of 8 or 10 bits. Most of the time for
 * alignment is spent here. Not every cell is needed, as they are smooth. Gradients are halved and errors
 * divided by 4 (that is still below the noise; and less if there's not much contrast), so that products of 8 pixels fit in
 * 32 bits, whatever the picture is; lk_solve undoes this. */
static void lk_add(struct lk * s, const struct ps_cells * r, const struct ps_cells * c, int x0, int y0, int x1, int y1, int dx, int dy, int bits, int xstep, int step, int sh)
{
    int one = 1 << bits, down = 2 * bits - 14;
    int ix = dx >> bits, iy = dy >> bits;
    int fx = dx & (one - 1), fy = dy & (one - 1);
    int w = r->w, n = (x1 - x0) / xstep;
    int w00 = (one - fx) * (one - fy) >> down, w01 = fx * (one - fy) >> down;
    int w10 = (one - fx) * fy >> down,         w11 = 16384 - w00 - w01 - w10;

    /* interpolation makes cur softer, depending on the fraction; so do the same to ref */
    int kx = fx * (one - fx) >> (down + 1), ky = fy * (one - fy) >> (down + 1);
    int jx = kx * (one - 2 * fx) / (6 * one), jy = ky * (one - 2 * fy) / (6 * one);

    for (int y = y0; y < y1; y += step)
    {
        uint32_t buf[PS_CELLS_W * 2];
        const uint16_t * a = r->px + y * w + x0;
        const uint16_t * b = c->px + (y + iy) * w + ix + x0;
        lk_diff(a, b, w, xstep, n, w00, w01, w10, w11, kx, ky, jx, jy, sh, buf);
        lk_sum(s, buf, n);
        s->n += n;
    }
}


/* like the mean absolute difference; but a constant one (exposure flicker) doesn't matter */
static int lk_err(float variance) { return isqrt((uint32_t)(int)(MAX(variance, 0.0f) * 0.64f)); }

/* normal equations -> dx,dy */
static int lk_move(float A, float B, float C, float D, float E, float one, int final, int err, int * dx, int * dy)
{
    float det = A * C - B * B;
    float tr = A + C;

    /* flat scene, or detail in one direction only? */
    if (tr < (one > 256.0f ? 0.5f : 50.0f) || det < tr * tr * 0.01f) return 0;

    /* gradients no stronger than the mismatch: just noise, or not the same scene */
    /* (large, very smooth cells: 0.5 is what pure noise gives) */
    if (final && tr < (one > 256.0f ? 1.0f : 2.0f) * (float) err * (float) err) return 0;

    /* content moves by +d => cur(x + d + t) - ref = grad * t */
    float tx = -(C * D - B * E) / det * one;
    float ty = -(A * E - B * D) / det * one;
    if (ABS(tx) > 2.0f * one || ABS(ty) > 2.0f * one) return 0;
    *dx += (int)(tx + (tx < 0 ? -0.5f : 0.5f));
    *dy += (int)(ty + (ty < 0 ? -0.5f : 0.5f));
    return 1;
}

static int lk_solve(const struct lk * s, int * dx, int * dy, float one, int sh, int final, int * err)
{
    if (!s->n) return 0;
    float in = 1.0f / (float) s->n;
    float one_e = (float)(1 << sh), one_g = one_e * 0.5f;         /* see lk_add */
    float in2 = in * one_g, in4 = in * one_g * one_g, in8 = in * one_g * one_e;
    float A = i64f(s->gxx) * in4, B = i64f(s->gxy) * in4, C = i64f(s->gyy) * in4;
    float mean_e = (float) s->e * in * one_e;       /* exposure flicker */
    float D = i64f(s->gxe) * in8 - mean_e * (float) s->gx * in2;
    float E = i64f(s->gye) * in8 - mean_e * (float) s->gy * in2;
    *err = lk_err(i64f(s->ee) * in * one_e * one_e - mean_e * mean_e);
    return lk_move(A, B, C, D, E, one, final, *err, dx, dy);
}

static int lk_step(const struct ps_cells * r, const struct ps_cells * c, int * dx, int * dy, int bits, int xstep, int step, int sh, int final, int * err)
{
    int m = MAX(ABS(*dx >> bits), ABS(*dy >> bits)) + 3;
    if (m * 2 + 32 > r->w || m * 2 + 32 > r->h) return 0;
    struct lk s = {0};
    lk_add(&s, r, c, m, m, r->w - m, r->h - m, *dx, *dy, bits, xstep, step, sh);
    return lk_solve(&s, dx, dy, (float)(1 << bits), sh, final, err);
}

/* ---- large cells, for photos: 4x4 pixels, so that one of them is PS_ONE * 4 = 10 bits */

/* Sum of 4 pixels, packed */
#define SUM4A(p) ((p[0] >> 2) + (((p[0] << 12) | (p[1] >> 4)) & 0x3FFF) + (((p[1] << 10) | (p[2] >> 6)) & 0x3FFF) + (((p[2] << 8) | (p[3] >> 8)) & 0x3FFF))
#define SUM4B(p) ((((p[3] << 6) | (p[4] >> 10)) & 0x3FFF) + (((p[4] << 4) | (p[5] >> 12)) & 0x3FFF) + (((p[5] << 2) | (p[6] >> 14)) & 0x3FFF) + (p[6] & 0x3FFF))

/* x0: multiple of 8, w: even */
void ps_extract_cells4(const struct ps_geom * g, const void * frame, int x0, int y0, int w, int h, struct ps_cells * c)
{
    const uint8_t * line = (const uint8_t *) frame + y0 * g->pitch + x0 / 8 * 14;
    uint16_t * out = c->px;
    uint32_t sum[PS_CELLS_W];
    c->w = w;
    c->h = h;
    for (int y = 0; y < h; y++, out += w)
    {
        for (int i = 0; i < 4; i++, line += g->pitch)
        {
            const uint16_t * p = (const uint16_t *) line;
            uint32_t * s = sum, * end = sum + w;
            if (!i) for (; s != end; s += 2, p += 7) { s[0]  = SUM4A(p); s[1]  = SUM4B(p); }
            else    for (; s != end; s += 2, p += 7) { s[0] += SUM4A(p); s[1] += SUM4B(p); }
        }
        for (int x = 0; x < w; x++) out[x] = sum[x] >> 2;
    }
    smooth(c);
    smooth(c);                          /* once would be better with much noise, more often without */
}

/* how much the numbers have to be scaled down (bits) for the sums in lk_sum */
static int range_shift(const struct ps_cells * a, const struct ps_cells * b)
{
    int lo = 65535, hi = 0;
    for (int i = 0; i < 2; i++, a = b)
        for (const uint16_t * p = a->px, * end = p + a->w * a->h; p < end; p += 3)
        {
            int v = *p;
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
    return hi - lo < 12000 ? 0 : hi - lo < 24000 ? 1 : 2;
}

/* cells of 4x4 pixels, and not so many */
int ps_register4(const struct ps_cells * ref, const struct ps_cells * cur, struct ps_shift * out)
{
    int32_t ax[PS_CELLS_W], ay[PS_CELLS_H], bx[PS_CELLS_W], by[PS_CELLS_H];
    project(ref, ax, ay);
    project(cur, bx, by);
    int sx = match_1d(ax, bx, ref->w);
    int sy = match_1d(ay, by, ref->h);
    walk(ref, cur, &sx, &sy, MAX(ABS(sx), ABS(sy)) + 7, 1, 2);

    int dx = sx * 1024, dy = sy * 1024, err = 0, sh = range_shift(ref, cur);
    for (int i = 0; i < 2; i++)
        if (!lk_step(ref, cur, &dx, &dy, 10, 1, 2, sh, i == 1, &err)) return 0;
    if (ABS(dx - sx * 1024) > 1536 || ABS(dy - sy * 1024) > 1536) return 0;
    out->dx = dx;
    out->dy = dy;
    out->err = err;
    return 1;
}

int ps_refine(const struct ps_cells * ref, const struct ps_cells * cur, const int grad[2][2], struct ps_shift * out)
{
    enum { B = 8, STEP = 2 };
    int dx = out->dx, dy = out->dy, err = 0;
    int sh = range_shift(ref, cur);
    float noise = 16.0f * 16.0f / (float)(1 << sh) / (float)(1 << sh);
    /* one step is enough, as this is done twice */
    {
        /* Detail finer than the pixels looks different in each frame, and seems to move in
         * other directions. Strong as it often is, it must not decide. So, each block counts
         * according to how well it matches; brightness may be a little different in each. */
        float A = 0, G = 0, C = 0, D = 0, E = 0, sum = 0, sum_e = 0;
        int n = 0;
        for (int y = 0; y < ref->h; y += B)
            for (int x = 0; x < ref->w; x += B)
            {
                int u = x + B / 2 - ref->w / 2, v = y + B / 2 - ref->h / 2;
                int bx = dx + ((grad[0][0] * u + grad[0][1] * v) >> 6);
                int by = dy + ((grad[1][0] * u + grad[1][1] * v) >> 6);
                int x0 = MAX(x, 2), y0 = MAX(y, 2), x1 = MIN(x + B, ref->w - 2), y1 = MIN(y + B, ref->h - 2);
                if (x0 + (bx >> 10) < 0 || y0 + (by >> 10) < 0 || x1 + (bx >> 10) > ref->w - 2 || y1 + (by >> 10) > ref->h - 2) continue;
                struct lk s = {0};
                lk_add(&s, ref, cur, x0, y0, x1, y1, bx, by, 10, 1, STEP, sh);
                float in = 1.0f / (float) s.n, gx = (float) s.gx * in, gy = (float) s.gy * in, e = (float) s.e * in;
                float var = MAX(i64f(s.ee) * in - e * e, 0.0f), w = 1.0f / (var + noise);
                A += w * (i64f(s.gxx) * in - gx * gx);
                G += w * (i64f(s.gxy) * in - gx * gy);
                C += w * (i64f(s.gyy) * in - gy * gy);
                D += w * (i64f(s.gxe) * in - gx * e);
                E += w * (i64f(s.gye) * in - gy * e);
                sum += w; sum_e += w * var; n += s.n;
            }
        if (n < ref->w * ref->h / STEP / 3) return 0;
        /* units: see lk_add */
        float norm = 1.0f / sum, one_e = (float)(1 << sh), one_g = one_e * 0.5f;
        A *= norm * one_g * one_g; G *= norm * one_g * one_g; C *= norm * one_g * one_g; D *= norm * one_g * one_e; E *= norm * one_g * one_e;
        err = lk_err(sum_e * norm * one_e * one_e);
        if (!lk_move(A, G, C, D, E, 1024.0f, 1, err, &dx, &dy)) return 0;
    }
    out->dx = dx;
    out->dy = dy;
    out->err = err;
    return 1;
}

int ps_register(const struct ps_cells * ref, const struct ps_cells * cur, int fine, struct ps_shift * out)
{
    if (ref->w < 160 || ref->h < 160) return 0;

    /* coarse: independent x/y search on projections (additions only) */
    int32_t ax[PS_CELLS_W], ay[PS_CELLS_H], bx[PS_CELLS_W], by[PS_CELLS_H];
    project(ref, ax, ay);
    project(cur, bx, by);
    int sx = match_1d(ax, bx, ref->w);
    int sy = match_1d(ay, by, ref->h);

    walk(ref, cur, &sx, &sy, PS_SEARCH + 4, 2, 4);

    /* fine: sub-pixel */
    int dx = sx * 256, dy = sy * 256;
    int err = 0;
    for (int i = 0; i < 3; i++)
        if (!lk_step(ref, cur, &dx, &dy, 8, i == 2 && fine ? 1 : 2, i == 2 && fine ? 1 : 4, 2, i == 2, &err)) return 0;

    if (ABS(dx - sx * 256) > 384 || ABS(dy - sy * 256) > 384) return 0;

    out->dx = dx * 2;       /* cells -> pixels */
    out->dy = dy * 2;
    out->err = err;
    return 1;
}

/* ----------------------------------------------- motion within one frame */

int ps_motion_ok(const struct ps_motion * m)
{
    const struct ps_shift * s = m->s;
    int dx = s[2].dx - s[0].dx, dy = s[2].dy - s[0].dy;
    int cx = s[1].dx - (s[0].dx + s[2].dx) / 2, cy = s[1].dy - (s[0].dy + s[2].dy) / 2;
    /* at most 4 px from top to bottom, and within 0.4 px of a straight line */
    return ABS(dx) < 4 * PS_ONE && ABS(dy) < 4 * PS_ONE && ABS(cx) < 100 && ABS(cy) < 100;
}

void ps_shift_at(const struct ps_geom * g, const struct ps_motion * m, int row, struct ps_shift * out)
{
    int r1 = ps_window_row(g, 1);
    const struct ps_shift * a = row < r1 ? &m->s[0] : &m->s[1];
    int ra = ps_window_row(g, row < r1 ? 0 : 1);
    int rb = ps_window_row(g, row < r1 ? 1 : 2);
    int t = rb > ra ? (row - ra) * 1024 / (rb - ra) : 0;    /* also extrapolates */
    out->dx = a[0].dx + (((a[1].dx - a[0].dx) * t) >> 10);
    out->dy = a[0].dy + (((a[1].dy - a[0].dy) * t) >> 10);
    out->err = m->s[1].err;
}

void ps_channel_means(const struct ps_geom * g, const void * frame, int black, int white, int16_t * buf, int mean[3])
{
    uint32_t sum[3] = {0, 0, 0}, n = 0;
    for (int y = g->y1 & ~1; y + 1 < g->y2; y += 32)
    {
        ps_unpack_line((const uint8_t *) frame + y * g->pitch, g->width, buf);
        ps_unpack_line((const uint8_t *) frame + (y + 1) * g->pitch, g->width, buf + g->width);
        for (int x = (g->x1 + 1) & ~1; x + 1 < g->x2; x += 16)
        {
            int v[4] = {buf[x], buf[x+1], buf[x + g->width], buf[x + g->width + 1]};
            if (MAX(MAX(v[0], v[1]), MAX(v[2], v[3])) > white - (white - black) / 16) continue;
            for (int i = 0; i < 4; i++)
                sum[(g->cfa >> (i * 8)) & 0xFF] += MAX(v[i] - black, 0) >> 2;
            n++;
        }
    }
    n = MAX(n, 1);
    mean[0] = sum[0] * 4 / n;
    mean[1] = sum[1] * 2 / n;
    mean[2] = sum[2] * 4 / n;
}

/* --------------------------------------------------------------- planning */

/* wrap into -half..half of the Bayer period */
static int wrap(int d) { return ((d + PS_ONE) & (2 * PS_ONE - 1)) - PS_ONE; }

int ps_novelty(const struct ps_shift * list, int n, const struct ps_shift * s)
{
    uint32_t best = 0x7FFFFFFF;
    for (int i = 0; i < n; i++)
    {
        int x = wrap(s->dx - list[i].dx), y = wrap(s->dy - list[i].dy);
        uint32_t d = x * x + y * y;
        if (d < best) best = d;
    }
    return isqrt(best);
}

int ps_wanted(const struct ps_shift * list, int n, const struct ps_shift * s, int target, int rejected)
{
    /* n evenly spread points are about period/sqrt(n) apart; start near that,
     * and get less picky as long as nothing suitable shows up */
    int thr = 2 * PS_ONE * 205 / isqrt(target << 16);   /* 0.8 * period / sqrt */
    for (int i = 0; i < rejected && thr > 8; i++)
        thr = thr * 15 / 16;
    return ps_novelty(list, n, s) >= thr;
}

/* Gaussian elimination with partial pivoting; solution replaces last column */
#define SYS (PS_MAX_TAPS + 1)
static int solve(float m[SYS][SYS + 1], int n)
{
    for (int c = 0; c < n; c++)
    {
        int p = c;
        for (int r = c + 1; r < n; r++)
            if (ABS(m[r][c]) > ABS(m[p][c])) p = r;
        if (ABS(m[p][c]) < 1e-6f) return 0;
        for (int k = 0; k <= n; k++)
        {
            float t = m[c][k]; m[c][k] = m[p][k]; m[p][k] = t;
        }
        for (int r = 0; r < n; r++)
        {
            if (r == c) continue;
            float f = m[r][c] / m[c][c];
            for (int k = c; k <= n; k++) m[r][k] -= f * m[c][k];
        }
    }
    for (int r = 0; r < n; r++) m[r][n] /= m[r][r];
    return 1;
}

/* rational quadratic covariance: positive definite, no libm needed */
static float cov(int dx, int dy)
{
    float r2 = (float)(dx * dx + dy * dy) * (1.0f / (PS_ONE * PS_ONE));
    return 1.0f / (1.0f + r2 * 0.7f);
}
#define NOISE_VAR 0.03f

struct cand { int frame, di, dj, dx, dy; uint32_t d2; };

/* Best filter for estimating colour c at (u,v), in 1/256 px relative to the
 * even-numbered sensor pixel at the origin. e: distance between
 * output pixels, for sharpening. Returns distance to nearest sample. */
static int plan_pixel(int cfa, const struct ps_shift * s, int n, int c, int u, int v,
                      int e, int sharpen, struct ps_tap * t, float * noise)
{
    /* the closest samples of the same colour, sorted by distance */
    struct cand best[PS_MAX_TAPS];
    int nb = 0;
    for (int k = 0; k < n; k++)
    for (int p = 0; p < 4; p++)
    {
        if (((cfa >> (p * 8)) & 0xFF) != c) continue;
        int px = p & 1, py = p >> 1;
        int pu = u + s[k].dx - px * PS_ONE;
        int pv = v + s[k].dy - py * PS_ONE;
        struct cand q;
        q.frame = k;
        q.di = ((pu + PS_ONE) >> 9) * 2 + px;
        q.dj = ((pv + PS_ONE) >> 9) * 2 + py;
        q.dx = q.di * PS_ONE - s[k].dx - u;
        q.dy = q.dj * PS_ONE - s[k].dy - v;
        q.d2 = q.dx * q.dx + q.dy * q.dy;

        int i = nb < PS_MAX_TAPS ? nb++ : PS_MAX_TAPS;
        while (i > 0 && best[i-1].d2 > q.d2)
        {
            if (i < PS_MAX_TAPS) best[i] = best[i-1];
            i--;
        }
        if (i < PS_MAX_TAPS) best[i] = q;
    }

    /* Ordinary kriging: best unbiased linear estimate from these samples.
     * Sharpening only changes what is being estimated (the pixel minus some of
     * its surroundings), so it is free at rendering time. */
    float m[SYS][SYS + 1];
    float a = (float) sharpen * 0.01f;
    for (int i = 0; i < nb; i++)
    {
        int x = best[i].dx, y = best[i].dy;
        for (int j = 0; j < nb; j++)
            m[i][j] = cov(x - best[j].dx, y - best[j].dy) + (i == j ? NOISE_VAR : 0);
        m[i][nb] = m[nb][i] = 1.0f;
        m[i][nb+1] = cov(x, y);
        if (sharpen)
            m[i][nb+1] += a * (cov(x, y) - 0.25f * (cov(x - e, y) + cov(x + e, y) + cov(x, y - e) + cov(x, y + e)));
    }
    m[nb][nb] = 0;
    m[nb][nb+1] = 1.0f;
    if (!solve(m, nb + 1)) return -1;

    /* quantize; the sum must be exact so that black level is preserved */
    int sum = 0;
    for (int i = 0; i < PS_MAX_TAPS; i++)
    {
        int k = i < nb ? i : 0;
        float w = i < nb ? m[i][nb+1] : 0;
        t[i].frame = best[k].frame;
        t[i].di = best[k].di;
        t[i].dj = best[k].dj;
        t[i].w = (int)(w * 8192.0f + (w < 0 ? -0.5f : 0.5f));
        sum += t[i].w;
        *noise += w * w;
    }
    t[0].w += 8192 - sum;
    return isqrt(best[0].d2);
}

/* centre of output pixel X, in 1/256 sensor pixels; X may be a half (X2 = 2X) */
static int out_pos(int X2) { return (X2 + 1) * PS_ONE / PS_PHASES - PS_ONE / 2; }

int ps_make_plan(int cfa, const struct ps_shift * s, int n, int sharpen, struct ps_plan * plan)
{
    float noise = 0;
    plan->worst = 0;
    for (int Y = 0; Y < PS_PHASES; Y++)
    for (int X = 0; X < PS_PHASES; X++)
    {
        int c = (cfa >> (((Y & 1) * 2 + (X & 1)) * 8)) & 0xFF;
        int d = plan_pixel(cfa, s, n, c, out_pos(2*X), out_pos(2*Y),
                           PS_ONE / PS_SCALE, sharpen, plan->tap[Y][X], &noise);
        if (d < 0) return 0;
        plan->worst = MAX(plan->worst, d);
    }
    plan->noise_pct = isqrt((int32_t)(noise * 10000.0f / (float)(PS_PHASES * PS_PHASES)));
    return 1;
}

int ps_make_jplan(int cfa, const struct ps_shift * s, int n, int sharpen, struct ps_jplan * plan)
{
    float noise = 0;
    for (int Y = 0; Y < PS_PHASES; Y++)
    for (int X = 0; X < PS_PHASES; X++)
        if (plan_pixel(cfa, s, n, 1, out_pos(2*X), out_pos(2*Y),
                       PS_ONE / PS_SCALE, sharpen, plan->g[Y][X], &noise) < 0) return 0;
    /* chroma samples are in the centre of each 2x2 output block */
    for (int c = 0; c < 2; c++)
    for (int y = 0; y < PS_SCALE; y++)
    for (int x = 0; x < PS_SCALE; x++)
        if (plan_pixel(cfa, s, n, c * 2, out_pos(4*x + 1), out_pos(4*y + 1),
                       0, 0, plan->rb[c][y][x], &noise) < 0) return 0;
    return 1;
}

int ps_find_area(const struct ps_geom * g, const struct ps_motion * m, int n, struct ps_area * a)
{
    int d = 0;
    for (int k = 0; k < n; k++)
        for (int e = 0; e < 2; e++)     /* motion is extreme at an end or at the centre */
        {
            struct ps_shift s;
            ps_shift_at(g, &m[k], e ? g->y2 : g->y1, &s);
            d = MAX(d, MAX(ABS(s.dx), ABS(s.dy)));
            d = MAX(d, MAX(ABS(m[k].s[1].dx), ABS(m[k].s[1].dy)));
        }
    d = (d >> 8) + 4;
    a->x0 = (g->x1 + d + 7) & ~7;
    a->y0 = (g->y1 + d + 1) & ~1;
    a->w = (g->x2 - d - a->x0) & ~15;
    a->h = (g->y2 - d - a->y0) & ~15;
    return a->w > 0 && a->h > 0;
}

/* -------------------------------------------------------------- rendering */

int ps_render_mem(const struct ps_geom * g, int nframes)
{
    int len = (g->width + 7) & ~7;
    return nframes * 4 * len * 2 + (len + 8) * 4 + (len * PS_SCALE + 16) * 2 * 4 + 64;
}

void ps_render_init(struct ps_render * r, const struct ps_geom * g, const struct ps_area * a, int nframes, void * mem)
{
    r->g = g;
    r->area = *a;
    r->nframes = nframes;
    r->line_len = (g->width + 7) & ~7;
    r->acc = mem;
    r->lines = (int16_t *)(r->acc + r->line_len + 8);
    r->out = (uint16_t *)(r->lines + nframes * 4 * r->line_len);
    for (int k = 0; k < PS_MAX_FRAMES; k++)
        for (int i = 0; i < 4; i++)
            r->tag[k][i] = -1;
}

/* Rows used by one output row span at most 3 lines per frame, and move
 * monotonically, so with 4 cached lines, each one is normally unpacked once. */
static const int16_t * get_line(struct ps_render * r, int k, int row)
{
    int slot = row & 3;
    int16_t * line = r->lines + (k * 4 + slot) * r->line_len;
    if (r->tag[k][slot] != row)
    {
        ps_unpack_line((const uint8_t *) r->data[k] + (row - r->first[k]) * r->g->pitch, r->g->width, line);
        r->tag[k][slot] = row;
    }
    return line;
}

static void fir_first(int32_t * acc, const int16_t * a, int wa, const int16_t * b, int wb, int n)
{
    do
    {
        *acc++ = 4096 + *a * wa + *b * wb;      /* rounding included */
        a += 2; b += 2;
    }
    while (--n);
}

static void fir_next(int32_t * acc, const int16_t * a, int wa, const int16_t * b, int wb, int n)
{
    do
    {
        *acc++ += *a * wa + *b * wb;
        a += 2; b += 2;
    }
    while (--n);
}

/* apply one filter to every other sensor column; results go "stride" apart */
static void filter(struct ps_render * r, const struct ps_tap * t, int row0, uint16_t * out, int stride)
{
    int x0 = r->area.x0, n = r->area.w / 2;
    for (int i = 0; i < PS_MAX_TAPS; i += 2)
    {
        const struct ps_tap * a = t + i, * b = a + 1;
        const int16_t * la = get_line(r, a->frame, row0 + a->dj) + x0 + a->di;
        const int16_t * lb = get_line(r, b->frame, row0 + b->dj) + x0 + b->di;
        if (i == 0) fir_first(r->acc, la, a->w, lb, b->w, n);
        else        fir_next (r->acc, la, a->w, lb, b->w, n);
    }

    const int32_t * acc = r->acc;
    for (; n > 0; n--)
    {
        int32_t v = *acc++ >> 13;
        if ((uint32_t) v > 16383) v = v < 0 ? 0 : 16383;
        *out = v;
        out += stride;
    }
}

#define OUT_LINE(r, i) ((r)->out + (i) * ((r)->line_len * PS_SCALE + 16))

const uint16_t * ps_render_row(struct ps_render * r, const struct ps_plan * p, int Y)
{
    for (int X = 0; X < PS_PHASES; X++)
        filter(r, p->tap[Y % PS_PHASES][X], r->area.y0 + Y / PS_PHASES * 2, r->out + X, PS_PHASES);
    return r->out;
}

const uint16_t * ps_render_green(struct ps_render * r, const struct ps_jplan * p, int Y, int buf)
{
    uint16_t * out = OUT_LINE(r, buf + 1);
    for (int X = 0; X < PS_PHASES; X++)
        filter(r, p->g[Y % PS_PHASES][X], r->area.y0 + Y / PS_PHASES * 2, out + X, PS_PHASES);
    return out;
}

const uint16_t * ps_render_rb(struct ps_render * r, const struct ps_jplan * p, int c, int y)
{
    uint16_t * out = OUT_LINE(r, 3) + (c ? r->area.w * PS_SCALE / 2 : 0);
    for (int x = 0; x < PS_SCALE; x++)
        filter(r, p->rb[c][y % PS_SCALE][x], r->area.y0 + y / PS_SCALE * 2, out + x, PS_SCALE);
    return out;
}

/* -------------------------------------------------------------------- DNG */

struct dng_writer { uint8_t * buf; int ifd, ext, count_pos, count; };

static void put16(uint8_t * p, uint32_t v) { p[0] = v; p[1] = v >> 8; }
static void put32(uint8_t * p, uint32_t v) { put16(p, v); put16(p + 2, v >> 16); }

static uint8_t * dng_entry(struct dng_writer * d, int tag, int type, int count, int bytes)
{
    uint8_t * e = d->buf + d->ifd;
    put16(e, tag); put16(e + 2, type); put32(e + 4, count);
    d->ifd += 12;
    put16(d->buf + d->count_pos, ++d->count);
    if (bytes <= 4) return e + 8;
    put32(e + 8, d->ext);
    uint8_t * p = d->buf + d->ext;
    d->ext += (bytes + 1) & ~1;
    return p;
}

enum { BYTE = 1, ASCII = 2, SHORT = 3, LONG = 4, RATIONAL = 5, SRATIONAL = 10 };

static void dng_num(struct dng_writer * d, int tag, int type, uint32_t v)
{
    put32(dng_entry(d, tag, type, 1, 4), v);
}

static void dng_str(struct dng_writer * d, int tag, const char * s)
{
    int n = 0;
    while (s[n]) n++;
    uint8_t * p = dng_entry(d, tag, ASCII, n + 1, n + 1);
    for (int i = 0; i < n; i++) p[i] = s[i];
}

static void dng_rat(struct dng_writer * d, int tag, int type, const int32_t * v, int n)
{
    uint8_t * p = dng_entry(d, tag, type, n, n * 8);
    for (int i = 0; i < n * 2; i++) put32(p + i * 4, v[i]);
}

void ps_dng_header(const struct ps_dng_info * i, uint8_t * buf)
{
    const int32_t neutral[] = {4096, i->gain_r, 1, 1, 4096, i->gain_b};
    struct dng_writer d = { .buf = buf, .ifd = 10, .ext = 512, .count_pos = 8 };

    for (int k = 0; k < PS_DNG_HEADER_SIZE; k++) buf[k] = 0;
    put32(buf, 0x002A4949);
    put32(buf + 4, 8);

    dng_num(&d, 0xFE,   LONG, 0);
    dng_num(&d, 0x100,  LONG, i->width);
    dng_num(&d, 0x101,  LONG, i->height);
    dng_num(&d, 0x102,  SHORT, 14);
    dng_num(&d, 0x103,  SHORT, 1);
    dng_num(&d, 0x106,  SHORT, 0x8023);
    dng_str(&d, 0x10F,  "Canon");
    dng_str(&d, 0x110,  i->model);
    dng_num(&d, 0x111,  LONG, PS_DNG_HEADER_SIZE);
    dng_num(&d, 0x112,  SHORT, MAX(i->orientation, 1));
    dng_num(&d, 0x115,  SHORT, 1);
    dng_num(&d, 0x116,  LONG, i->height);
    dng_num(&d, 0x117,  LONG, i->width / 8 * 14 * i->height);
    dng_num(&d, 0x11C,  SHORT, 1);
    dng_str(&d, 0x131,  "Magic Lantern pixshift");
    put32(dng_entry(&d, 0x828D, SHORT, 2, 4), 0x00020002);
    put32(dng_entry(&d, 0x828E, BYTE, 4, 4), i->cfa);
    if (i->shutter_us > 0)
        dng_rat(&d, 0x829A, RATIONAL, (const int32_t[]) {i->shutter_us, 1000000}, 1);
    if (i->aperture_x10 > 0)
        dng_rat(&d, 0x829D, RATIONAL, (const int32_t[]) {i->aperture_x10, 10}, 1);
    if (i->iso > 0)
        dng_num(&d, 0x8827, SHORT, i->iso);
    if (i->focal_mm > 0)
        dng_rat(&d, 0x920A, RATIONAL, (const int32_t[]) {i->focal_mm, 1}, 1);
    put32(dng_entry(&d, 0xC612, BYTE, 4, 4), 0x00000301);
    put32(dng_entry(&d, 0xC613, BYTE, 4, 4), 0x00000101);
    dng_str(&d, 0xC614, i->model);
    dng_num(&d, 0xC61A, LONG, i->black);
    dng_num(&d, 0xC61D, LONG, i->white);
    dng_rat(&d, 0xC621, SRATIONAL, i->color_matrix, 9);
    dng_rat(&d, 0xC628, RATIONAL, neutral, 3);
    dng_num(&d, 0xC65A, SHORT, 21);
}
