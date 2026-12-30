/* pixshift: alignment and fusion of handheld photos (portable). GPL v2 or later.
 *
 * Same idea as ps_core.c: where all frames differ by a plain shift, filters
 * repeat with the Bayer pattern. Handheld, that is only true for small tiles, so
 * filters are solved for each tile, and that has to be quick: integers only,
 * covariance from a table, and no divisions except for the pivots. */

#include "ps_tiles.h"

#pragma GCC optimize ("O2")

#define ABS(a)    ((a) < 0 ? -(a) : (a))
#define MIN(a,b)  ((a) < (b) ? (a) : (b))
#define MAX(a,b)  ((a) > (b) ? (a) : (b))
#define COERCE(x,lo,hi) MAX(MIN((x),(hi)),(lo))

/* --------------------------------------------------------------- overview */

static void map_dims(const struct ps_geom * g, int * w, int * h)
{
    *w = (g->x2 - g->x1) / PT_BLOCK;
    *h = (g->y2 - g->y1) / PT_BLOCK;
}

int pt_map_size(const struct ps_geom * g)
{
    int w, h;
    map_dims(g, &w, &h);
    return w * h * 2;
}

void pt_make_map(const struct ps_geom * g, const void * frame, int black, struct pt_map * m, int16_t * buf)
{
    map_dims(g, &m->w, &m->h);
    int16_t * l0 = buf, * l1 = buf + g->width;
    uint16_t * out = m->px;
    int y0 = g->y1 & ~1, x0 = g->x1 & ~1;
    for (int y = 0; y < m->h; y++, out += m->w)
    {
        for (int x = 0; x < m->w; x++) out[x] = 0;
        for (int i = 0; i < PT_BLOCK; i += 4)       /* every other pair of lines */
        {
            const uint8_t * p = (const uint8_t *) frame + (y0 + y * PT_BLOCK + i) * g->pitch;
            ps_unpack_line(p, g->width, l0);
            ps_unpack_line(p + g->pitch, g->width, l1);
            const int16_t * a = l0 + x0, * b = l1 + x0;
            for (int x = 0; x < m->w; x++, a += PT_BLOCK, b += PT_BLOCK)
            {
                int s = 0;
                for (int j = 0; j < PT_BLOCK; j += 4) s += a[j] + a[j+1] + b[j] + b[j+1];
                out[x] += MAX((s >> 4) - black, 0);
            }
        }
    }
}   /* values: 4 * average level */

/* -------------------------------------------------------------- alignment */

static uint32_t map_sad(const struct pt_map * a, const struct pt_map * b, int sx, int sy, int m, int step, uint32_t limit)
{
    uint32_t sad = 0;
    for (int y = m; y < a->h - m && sad < limit; y += step)
    {
        const uint16_t * p = a->px + y * a->w, * q = b->px + (y + sy) * b->w + sx;
        for (int x = m; x < a->w - m; x += step)
        {
            int d = p[x] - q[x];
            sad += ABS(d) >> 2;
        }
    }
    return sad;
}

/* whole overview pixels */
static void coarse_align(const struct pt_map * a, const struct pt_map * b, int * sx, int * sy)
{
    int m = MIN(24, MIN(a->w, a->h) / 5);
    uint32_t best = ~0u;
    *sx = *sy = 0;
    for (int j = -m; j <= m; j += 2)
        for (int i = -m; i <= m; i += 2)
        {
            uint32_t s = map_sad(a, b, i, j, m, 3, best);
            if (s < best) { best = s; *sx = i; *sy = j; }
        }
    int cx = *sx, cy = *sy;
    best = ~0u;
    for (int j = MAX(cy - 2, -m); j <= MIN(cy + 2, m); j++)
        for (int i = MAX(cx - 2, -m); i <= MIN(cx + 2, m); i++)
        {
            uint32_t s = map_sad(a, b, i, j, m, 1, best);
            if (s < best) { best = s; *sx = i; *sy = j; }
        }
}

static void basis(const struct ps_geom * g, int x, int y, float * b)
{
    float u = (float)(2 * x - g->x1 - g->x2) / (float)(g->x2 - g->x1);
    float v = (float)(2 * y - g->y1 - g->y2) / (float)(g->y2 - g->y1);
    b[0] = 1.0f; b[1] = u; b[2] = v; b[3] = u * u; b[4] = u * v; b[5] = v * v;
}

static float eval(const float * c, const float * b)
{
    return c[0] + c[1] * b[1] + c[2] * b[2] + c[3] * b[3] + c[4] * b[4] + c[5] * b[5];
}

struct sample { int x, y, d[2], ok; };

/* least squares; terms = 6 (quadratic) or 3 (linear) */
static int fit(const struct ps_geom * g, const struct sample * p, int n, int terms, struct pt_warp * w)
{
    float m[6][8];
    for (int i = 0; i < terms; i++) for (int j = 0; j < terms + 2; j++) m[i][j] = i == j ? 1e-3f : 0;
    for (int k = 0; k < n; k++)
    {
        if (!p[k].ok) continue;
        float b[6];
        basis(g, p[k].x, p[k].y, b);
        for (int i = 0; i < terms; i++)
        {
            for (int j = 0; j < terms; j++) m[i][j] += b[i] * b[j];
            for (int e = 0; e < 2; e++) m[i][terms + e] += b[i] * (float) p[k].d[e];
        }
    }
    for (int c = 0; c < terms; c++)         /* symmetric, positive definite: no pivoting */
    {
        if (m[c][c] < 0.01f) return 0;
        for (int r = 0; r < terms; r++)
        {
            if (r == c) continue;
            float f = m[r][c] / m[c][c];
            for (int k = c; k < terms + 2; k++) m[r][k] -= f * m[c][k];
        }
    }
    for (int e = 0; e < 2; e++)
        for (int i = 0; i < 6; i++) w->c[e][i] = i < terms ? m[i][terms + e] / m[i][i] : 0;
    return 1;
}

static int iroot(uint32_t v)
{
    uint32_t r = 0, b = 1u << 30;
    while (b > v) b >>= 2;
    for (; b; b >>= 2)
    {
        if (v >= r + b) { v -= r + b; r = (r >> 1) + b; }
        else r >>= 1;
    }
    return r;
}

static int fit_robust(const struct ps_geom * g, struct sample * p, int n, struct pt_warp * w, int tolerance)
{
    int left = 0;
    for (int i = 0; i < n; i++) left += p[i].ok;
    int start = left;
    for (;;)
    {
        /* drop the worst window until all of them agree (tolerance in 1/256 px) */
        int terms = left >= 10 ? 6 : 3;
        if (left < 4 || left * 2 < start || !fit(g, p, n, terms, w)) return 0;
        int worst = -1, err = 0;
        for (int i = 0; i < n; i++)
        {
            if (!p[i].ok) continue;
            float b[6];
            basis(g, p[i].x, p[i].y, b);
            int ex = p[i].d[0] - (int) eval(w->c[0], b), ey = p[i].d[1] - (int) eval(w->c[1], b);
            ex = MIN(ABS(ex), 20000); ey = MIN(ABS(ey), 20000);
            int e = iroot(ex * ex + ey * ey);
            if (e >= err) { err = e; worst = i; }
        }
        w->err = err;
        w->windows = left;
        if (err <= tolerance) return 1;
        p[worst].ok = 0;
        left--;
    }
}

int pt_align(struct pt_set * s, int k, const void * frame, uint16_t * mem)
{
    const struct ps_geom * g = &s->g;
    const int size = PT_WIN_W * PT_WIN_H, nw = PT_GRID_X * PT_GRID_Y;
    int ww = PT_WIN_W * 2, wh = PT_WIN_H * 2;
    int aw = g->x2 - g->x1, ah = g->y2 - g->y1;
    s->usable[k] = 0;
    for (int e = 0; e < 2; e++) for (int i = 0; i < 6; i++) s->warp[k].c[e][i] = 0;
    s->warp[k].windows = s->warp[k].err = 0;
    if (aw < ww + 64 || ah < wh + 64) return 0;

    int sx = 0, sy = 0;
    if (k) coarse_align(&s->map[0], &s->map[k], &sx, &sy);
    sx *= PT_BLOCK; sy *= PT_BLOCK;

    struct sample p[PT_GRID_X * PT_GRID_Y];
    struct ps_cells ref, cur;
    uint32_t sharp = 0;
    for (int i = 0; i < nw; i++)
    {
        int x0 = (g->x1 + 16 + (aw - ww - 32) * (i % PT_GRID_X) / (PT_GRID_X - 1)) & ~1;
        int y0 = (g->y1 + 16 + (ah - wh - 32) * (i / PT_GRID_X) / (PT_GRID_Y - 1)) & ~1;
        p[i].ok = 0;
        p[i].x = x0 + ww / 2;
        p[i].y = y0 + wh / 2;

        /* the window moves along with the image, but has to stay inside */
        int cx = COERCE(x0 + sx, (g->x1 + 1) & ~1, (g->x2 - ww) & ~1);
        int cy = COERCE(y0 + sy, (g->y1 + 1) & ~1, (g->y2 - wh) & ~1);

        cur.px = k ? mem + nw * size : mem + i * size;
        ps_extract_cells_at(g, frame, cx, cy, PT_WIN_W, PT_WIN_H, &cur);

        /* strength of fine detail tells which frame has the least motion blur */
        uint32_t row = 0;
        for (int y = 1; y < PT_WIN_H; y += 4)
        {
            const uint16_t * q = cur.px + y * PT_WIN_W;
            for (int x = 2; x < PT_WIN_W; x += 2) { int d = q[x] * 2 - q[x-2] - q[(x+2) % PT_WIN_W]; row += ABS(d) >> 2; }
        }
        sharp += row >> 5;
        if (!k) continue;

        ref.w = PT_WIN_W; ref.h = PT_WIN_H; ref.px = mem + i * size;
        struct ps_shift d;
        if (!ps_register(&ref, &cur, &d)) continue;
        p[i].d[0] = d.dx + (cx - x0) * PS_ONE;
        p[i].d[1] = d.dy + (cy - y0) * PS_ONE;
        p[i].ok = 1;
    }
    s->sharp[k] = sharp;
    s->usable[k] = 1;
    if (!k) return 1;

    /* Rotation makes the shift vary within a window; now that we know by how
     * much, measure again. */
    for (int pass = 0; pass < 2; pass++)
    {
        s->usable[k] = 0;
        if (!fit_robust(g, p, nw, &s->warp[k], pass ? 100 : 400)) return 0;
        for (int i = 0; i < nw; i++)
        {
            float b[6], l[2][6], q[2];
            struct pt_warp * w = &s->warp[k];
            basis(g, p[i].x, p[i].y, b);
            basis(g, p[i].x + 128, p[i].y, l[0]);
            basis(g, p[i].x, p[i].y + 128, l[1]);
            int grad[2][2];
            for (int e = 0; e < 2; e++)
            {
                q[e] = eval(w->c[e], b);
                /* 1/256 px per 128 px = 1/65536 per 1/2 */
                for (int f = 0; f < 2; f++) grad[e][f] = (int)((eval(w->c[e], l[f]) - q[e]) * 2.0f);
            }
            int x0 = p[i].x - ww / 2, y0 = p[i].y - wh / 2;
            int cx = COERCE(x0 + ((int) q[0] >> 9) * 2, (g->x1 + 1) & ~1, (g->x2 - ww) & ~1);
            int cy = COERCE(y0 + ((int) q[1] >> 9) * 2, (g->y1 + 1) & ~1, (g->y2 - wh) & ~1);
            cur.px = mem + nw * size;
            ps_extract_cells_at(g, frame, cx, cy, PT_WIN_W, PT_WIN_H, &cur);
            ref.w = PT_WIN_W; ref.h = PT_WIN_H; ref.px = mem + i * size;
            struct ps_shift d = { .dx = (int) q[0] - (cx - x0) * PS_ONE, .dy = (int) q[1] - (cy - y0) * PS_ONE };
            p[i].ok = ps_refine(&ref, &cur, grad, &d);
            p[i].d[0] = d.dx + (cx - x0) * PS_ONE;
            p[i].d[1] = d.dy + (cy - y0) * PS_ONE;
        }
    }
    s->usable[k] = fit_robust(g, p, nw, &s->warp[k], 80);
    return s->usable[k];
}

void pt_displacement(const struct pt_set * s, int x, int y, int (*d)[2])
{
    /* warps start at frame 0; so, first find where this pixel came from */
    float b[6];
    int rx = 0, ry = 0;
    basis(&s->g, x, y, b);
    if (s->ref)
    {
        for (int i = 0; i < 2; i++)
        {
            rx = (int) eval(s->warp[s->ref].c[0], b);
            ry = (int) eval(s->warp[s->ref].c[1], b);
            basis(&s->g, x - (rx >> 8), y - (ry >> 8), b);
        }
        rx = (int) eval(s->warp[s->ref].c[0], b);
        ry = (int) eval(s->warp[s->ref].c[1], b);
    }
    for (int k = 0; k < s->n; k++)
    {
        d[k][0] = d[k][1] = 0;
        if (k == s->ref || !s->usable[k]) continue;
        d[k][0] = (k ? (int) eval(s->warp[k].c[0], b) : 0) - rx;
        d[k][1] = (k ? (int) eval(s->warp[k].c[1], b) : 0) - ry;
    }
}

void pt_line_range(const struct pt_set * s, int k, int y0, int y1, int * first, int * last)
{
    int lo = 0x7FFFFFFF, hi = -0x7FFFFFFF;
    for (int i = 0; i <= 4; i++)
        for (int j = 0; j <= 1; j++)
        {
            int d[PT_MAX_FRAMES][2];
            int y = j ? y1 : y0;
            pt_displacement(s, s->g.x1 + (s->g.x2 - s->g.x1) * i / 4, y, d);
            lo = MIN(lo, y + (d[k][1] >> 8));
            hi = MAX(hi, y + (d[k][1] >> 8));
        }
    *first = COERCE(lo - 8, 0, s->g.height);
    *last  = COERCE(hi + 8, 0, s->g.height);
}

/* ------------------------------------------------------- brightness, motion */

/* bilinear; position in 1/256 sensor pixels, relative to the image area. Returns -1 if outside */
static int map_at(const struct pt_map * m, int px, int py)
{
    int u = px / PT_BLOCK - 128, v = py / PT_BLOCK - 128;       /* centres of blocks are at .5 */
    int x = u >> 8, y = v >> 8, fx = u & 255, fy = v & 255;
    if (x < 0 || y < 0 || x + 1 >= m->w || y + 1 >= m->h) return -1;
    const uint16_t * p = m->px + y * m->w + x;
    return ((p[0] * (256 - fx) + p[1] * fx) * (256 - fy) / 256 + (p[m->w] * (256 - fx) + p[m->w + 1] * fx) * fy / 256) >> 8;
}

/* brightness, compared to the reference */
static void match_brightness(struct pt_set * s, int k)
{
    const struct pt_map * r = &s->map[s->ref], * c = &s->map[k];
    int limit = (s->white - s->black) * 4 * 15 / 16;
    uint32_t sr = 0, sc = 0;
    for (int y = 1; y < r->h; y += 2)
        for (int x = 1; x < r->w; x += 2)
        {
            int d[PT_MAX_FRAMES][2];
            int px = x * PT_BLOCK + PT_BLOCK / 2, py = y * PT_BLOCK + PT_BLOCK / 2;
            /* smooth function: no need to evaluate it for each block */
            static int dx, dy;
            if (x % 16 == 1) { pt_displacement(s, s->g.x1 + px + 8 * PT_BLOCK, s->g.y1 + py, d); dx = d[k][0]; dy = d[k][1]; }
            int a = r->px[y * r->w + x], b = map_at(c, px * PS_ONE + dx, py * PS_ONE + dy);
            if (b < 0 || a > limit || b > limit) continue;
            sr += a >> 3; sc += b >> 3;
        }
    while ((sr | sc) >> 19) { sr >>= 1; sc >>= 1; }
    s->gain[k] = sc ? sr * 4096 / sc : 0;
}

int pt_prepare(struct pt_set * s)
{
    int best = 0, n = 0;
    for (int k = 1; k < s->n; k++)
        if (s->usable[k] && s->sharp[k] > s->sharp[best]) best = k;
    s->ref = best;
    s->out_white = s->white;
    for (int k = 0; k < s->n; k++)
    {
        s->gain[k] = 4096;
        if (!s->usable[k]) continue;
        /* motion blur, compared to the best one */
        if (s->sharp[k] < s->sharp[best] / 4 * 3) { s->usable[k] = 0; continue; }
        if (k != best)
        {
            match_brightness(s, k);
            /* lights, or different exposure */
            if (s->gain[k] < 3277 || s->gain[k] > 5120) { s->usable[k] = 0; continue; }
        }
        n++;
        /* clipped highlights must also be clipped after matching brightness */
        s->out_white = MIN(s->out_white, s->black + (((s->white - s->black) * s->gain[k]) >> 12));
    }
    return n;
}

/* --------------------------------------------------------------- planning */

#define TAPS      PS_MAX_TAPS
#define COV_SHIFT 8                     /* 1/256 px squared */
#define COV_SIZE  4096
#define Q24       (1 << 24)
#define MARGIN    4

/* memory layout: covariance table, line accumulator, then tiles */
void pt_init_mem(void * mem)
{
    uint16_t * cov = mem;               /* Q16 */
    for (int i = 0; i < COV_SIZE; i++)
    {
        float r2 = ((float) i + 0.5f) * (float)(1 << COV_SHIFT) * (1.0f / 65536.0f);
        cov[i] = (int)(65535.0f / (1.0f + 0.7f * r2));
    }
}

static inline int32_t cov_at(const uint16_t * cov, int dx, int dy)
{
    uint32_t i = (uint32_t)(dx * dx + dy * dy) >> COV_SHIFT;
    return cov[MIN(i, COV_SIZE - 1)] << 8;
}

struct near { int frame, di, dj, dx, dy; uint32_t d2; };
struct tap { const int16_t * p; int w; };
struct filter { struct tap t[TAPS]; int offset; };       /* output = (offset + sum of p * w) / 8192 */

static inline int32_t mul24(int32_t a, int32_t b) { return ((int64_t) a * b) >> 24; }

struct tile
{
    int n;                              /* frames that take part */
    int sx[PT_MAX_FRAMES], sy[PT_MAX_FRAMES];   /* remaining shift, 0 ... 2 px */
    int16_t * px[PT_MAX_FRAMES];        /* -> first pixel of the tile */
    int gain[PT_MAX_FRAMES];            /* Q12 */
    int black, stride;
};

/* like plan_pixel in ps_core.c */
static void plan(const uint16_t * cov, const struct tile * t, int cfa, int c, int u, int v, int e, int sharpen, struct filter * f)
{
    struct near q[TAPS];
    int nb = 0;
    int per_frame = t->n >= 8 ? 0 : 1;  /* a few frames: more than the nearest sample of each */
    for (int k = 0; k < t->n; k++)
        for (int p = 0; p < 4; p++)
        {
            if (((cfa >> (p * 8)) & 0xFF) != c) continue;
            int px = p & 1, py = p >> 1;
            int pu = u + t->sx[k] - px * PS_ONE, pv = v + t->sy[k] - py * PS_ONE;
            int i0 = (pu + PS_ONE) >> 9, j0 = (pv + PS_ONE) >> 9;
            int i1 = i0 * 2 * PS_ONE > pu ? i0 - 1 : i0 + 1;
            int j1 = j0 * 2 * PS_ONE > pv ? j0 - 1 : j0 + 1;
            for (int z = 0; z < (per_frame ? 4 : 1); z++)
            {
                int di = z & 1 ? i1 : i0, dj = z & 2 ? j1 : j0;
                int dx = di * 2 * PS_ONE - pu, dy = dj * 2 * PS_ONE - pv;
                uint32_t d2 = dx * dx + dy * dy;
                int i = nb;
                if (nb == TAPS) { if (d2 >= q[TAPS-1].d2) continue; i = TAPS - 1; }
                else nb++;
                for (; i > 0 && q[i-1].d2 > d2; i--) q[i] = q[i-1];
                q[i] = (struct near) {k, di * 2 + px, dj * 2 + py, dx, dy, d2};
            }
        }

    /* K = L D L', packed; two right hand sides: covariance to the target, and ones */
    int32_t L[TAPS][TAPS], U[TAPS][TAPS], inv[TAPS], a[TAPS], b[TAPS];
    for (int j = 0; j < nb; j++)
    {
        int x = q[j].dx, y = q[j].dy;
        for (int i = 0; i <= j; i++)
        {
            int64_t s = (int64_t)(i == j ? Q24 + Q24 / 100 * 3 : cov_at(cov, x - q[i].dx, y - q[i].dy)) << 24;
            for (int k = 0; k < i; k++) s -= (int64_t) U[j][k] * L[i][k];
            U[j][i] = s >> 24;
            if (i < j) L[j][i] = mul24(U[j][i], inv[i]);
        }
        inv[j] = (int32_t)(281474976710656.0f / (float) U[j][j]);     /* 2^48 */

        int32_t f = cov_at(cov, x, y);
        if (sharpen)
        {
            int32_t m = cov_at(cov, x - e, y) + cov_at(cov, x + e, y) + cov_at(cov, x, y - e) + cov_at(cov, x, y + e);
            f += (f - m / 4) / 100 * sharpen;
        }
        int64_t sa = (int64_t) f << 24, sb = (int64_t) Q24 << 24;
        for (int k = 0; k < j; k++) { sa -= (int64_t) L[j][k] * a[k]; sb -= (int64_t) L[j][k] * b[k]; }
        a[j] = sa >> 24; b[j] = sb >> 24;
    }
    for (int j = nb - 1; j >= 0; j--)
    {
        int64_t sa = (int64_t) a[j] * inv[j], sb = (int64_t) b[j] * inv[j];
        for (int k = j + 1; k < nb; k++) { sa -= (int64_t) L[k][j] * a[k]; sb -= (int64_t) L[k][j] * b[k]; }
        a[j] = sa >> 24; b[j] = sb >> 24;
    }
    int32_t ta = 0, tb = 0;
    for (int i = 0; i < nb; i++) { ta += a[i]; tb += b[i]; }
    int32_t lam = (int32_t)((float)(Q24 - ta) / (float) tb * (float) Q24);

    struct tap * out = f->t;
    int sum = 0;
    for (int i = 0; i < TAPS; i++)
    {
        const struct near * z = &q[i < nb ? i : 0];
        out[i].p = t->px[z->frame] + z->dj * t->stride + z->di;
        out[i].w = i < nb ? (a[i] + mul24(b[i], lam) + (1 << 10)) >> 11 : 0;
        sum += out[i].w;
    }
    out[0].w += 8192 - sum;

    /* brightness of each frame; black level must stay where it is */
    sum = 0;
    for (int i = 0; i < nb; i++)
    {
        out[i].w = (out[i].w * t->gain[q[i].frame] + 2048) >> 12;
        sum += out[i].w;
    }
    f->offset = 4096 + (8192 - sum) * t->black;
}

/* -------------------------------------------------------------- rendering */

static void fir(int32_t * acc, const struct filter * f, int off, int n, uint16_t * out, int stride)
{
    int32_t offset = f->offset;
    for (int i = 0; i < TAPS; i += 4)
    {
        const struct tap * t = f->t + i;
        const int16_t * a = t[0].p + off, * b = t[1].p + off, * c = t[2].p + off, * d = t[3].p + off;
        int wa = t[0].w, wb = t[1].w, wc = t[2].w, wd = t[3].w, x = n;
        if (i == 0)
        {
            int32_t * p = acc;
            do { *p++ = *a * wa + *b * wb + *c * wc + *d * wd; a += 2; b += 2; c += 2; d += 2; } while (--x);
        }
        else
        {
            const int32_t * p = acc;
            do
            {
                int32_t v = (*p++ + offset + *a * wa + *b * wb + *c * wc + *d * wd) >> 13;
                a += 2; b += 2; c += 2; d += 2;
                if ((uint32_t) v > 16383) v = v < 0 ? 0 : 16383;
                *out = v;
                out += stride;
            }
            while (--x);
        }
    }
}

void pt_out_init(const struct pt_set * s, struct pt_out * o, int scale)
{
    o->scale = scale;
    o->total = o->rejected = 0;
    o->x0 = (s->g.x1 + MARGIN + 7) & ~7;
    o->y0 = (s->g.y1 + MARGIN + 1) & ~1;
    o->w = (s->g.x2 - MARGIN - o->x0) & ~15;
    o->h = (s->g.y2 - MARGIN - o->y0) & ~15;

    /* The shift may vary by 0.16 px within a tile, i.e. be wrong by 0.08 px */
    int worst = 0;
    for (int i = 0; i <= 4; i++)
        for (int j = 0; j <= 4; j++)
        {
            int a[PT_MAX_FRAMES][2], b[PT_MAX_FRAMES][2];
            int x = s->g.x1 + (s->g.x2 - s->g.x1 - 256) * i / 4, y = s->g.y1 + (s->g.y2 - s->g.y1) * j / 4;
            pt_displacement(s, x, y, a);
            pt_displacement(s, x + 256, y, b);
            for (int k = 0; k < s->n; k++)
                if (s->usable[k]) worst = MAX(worst, MAX(ABS(a[k][0] - b[k][0]), ABS(a[k][1] - b[k][1])));
        }
    o->tile_w = PT_TILE_MAX;
    while (o->tile_w > 16 && worst * o->tile_w > 41 * 256) o->tile_w >>= 1;
}

/* Sums over blocks of 4x4 Bayer cells, at a shift of 0 ... 1 cells (interpolated).
 * Inner cells count fully, wherever the shift is; this keeps errors from fine detail small. */
#define BLK (PT_TILE_H / 8)
static void block_sums(const int16_t * p, int stride, int w, int sx, int sy, int sum[BLK][PT_TILE_MAX / 8], int * lo, int * hi)
{
    int fx = sx >> 5, fy = sy >> 5;                     /* 1/16 cells */
    for (int j = 0; j < BLK; j++) for (int i = 0; i < w / 8; i++) sum[j][i] = 0;
    for (int y = 0; y <= PT_TILE_H / 2; y++)
    {
        const int16_t * a = p + y * 2 * stride, * b = a + stride;
        int j = y >> 2, pos = y & 3;
        for (int i = 0; i < w / 8; i++, a += 8, b += 8)
        {
            int c0 = a[0] + a[1] + b[0] + b[1], c1 = a[2] + a[3] + b[2] + b[3];
            int c2 = a[4] + a[5] + b[4] + b[5], c3 = a[6] + a[7] + b[6] + b[7];
            int c4 = a[8] + a[9] + b[8] + b[9];
            if (lo)
            {
                *lo = MIN(*lo, MIN(MIN(c0, c1), MIN(c2, c3)));
                *hi = MAX(*hi, MAX(MAX(c0, c1), MAX(c2, c3)));
            }
            int h = (c0 * (16 - fx) + (c1 + c2 + c3) * 16 + c4 * fx) >> 4;
            if (pos == 0)
            {
                if (j) sum[j-1][i] += h * fy;
                if (j < BLK) sum[j][i] += h * (16 - fy);
            }
            else sum[j][i] += h * 16;
        }
    }
}   /* 64 pixels * 16 */

/* did anything in this tile move, or change? */
static int differs(const struct tile * t, int k, int w, int black)
{
    int a[BLK][PT_TILE_MAX / 8], b[BLK][PT_TILE_MAX / 8], lo = 1 << 20, hi = 0;
    block_sums(t->px[0], t->stride, w, 0, 0, a, &lo, &hi);
    block_sums(t->px[k], t->stride, w, t->sx[k], t->sy[k], b, 0, 0);
    int contrast = (hi - lo) / 4;                       /* per pixel */
    for (int j = 0; j < BLK; j++)
        for (int i = 0; i < w / 8; i++)
        {
            int d = 0, level = (a[j][i] >> 10) - black;
            d = level - ((((b[j][i] >> 10) - black) * t->gain[k]) >> 12);
            /* noise; and at edges, alignment is not perfect */
            if (ABS(d) > 16 + MAX(level, 0) / 16 + contrast / 12) return 1;
        }
    return 0;
}

static void load(const struct pt_set * s, int k, int x, int y, int w, int16_t * dst, int stride)
{
    /* x is even, but unpacking starts at multiples of 8: keep the remainder at the start */
    const uint8_t * p = (const uint8_t *) s->data[k] + (y - s->first[k]) * s->g.pitch + x / 8 * 14;
    int len = ((x & 7) + w + 7) & ~7;
    for (int i = 0; i < PT_TILE_H + 2 * MARGIN; i++, p += s->g.pitch, dst += stride)
        ps_unpack_line(p, len, dst);
}

/* centre of output pixel, see out_pos in ps_core.c */
static int out_pos(int X2, int scale) { return (X2 + 1) * PS_ONE / (2 * scale) - PS_ONE / 2; }

void pt_render_band(const struct pt_set * s, struct pt_out * o, int y, void * mem)
{
    const uint16_t * cov = mem;
    int32_t * acc = (int32_t *)((uint16_t *) mem + COV_SIZE);
    int16_t * buf = (int16_t *)(acc + PT_TILE_MAX);
    const int S = o->scale, P = 2 * S, stride = PT_TILE_MAX + 24;
    const int cfa = s->g.cfa, W = o->w * S;
    y += o->y0;

    for (int tx = 0; tx < o->w; tx += o->tile_w)
    {
        int x = o->x0 + tx, w = MIN(o->tile_w, o->w - tx), n = w / 2;
        int d[PT_MAX_FRAMES][2];
        struct tile t = { .n = 0, .stride = stride, .black = s->black };
        pt_displacement(s, x + w / 2, y + PT_TILE_H / 2, d);

        for (int i = 0; i < s->n; i++)
        {
            int k = i == 0 ? s->ref : i <= s->ref ? i - 1 : i;      /* reference first */
            if (!s->usable[k]) continue;
            int ix = (d[k][0] >> 9) * 2, iy = (d[k][1] >> 9) * 2;   /* whole Bayer cells */
            int left = x + ix - MARGIN, top = y + iy - MARGIN;
            if (k != s->ref)
            {
                if (left < s->g.x1 || left + w + 2 * MARGIN > s->g.x2 || top < s->g.y1 || top + PT_TILE_H + 2 * MARGIN > s->g.y2) continue;
                if (top < s->first[k] || top + PT_TILE_H + 2 * MARGIN > s->first[k] + s->lines[k]) continue;
            }
            o->total += k != s->ref;
            int16_t * dst = buf + t.n * stride * (PT_TILE_H + 2 * MARGIN);
            load(s, k, left, top, w + 2 * MARGIN, dst, stride);
            t.px[t.n] = dst + (left & 7) + MARGIN + MARGIN * stride;
            t.sx[t.n] = d[k][0] - ix * PS_ONE;
            t.sy[t.n] = d[k][1] - iy * PS_ONE;
            t.gain[t.n] = s->gain[k];
            t.n++;
            if (t.n > 1 && differs(&t, t.n - 1, w, s->black)) { t.n--; o->rejected++; }
        }

        struct filter tap;
        for (int Y = 0; Y < P; Y++)
            for (int X = 0; X < P; X++)
            {
                int u = out_pos(2 * X, S), v = out_pos(2 * Y, S);
                if (o->raw)
                {
                    plan(cov, &t, cfa, (cfa >> (((Y & 1) * 2 + (X & 1)) * 8)) & 0xFF, u, v, PS_ONE / S, 0, &tap);
                    for (int r = 0; r < PT_TILE_H; r += 2)
                        fir(acc, &tap, r * stride, n, o->raw + (r * S + Y) * W + tx * S + X, P);
                }
                if (o->green)
                {
                    plan(cov, &t, cfa, 1, u, v, PS_ONE / S, o->sharpen, &tap);
                    for (int r = 0; r < PT_TILE_H; r += 2)
                        fir(acc, &tap, r * stride, n, o->green + (r * S + Y) * W + tx * S + X, P);
                }
            }
        if (o->green)
            for (int c = 0; c < 2; c++)
                for (int Y = 0; Y < S; Y++)
                    for (int X = 0; X < S; X++)
                    {
                        plan(cov, &t, cfa, c * 2, out_pos(4 * X + 1, S), out_pos(4 * Y + 1, S), 0, 0, &tap);
                        for (int r = 0; r < PT_TILE_H; r += 2)
                            fir(acc, &tap, r * stride, n, o->rb[c] + (r / 2 * S + Y) * (W / 2) + tx * S / 2 + X, S);
                    }
    }
}
