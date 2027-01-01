/* pixshift: alignment and fusion of handheld photos (portable). GPL v2 or later.
 *
 * Same idea as ps_core.c: where all frames differ by a plain shift, filters
 * repeat with the Bayer pattern. Handheld, that is only true for small tiles, so
 * filters are solved for each tile, and that has to be quick: 32-bit integers
 * only, covariance from a table, and a single division. */

#include "ps_tiles.h"
#include "ps_jpeg.h"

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
        for (int i = 0; i < PT_BLOCK; i += 8)       /* two pairs of lines are enough */
        {
            const uint8_t * p = (const uint8_t *) frame + (y0 + y * PT_BLOCK + i) * g->pitch;
            if (!(x0 & 7))
            {
                /* pixels 0, 1, 4 and 5 of 8 are needed, and these are always at the same place */
                const uint16_t * a = (const uint16_t *)(p + x0 / 8 * 14), * b = a + g->pitch / 2;
                for (int x = 0; x < m->w; x++)
                {
                    int s = 0;
                    for (int j = 0; j < 2; j++, a += 7, b += 7)
                    {
                        #define FOUR(p) s += (p[0] >> 2) + ((p[0] & 3) << 12 | p[1] >> 4) + ((p[3] & 0xFF) << 6 | p[4] >> 10) + ((p[4] & 0x3FF) << 4 | p[5] >> 12);
                        FOUR(a) FOUR(b)
                        #undef FOUR
                    }
                    out[x] += MAX((s >> 3) - black * 2, 0);
                }
                continue;
            }
            ps_unpack_line(p, g->width, l0);
            ps_unpack_line(p + g->pitch, g->width, l1);
            const int16_t * a = l0 + x0, * b = l1 + x0;
            for (int x = 0; x < m->w; x++, a += PT_BLOCK, b += PT_BLOCK)
            {
                int s = 0;
                for (int j = 0; j < PT_BLOCK; j += 4) s += a[j] + a[j+1] + b[j] + b[j+1];
                out[x] += MAX((s >> 3) - black * 2, 0);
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
    /* nothing to see, or a repeating pattern: hands don't move that much */
    return sad + (sad >> 7) * (ABS(sx) + ABS(sy));
}

/* Exposure time is never exactly the same, and a uniform difference in brightness can be
 * more than what there is to see; so, make them equal. Result in tmp, unless it doesn't fit. */
static struct pt_map same_brightness(const struct pt_map * a, const struct pt_map * b, uint16_t * tmp, int size)
{
    int n = a->w * a->h;
    uint32_t sa = 0, sb = 0;
    struct pt_map r = *b;
    if (n > size) return r;
    for (int i = 0; i < n; i++) { sa += a->px[i] >> 4; sb += b->px[i] >> 4; }
    while (sa >= 1 << 20) { sa >>= 1; sb >>= 1; }
    if (!sb) return r;
    uint32_t gain = COERCE((sa << 12) / sb, 2048, 5120);
    for (int i = 0; i < n; i++) { uint32_t v = b->px[i] * gain >> 12; tmp[i] = MIN(v, 65535); }
    r.px = tmp;
    return r;
}

/* A large movement is rare. With a repeating pattern, there's a similar match for each
 * period, and which one fits best depends on how it falls on the overview pixels. So,
 * take the one with the least movement that is about as good, and a minimum on its own. */
static void nearest_match(const struct pt_map * a, const struct pt_map * b, int * sx, int * sy, int m)
{
    enum { N = 25 };
    uint32_t sad[N][N], best = ~0u;
    int dist = MAX(ABS(*sx), ABS(*sy)), n = m / 2 * 2 + 1;
    if (dist < 4 || n > N) return;
    uint32_t sum = 0;
    for (int j = 0; j < n; j++)
        for (int i = 0; i < n; i++)
        {
            uint32_t s = map_sad(a, b, i * 2 - m / 2 * 2, j * 2 - m / 2 * 2, m, 5, ~0u) >> 4;
            sad[j][i] = s;
            sum += s / (n * n);
            best = MIN(best, s);
        }
    if (sum <= best) return;
    uint32_t limit = best + (sum - best) / 3;
    int near = *sx * *sx + *sy * *sy, x0 = *sx, y0 = *sy;
    for (int j = 1; j < n - 1; j++)
        for (int i = 1; i < n - 1; i++)
        {
            uint32_t s = sad[j][i];
            int x = i * 2 - m / 2 * 2, y = j * 2 - m / 2 * 2, d = x * x + y * y;
            if (s > limit || d >= near || MAX(ABS(x - x0), ABS(y - y0)) < 4) continue;
            int lowest = 1;
            for (int v = -1; v <= 1; v++) for (int u = -1; u <= 1; u++) if (sad[j+v][i+u] < s) lowest = 0;
            if (lowest) { near = d; *sx = x; *sy = y; }
        }
}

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
    nearest_match(a, b, sx, sy, m);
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

struct sample { int x, y, d[2], ok, err; };

/* where the frames match well, the position is most accurate */
static float weight_of(const struct sample * p, int best)
{
    int e = MIN(p->err, 0x7FFF);
    return MAX((float)(best * best + 16) / (float)(e * e + 16), 0.05f);
}

static int best_err(const struct sample * p, int n)
{
    int best = 0x7FFF;
    for (int k = 0; k < n; k++) if (p[k].ok) best = MIN(best, p[k].err);
    return best;
}

/* Result of a fit: position error at (x,y) is that of a single measurement times sqrt(leverage) */
struct fit { int simple; float inv[6][6]; float x, y, one, dist; };

/* Few windows: shift, rotation and scale only. That's what hands do, and it's known
 * everywhere, even if all of the windows are in one row (landscape with a blank sky). */
static int fit_simple(const struct ps_geom * g, const struct sample * p, int n, struct pt_warp * w, struct fit * f)
{
    int best = best_err(p, n);
    float sw = 0, sx = 0, sy = 0, dx = 0, dy = 0;
    f->simple = 1;
    for (int k = 0; k < n; k++)
    {
        if (!p[k].ok) continue;
        float q = weight_of(&p[k], best);
        sw += q;
        sx += q * (float) p[k].x;    sy += q * (float) p[k].y;
        dx += q * (float) p[k].d[0]; dy += q * (float) p[k].d[1];
    }
    float in = 1.0f / sw, s2 = 0, zoom = 0, rot = 0;
    sx *= in; sy *= in; dx *= in; dy *= in;
    for (int k = 0; k < n; k++)
    {
        if (!p[k].ok) continue;
        float q = weight_of(&p[k], best);
        float x = (float) p[k].x - sx, y = (float) p[k].y - sy, ex = (float) p[k].d[0] - dx, ey = (float) p[k].d[1] - dy;
        s2 += q * (x * x + y * y);
        zoom += q * (x * ex + y * ey);
        rot  += q * (x * ey - y * ex);
    }
    if (s2 < 1000.0f) return 0;
    zoom /= s2; rot /= s2;
    f->x = sx; f->y = sy; f->one = in; f->dist = 1.0f / s2;
    /* see basis */
    float hw = (float)(g->x2 - g->x1) * 0.5f, hh = (float)(g->y2 - g->y1) * 0.5f;
    float cx = (float)(g->x1 + g->x2) * 0.5f - sx, cy = (float)(g->y1 + g->y2) * 0.5f - sy;
    for (int i = 3; i < 6; i++) w->c[0][i] = w->c[1][i] = 0;
    w->c[0][0] = dx + zoom * cx - rot * cy; w->c[0][1] = zoom * hw; w->c[0][2] = -rot * hh;
    w->c[1][0] = dy + rot * cx + zoom * cy; w->c[1][1] = rot * hw;  w->c[1][2] = zoom * hh;
    return 1;
}

/* least squares; quadratic: also perspective and distortion */
static int fit(const struct ps_geom * g, const struct sample * p, int n, struct pt_warp * w, struct fit * f)
{
    enum { N = 6, COLS = N * 2 + 2 };
    float m[N][COLS];
    int best = best_err(p, n);
    f->simple = 0;
    for (int i = 0; i < N; i++) for (int j = 0; j < COLS; j++) m[i][j] = i == j ? 1e-3f : j == N + 2 + i ? 1.0f : 0;
    for (int k = 0; k < n; k++)
    {
        if (!p[k].ok) continue;
        float b[N], weight = weight_of(&p[k], best);
        basis(g, p[k].x, p[k].y, b);
        for (int i = 0; i < N; i++)
        {
            for (int j = 0; j < N; j++) m[i][j] += b[i] * b[j] * weight;
            for (int e = 0; e < 2; e++) m[i][N + e] += b[i] * weight * (float) p[k].d[e];
        }
    }
    for (int c = 0; c < N; c++)             /* symmetric, positive definite: no pivoting */
    {
        if (m[c][c] < 0.01f) return 0;
        for (int r = 0; r < N; r++)
        {
            if (r == c) continue;
            float q = m[r][c] / m[c][c];
            for (int k = c; k < COLS; k++) m[r][k] -= q * m[c][k];
        }
    }
    for (int i = 0; i < N; i++)
    {
        float q = 1.0f / m[i][i];
        for (int j = 0; j < N; j++) f->inv[i][j] = m[i][N + 2 + j] * q;
        for (int e = 0; e < 2; e++) w->c[e][i] = m[i][N + e] * q;
    }
    return 1;
}

static float leverage(const struct ps_geom * g, const struct fit * f, int x, int y)
{
    if (f->simple)
    {
        float dx = (float) x - f->x, dy = (float) y - f->y;
        return f->one + (dx * dx + dy * dy) * f->dist;
    }
    float b[6], h = 0;
    basis(g, x, y, b);
    for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) h += b[i] * f->inv[i][j] * b[j];
    return h;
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

/* Drop the worst window until all of them agree (tolerance in 1/256 px).
 * The worst one is that with the largest distance from what the others say: in a corner,
 * the fit follows a wrong window, and the distance from the fit doesn't look bad at all. */
static int fit_robust(const struct ps_geom * g, struct sample * p, int n, struct pt_warp * w, int tolerance)
{
    int left = 0;
    for (int i = 0; i < n; i++) left += p[i].ok;
    int start = left;
    for (;;)
    {
        struct fit f;
        float b[6], sum = 0;
        if (left < 3 || left * 2 < start) return 0;
        if (!(left >= 10 && fit(g, p, n, w, &f)) && !fit_simple(g, p, n, w, &f)) return 0;
        int worst = -1, err = 0, best = best_err(p, n);
        float worst_other = 0;
        for (int i = 0; i < n; i++)
        {
            if (!p[i].ok) continue;
            basis(g, p[i].x, p[i].y, b);
            int ex = p[i].d[0] - (int) eval(w->c[0], b), ey = p[i].d[1] - (int) eval(w->c[1], b);
            ex = MIN(ABS(ex), 20000); ey = MIN(ABS(ey), 20000);
            int e = iroot(ex * ex + ey * ey);
            float weight = weight_of(&p[i], best), rest = 1.0f - weight * leverage(g, &f, p[i].x, p[i].y);
            float other = (float) e / MAX(rest, 0.1f);
            sum += weight * (float) e * (float) e;
            err = MAX(err, e);
            if (worst < 0 || other > worst_other) { worst_other = other; worst = i; }
        }
        w->err = err;
        w->windows = left;
        if (err <= tolerance && worst_other <= (float)(3 * tolerance))
        {
            /* Also good where there are no windows? Expected error in the corners: at most 1/2 px,
             * or 2 px where it can't be measured, as there is hardly anything to see. */
            sum = sum / (float) MAX(left - (f.simple ? 2 : 6), 1) + 16.0f;
            if (tolerance < 100) for (int i = 0; i < 4; i++)
            {
                int corner = (i & 1 ? PT_GRID_X - 1 : 0) + (i & 2 ? n - PT_GRID_X : 0);
                float limit = p[corner].ok ? 128.0f : 512.0f;
                if (sum * leverage(g, &f, i & 1 ? g->x2 : g->x1, i & 2 ? g->y2 : g->y1) > limit * limit) return 0;
            }
            return 1;
        }
        p[worst].ok = 0;
        left--;
    }
}

/* strength of fine detail in a few lines of the window: the frame with the least motion blur has most of it */
static uint32_t fine_detail(const struct ps_geom * g, const void * frame, int x0, int y0)
{
    enum { N = PT_WIN_W * 4 };
    int16_t l0[N], l1[N];
    uint32_t sum = 0;
    for (int y = 4; y < PT_WIN_H * 4 - 2; y += 16)
    {
        const uint8_t * p = (const uint8_t *) frame + (y0 + y) * g->pitch + x0 / 8 * 14;
        ps_unpack_line(p, N, l0);
        ps_unpack_line(p + g->pitch, N, l1);
        int c0 = 0, c1 = 0;             /* pairs of pixels, 1:2:1 */
        uint32_t row = 0;
        for (int x = 0; x + 6 <= N; x += 4)
        {
            const int16_t * a = l0 + x, * b = l1 + x;
            int c2 = a[0] + a[1] + b[0] + b[1] + 2 * (a[2] + a[3] + b[2] + b[3]) + a[4] + a[5] + b[4] + b[5];
            if (x >= 8) { int d = 2 * c1 - c0 - c2; row += ABS(d) >> 4; }
            c0 = c1; c1 = c2;
        }
        sum += row;
    }
    return sum >> 3;
}

struct pt_debug pt_debug;

static int align_result(const struct sample * p, const struct pt_warp * w, int reason)
{
    pt_debug.reason = reason;
    pt_debug.left = w->windows;
    pt_debug.err = w->err;
    for (int i = 0; i < PT_GRID_X * PT_GRID_Y; i++)
    {
        pt_debug.w[i].ok = p[i].ok;
        pt_debug.w[i].err = p[i].err;
        for (int e = 0; e < 2; e++) pt_debug.w[i].d[e] = p[i].d[e];
    }
    return reason == 0;
}

int pt_align(struct pt_set * s, int k, const void * frame, uint16_t * mem)
{
    const struct ps_geom * g = &s->g;
    enum { SIZE = PT_WIN_W * PT_WIN_H, NW = PT_GRID_X * PT_GRID_Y, WW = PT_WIN_W * 4, WH = PT_WIN_H * 4 };
    int aw = g->x2 - g->x1, ah = g->y2 - g->y1;
    pt_debug = (struct pt_debug) { .sx = 0 };
    s->usable[k] = 0;
    for (int e = 0; e < 2; e++) for (int i = 0; i < 6; i++) s->warp[k].c[e][i] = 0;
    s->warp[k].windows = s->warp[k].err = 0;
    if (aw < WW + 64 || ah < WH + 64) return 0;

    int sx = 0, sy = 0;
    if (k)
    {
        struct pt_map b = same_brightness(&s->map[0], &s->map[k], mem + NW * SIZE, NW * SIZE);
        coarse_align(&s->map[0], &b, &sx, &sy);
    }
    sx *= PT_BLOCK; sy *= PT_BLOCK;

    int min_x = (g->x1 + 7) & ~7, max_x = (g->x2 - WW) & ~7;
    int min_y = (g->y1 + 1) & ~1, max_y = (g->y2 - WH) & ~1;
    struct sample p[NW];
    struct { int x, y; } at[NW];        /* where the window is in this frame, relative to the reference */
    struct ps_cells ref = { PT_WIN_W, PT_WIN_H, 0 }, cur;
    uint32_t sharp = 0;
    for (int i = 0; i < NW; i++)
    {
        int x0 = (g->x1 + 16 + (aw - WW - 32) * (i % PT_GRID_X) / (PT_GRID_X - 1)) & ~7;
        int y0 = (g->y1 + 16 + (ah - WH - 32) * (i / PT_GRID_X) / (PT_GRID_Y - 1)) & ~1;
        p[i].ok = p[i].d[0] = p[i].d[1] = 0;
        p[i].err = 0;                   /* all the same at first: with rotation, this says nothing */
        p[i].x = x0 + WW / 2;
        p[i].y = y0 + WH / 2;

        /* the window moves along with the image, but has to stay inside */
        int cx = COERCE(x0 + sx, min_x, max_x), cy = COERCE(y0 + sy, min_y, max_y);
        at[i].x = cx - x0;
        at[i].y = cy - y0;
        ref.px = mem + i * SIZE;
        cur.px = k ? ref.px + NW * SIZE : ref.px;
        ps_extract_cells4(g, frame, cx, cy, PT_WIN_W, PT_WIN_H, &cur);
        sharp += fine_detail(g, frame, cx, cy);
        if (!k) continue;

        struct ps_shift d;
        if (!ps_register4(&ref, &cur, &d)) continue;
        p[i].d[0] = d.dx + at[i].x * PS_ONE;
        p[i].d[1] = d.dy + at[i].y * PS_ONE;
        p[i].ok = 1;
        pt_debug.found++;
        pt_debug.w[i].ok0 = 1;
        for (int e = 0; e < 2; e++) pt_debug.w[i].d0[e] = p[i].d[e];
    }
    s->sharp[k] = sharp;
    s->usable[k] = 1;
    pt_debug.sx = sx; pt_debug.sy = sy;
    for (int i = 0; i < NW; i++) { pt_debug.w[i].x = at[i].x; pt_debug.w[i].y = at[i].y; }
    if (!k) return 1;

    /* Rotation makes the shift vary within a window; now that we know by how
     * much, measure again, until it settles. That's usually after 2 times; with moving
     * objects, the first result can be far off, and it takes longer. */
    s->usable[k] = 0;
    if (!fit_robust(g, p, NW, &s->warp[k], 400)) return align_result(p, &s->warp[k], 1);
    for (int pass = 0; ; pass++)
    {
        pt_debug.passes = pass;
        if (pass == 8) return align_result(p, &s->warp[k], 3);
        int start[NW][2];
        for (int i = 0; i < NW; i++)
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
            ref.px = mem + i * SIZE;
            cur.px = ref.px + NW * SIZE;
            cur.w = PT_WIN_W; cur.h = PT_WIN_H;
            /* read it again only if too much of the window was somewhere else */
            int x0 = p[i].x - WW / 2, y0 = p[i].y - WH / 2, dx = start[i][0] = (int) q[0], dy = start[i][1] = (int) q[1];
            int cx = COERCE(x0 + (dx >> 8), min_x, max_x) & ~7, cy = COERCE(y0 + (dy >> 8), min_y, max_y) & ~1;
            if (ABS(cx - x0 - at[i].x) > 24 || ABS(cy - y0 - at[i].y) > 24)
            {
                at[i].x = cx - x0;
                at[i].y = cy - y0;
                ps_extract_cells4(g, frame, cx, cy, PT_WIN_W, PT_WIN_H, &cur);
            }
            struct ps_shift d = { .dx = dx - at[i].x * PS_ONE, .dy = dy - at[i].y * PS_ONE };
            p[i].ok = ps_refine(&ref, &cur, grad, &d);
            p[i].err = d.err;
            p[i].d[0] = d.dx + at[i].x * PS_ONE;
            p[i].d[1] = d.dy + at[i].y * PS_ONE;
        }
        if (!fit_robust(g, p, NW, &s->warp[k], pass ? 100 : 200)) return align_result(p, &s->warp[k], 2);
        int change = 0;
        for (int i = 0; i < NW; i++)
        {
            float b[6];
            basis(g, p[i].x, p[i].y, b);
            for (int e = 0; e < 2; e++) change = MAX(change, ABS((int) eval(s->warp[k].c[e], b) - start[i][e]));
        }
        /* 1/16 px; the next change would be a lot smaller. If it takes long, that's where
         * there is nothing to see; the check below decides whether that matters. */
        if (change < (pass < 4 ? 16 : 64)) break;
    }
    s->usable[k] = fit_robust(g, p, NW, &s->warp[k], 80);
    return align_result(p, &s->warp[k], s->usable[k] ? 0 : 4);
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

/* ------------------------------------------------------- 8-bit frames */

/* Once aligned, frames are kept as code = scale * sqrt(level + offset), 8 bits.
 * Shot noise grows with the square root of brightness, so the steps are always
 * about a third of the noise. All frames fit in memory, the filters can
 * read them directly, and noise is the same everywhere. */

void pt_set_levels(struct pt_set * s, int black, int white, int noise)
{
    s->black = black;
    s->white = s->out_white = white;
    /* enough room below black for noise, or else dark areas would get brighter */
    s->offset = COERCE(noise * 4, 64, 1024);
}

static int code_scale(const struct pt_set * s)          /* Q8 */
{
    return 255 * 256 * 16 / iroot((s->white - s->black + s->offset) * 256);
}

void pt_make_codes(const struct pt_set * s, uint8_t * lut)
{
    int scale = code_scale(s);
    for (int i = 0; i < PT_CODES; i++)
    {
        int v = i * 4 + 2 - s->black + s->offset;
        lut[i] = v <= 0 ? 0 : MIN((iroot(v * 256) * scale + 2048) >> 12, 255);
    }
}

void pt_encode(const struct ps_geom * g, const void * src, uint8_t * dst, const uint8_t * lut)
{
    /* never writes ahead of what it reads, so src == dst is fine */
    const uint16_t * p = src;
    uint32_t * o = (uint32_t *) dst;
    #define CODE(v) lut[(v) & 0xFFF]
    for (int n = g->width / 8 * g->height; n > 0; n--, p += 7, o += 2)
    {
        uint32_t a = (uint32_t) p[0] << 16 | p[1], b = (uint32_t) p[2] << 16 | p[3], c = (uint32_t) p[4] << 16 | p[5], d = p[6];
        uint32_t v = lut[a >> 20];
        v |= CODE(a >> 6) << 8;
        v |= CODE(a << 8 | b >> 24) << 16;
        v |= (uint32_t) CODE(b >> 10) << 24;
        uint32_t w = CODE(b << 4 | c >> 28);
        w |= CODE(c >> 14) << 8;
        w |= CODE(c) << 16;
        w |= (uint32_t) CODE(d >> 2) << 24;
        o[0] = v; o[1] = w;
    }
}

void pt_decode_row(const struct pt_set * s, uint16_t * row, int n)
{
    /* row = code * 64; level = (code / scale)^2 - offset; small enough for fast 16-bit multiplications */
    int scale = code_scale(s), add = s->black - s->offset;
    int16_t m = (int)(4294967296.0f / ((float) scale * (float) scale) + 0.5f);      /* 2^32 / scale^2 */
    for (; n > 0; n--)
    {
        int16_t v = *row;
        int16_t sq = (v * v) >> 13;
        int l = ((sq * m + (1 << 14)) >> 15) + add;
        if ((uint32_t) l > 16383) l = l < 0 ? 0 : 16383;
        *row++ = l;
    }
}

/* --------------------------------------------------------------- planning */

#define TAPS      6
#define MARGIN    4
#define COV_SIZE  1024                  /* vs. squared distance, up to 4 px */
#define COV(d2)   MIN((uint32_t)(d2) >> 10, COV_SIZE - 1)
#define Q14       (1 << 14)

struct tile
{
    int n;                              /* frames that take part */
    int sx[PT_MAX_FRAMES], sy[PT_MAX_FRAMES];   /* remaining shift, 0 ... 2 px */
    const uint8_t * px[PT_MAX_FRAMES];  /* -> first pixel of the tile */
    int gain[PT_MAX_FRAMES];            /* Q12, for codes */
    int stride;
};

struct filter { const uint8_t * p[TAPS]; int32_t w[TAPS / 2]; };       /* weights: two in each word */
struct near { int d2, dx, dy, id; };    /* id: frame, row + 8, column + 8 */

/* covariance tables, filters */
struct mem
{
    int16_t cov[COV_SIZE], sharp[COV_SIZE];
    uint16_t recip[64];
    struct filter f[40];                /* 16 raw, 16 green, 8 red and blue */
    uint8_t line[7 * PS_COLOR_ROW];     /* 4 rows of green, 2 half rows of red, and of blue; + alignment */
};
typedef char check_mem[sizeof(struct mem) <= PT_TILE_MEM ? 1 : -1];

static float cov(float r2) { return 16384.0f / (1.0f + 0.7f * r2); }

void pt_init_mem(const struct pt_out * o, void * mem)
{
    struct mem * m = mem;
    float e = 1.0f / (float) o->scale, s = (float) o->sharpen * 0.01f;
    for (int i = 0; i < COV_SIZE; i++)
    {
        /* Sharpening: minus the average of 4 pixels around it. This depends on
         * the direction too, but hardly: use what's between straight and diagonal */
        float r2 = ((float) i + 0.5f) / 64.0f, c = cov(r2);
        float d2 = r2 + e * e, w = 2.0f * 0.7f * e / (1.0f + 0.7f * d2);
        float x = w * w * r2;           /* mean of 1/(1+t), t = +-w*r*cos, +-w*r*sin */
        float mean = 0.5f * cov(d2) * (1.0f / (1.0f - x * 0.853f) + 1.0f / (1.0f - x * 0.147f));
        m->cov[i] = (int)(c + 0.5f);
        c += s * (c - mean);
        m->sharp[i] = (int)(c + (c < 0 ? -0.5f : 0.5f));
    }
    for (int i = 0; i < 64; i++) m->recip[i] = (128 << 15) / (2 * i + 129);
}

/* 2^27 / v; v = 2^8 ... 2^15 */
static inline int32_t recip(const uint16_t * table, uint32_t v)
{
    int n = __builtin_clz(v) - 16;
    v <<= n;                                            /* 2^15 ... 2^16 */
    uint32_t r = table[(v >> 9) - 64];                  /* 2^30 / v, first guess */
    r = (r * (0x8000 - ((v * r) >> 16))) >> 14;
    return n >= 3 ? r << (n - 3) : r >> (3 - n);
}

#define UNROLL _Pragma("GCC unroll 8")
static inline __attribute__((always_inline)) void solve(const struct mem * m, const struct near * q, const int nb,
    const int16_t * target, int32_t * a, int32_t * b, int32_t * sum_a, int32_t * sum_b)
{
    /* K = L D L'; two right hand sides: covariance to the target, and ones.
     * K, L, D: Q14, solutions: Q12 */
    int32_t L[TAPS][TAPS], U[TAPS], inv[TAPS];
    UNROLL for (int j = 0; j < nb; j++)
    {
        int x = q[j].dx, y = q[j].dy;
        int32_t s, sa = target[COV(q[j].d2)] << 12, sb = Q14 << 12;
        UNROLL for (int i = 0; i < j; i++)
        {
            int dx = x - q[i].dx, dy = y - q[i].dy;
            s = m->cov[COV(dx * dx + dy * dy)] << 14;
            UNROLL for (int k = 0; k < i; k++) s -= U[k] * L[i][k];
            U[i] = s >> 14;
        }
        s = (Q14 + Q14 / 100 * 3) << 14;
        UNROLL for (int i = 0; i < j; i++)
        {
            int32_t l = (U[i] * inv[i]) >> 13;
            s -= U[i] * l;
            sa -= l * a[i]; sb -= l * b[i];
            L[j][i] = l;
        }
        inv[j] = recip(m->recip, MAX(s >> 14, 256));    /* Q13 */
        a[j] = sa >> 14; b[j] = sb >> 14;
    }
    int32_t ta = 0, tb = 0;
    UNROLL for (int j = nb - 1; j >= 0; j--)
    {
        int32_t sa = a[j] * (inv[j] >> 2), sb = b[j] * (inv[j] >> 2);       /* Q23 */
        sa *= 8; sb *= 8;                                                   /* Q26 */
        UNROLL for (int k = j + 1; k < nb; k++) { sa -= L[k][j] * a[k]; sb -= L[k][j] * b[k]; }
        ta += a[j] = sa >> 14;
        tb += b[j] = sb >> 14;
    }
    *sum_a = ta; *sum_b = tb;
}

static __attribute__((noinline)) void solve_few(const struct mem * m, const struct near * q, int nb,
    const int16_t * target, int32_t * a, int32_t * b, int32_t * sum_a, int32_t * sum_b)
{
    solve(m, q, nb, target, a, b, sum_a, sum_b);
}

/* keeps the list sorted; returns 0 if it's full of closer ones */
static inline int add_near(struct near * q, int * nb, int d2, int x, int y, int id)
{
    int i = *nb;
    if (i == TAPS) { if (d2 >= q[TAPS-1].d2) return 0; i = TAPS - 1; }
    else *nb = i + 1;
    for (; i > 0 && q[i-1].d2 > d2; i--) q[i] = q[i-1];
    q[i].d2 = d2; q[i].dx = x; q[i].dy = y; q[i].id = id;
    return 1;
}

/* Best linear prediction (kriging) from the nearest samples, given how similar
 * pixels are at some distance; like plan_pixel in ps_core.c, but in 32 bits. */
static void plan(const struct mem * m, const struct tile * t, int cfa, int c, int u, int v, const int16_t * target, struct filter * f)
{
    struct near q[TAPS], all[2 * PT_MAX_FRAMES];
    int nb = 0, num = 0;
    for (int p = 0; p < 4; p++)
    {
        if (((cfa >> (p * 8)) & 0xFF) != c) continue;
        int px = p & 1, py = p >> 1, uu = u - px * PS_ONE, vv = v - py * PS_ONE;
        for (int k = 0; k < t->n; k++)
        {
            /* nearest one in this frame */
            int pu = uu + t->sx[k], pv = vv + t->sy[k];
            int i0 = (pu + PS_ONE) >> 9, j0 = (pv + PS_ONE) >> 9;
            int x = i0 * 2 * PS_ONE - pu, y = j0 * 2 * PS_ONE - pv, d2 = x * x + y * y;
            int id = k << 8 | (j0 * 2 + py + 8) << 4 | (i0 * 2 + px + 8);
            struct near * z = &all[num++];
            z->d2 = d2; z->dx = x; z->dy = y; z->id = id;
            add_near(q, &nb, d2, x, y, id);
        }
    }
    /* The next ones are at least 1 pixel away in one direction. Often there's no need to look at them. */
    int cand = t->n >= 9 ? 1 : t->n >= 4 ? 2 : 4;
    if (cand > 1 && (nb < TAPS || q[TAPS-1].d2 > PS_ONE * PS_ONE))
        for (int k = 0; k < num; k++)
        {
            /* first in the direction where that is closer */
            int dx = all[k].dx, dy = all[k].dy, first = ABS(dx) >= ABS(dy) ? 1 : 2;
            for (int z = 1; z < cand; z++)
            {
                int which = z == 1 ? first : z == 2 ? 3 - first : z;
                int x = dx, y = dy, id = all[k].id;
                if (which & 1) { if (dx > 0) { id -= 2; x -= 512; } else { id += 2; x += 512; } }
                if (which & 2) { if (dy > 0) { id -= 2 << 4; y -= 512; } else { id += 2 << 4; y += 512; } }
                if (!add_near(q, &nb, x * x + y * y, x, y, id)) break;
            }
        }

    int32_t a[TAPS], b[TAPS], w[TAPS], ta, tb;
    if (nb == TAPS) solve(m, q, TAPS, target, a, b, &ta, &tb);      /* almost always */
    else solve_few(m, q, nb, target, a, b, &ta, &tb);
    int32_t lam = ((4096 - ta) * 4096) / tb, sum = 0;                       /* Q12 */
    for (int i = 0; i < nb; i++) sum += w[i] = (a[i] * 2 + ((b[i] * lam) >> 11));   /* Q13 */
    w[0] += 8192 - sum;
    for (int i = 0; i < TAPS; i++)
    {
        int id = q[i < nb ? i : 0].id, k = id >> 8;
        int g = i < nb ? (w[i] * t->gain[k] + 2048) >> 12 : 0;
        f->p[i] = t->px[k] + ((id >> 4 & 15) - 8) * t->stride + (id & 15) - 8;
        if (i & 1) f->w[i >> 1] |= (uint32_t) g << 16;
        else f->w[i >> 1] = g & 0xFFFF;
    }
}

/* -------------------------------------------------------------- rendering */

/* Every second byte; result = code * 64. This is the innermost loop of it all. */
#if defined(__arm__) && !defined(__thumb__)
/* Loads are followed by something else, otherwise the CPU has to wait for them.
 * r3-r8: samples, r9-r11: weights (two in each), ip: count, lr: output */
#define FIR(stride) \
static __attribute__((naked, noinline)) void fir_##stride(const struct filter * f, int off, int n, uint16_t * out) \
{ \
    asm("push   {r4-r11, lr}\n" \
        "mov    lr, r3\n" \
        "mov    ip, r2\n" \
        "ldm    r0, {r3-r11}\n" \
        "add    r3, r3, r1\n" \
        "add    r4, r4, r1\n" \
        "add    r5, r5, r1\n" \
        "add    r6, r6, r1\n" \
        "add    r7, r7, r1\n" \
        "add    r8, r8, r1\n" \
        "1:\n" \
        "ldrb   r0, [r3], #2\n" \
        "ldrb   r1, [r4], #2\n" \
        "nop\n" \
        "smulbb r2, r0, r9\n" \
        "ldrb   r0, [r5], #2\n" \
        "smlabt r2, r1, r9, r2\n" \
        "ldrb   r1, [r6], #2\n" \
        "smlabb r2, r0, r10, r2\n" \
        "ldrb   r0, [r7], #2\n" \
        "smlabt r2, r1, r10, r2\n" \
        "ldrb   r1, [r8], #2\n" \
        "smlabb r2, r0, r11, r2\n" \
        "sub    ip, ip, #1\n" \
        "smlabt r2, r1, r11, r2\n" \
        "cmp    r2, #0x200000\n"               /* 16384 << 7 */ \
        "mvncs  r2, r2, asr #31\n"             /* below 0: 0, too large: -1 */ \
        "movcs  r2, r2, lsr #11\n" \
        "mov    r2, r2, lsr #7\n" \
        "strh   r2, [lr], #2*" #stride "\n" \
        "cmp    ip, #0\n" \
        "bne    1b\n" \
        "pop    {r4-r11, pc}\n"); \
}
typedef char check_filter[sizeof(struct filter) == 36 ? 1 : -1];
#else
#define FIR(stride) \
static void fir_##stride(const struct filter * f, int off, int n, uint16_t * out) \
{ \
    for (int x = 0; x < n; x++) \
    { \
        int32_t v = 0; \
        for (int i = 0; i < TAPS; i++) v += f->p[i][off + 2 * x] * (i & 1 ? f->w[i >> 1] >> 16 : (int16_t) f->w[i >> 1]); \
        if ((uint32_t) v >= 1 << 21) v = v < 0 ? 0 : (1 << 21) - 1; \
        out[x * stride] = v >> 7; \
    } \
}
#endif
FIR(1)
FIR(2)
FIR(4)

/* The same for rows in the cache, aligned to their size. Clamping is hardly ever necessary, so just
 * find out if it is (returned: all results combined). STEP: of the output, bytes; the row ends
 * where the address has no bits of MASK any more. 4 pixels at once.
 * r0, r1: samples, r2: sum, r3-r8: where they are, r9-r11: weights, ip: all sums, lr: output */
#if defined(__arm__) && !defined(__thumb__)
#define TAP(reg, next, weight) \
        "smla" weight ", r2\n" \
        "ldrb   " reg ", [" next "], #2\n"
#define PIXEL(STEP) \
        "smulbb r2, r0, r9\n" \
        "ldrb   r0, [r5], #2\n" \
        TAP("r1", "r6", "bt r2, r1, r9") \
        TAP("r0", "r7", "bb r2, r0, r10") \
        TAP("r1", "r8", "bt r2, r1, r10") \
        TAP("r0", "r3", "bb r2, r0, r11") \
        "smlabt r2, r1, r11, r2\n" \
        "ldrb   r1, [r4], #2\n" \
        "orr    ip, ip, r2\n" \
        "mov    r2, r2, lsr #7\n" \
        "strh   r2, [lr], #" #STEP "\n"
#define FIR_LINE(STEP, N) \
static __attribute__((naked, noinline)) uint32_t line_##STEP##_##N(const struct filter * f, int off, uint16_t * out) \
{ \
    asm("push   {r4-r11, lr}\n" \
        "mov    lr, r2\n" \
        "mov    ip, #0\n" \
        "ldm    r0, {r3-r11}\n" \
        "add    r3, r3, r1\n" \
        "add    r4, r4, r1\n" \
        "add    r5, r5, r1\n" \
        "add    r6, r6, r1\n" \
        "add    r7, r7, r1\n" \
        "add    r8, r8, r1\n" \
        "ldrb   r0, [r3], #2\n" \
        "ldrb   r1, [r4], #2\n" \
        "1:\n" \
        PIXEL(STEP) PIXEL(STEP) PIXEL(STEP) PIXEL(STEP) \
        "tst    lr, #" #STEP " * " #N " - " #STEP "\n" \
        "bne    1b\n" \
        "mov    r0, ip\n" \
        "pop    {r4-r11, pc}\n"); \
}
FIR_LINE(8, 8) FIR_LINE(8, 16) FIR_LINE(8, 32)
FIR_LINE(4, 8) FIR_LINE(4, 16) FIR_LINE(4, 32)
FIR_LINE(2, 8) FIR_LINE(2, 16) FIR_LINE(2, 32)
typedef uint32_t (* line_func)(const struct filter *, int, uint16_t *);
static line_func get_line_func(int phases, int n)
{
    static const line_func line[3][3] = {{line_2_8, line_2_16, line_2_32}, {line_4_8, line_4_16, line_4_32}, {line_8_8, line_8_16, line_8_32}};
    return line[phases >> 1][n >> 4];
}
#else
typedef void * line_func;
static line_func get_line_func(int phases, int n) { (void) phases; (void) n; return 0; }
#endif

/* all output columns of one row */
static void fir_line(line_func func, const struct filter * f, int phases, int off, int n, uint16_t * out)
{
#if defined(__arm__) && !defined(__thumb__)
    uint32_t v = 0;
    for (int i = 0; i < phases; i++) v |= func(f + i, off, out + i);
    if (!(v >> 21)) return;
#endif
    (void) func;
    for (int i = 0; i < phases; i++) (phases == 4 ? fir_4 : phases == 2 ? fir_2 : fir_1)(f + i, off, n, out + i);
}

void pt_out_init(const struct pt_set * s, struct pt_out * o, int scale)
{
    o->scale = scale;
    o->total = o->rejected = 0;
    o->x0 = (s->g.x1 + MARGIN + 7) & ~7;
    o->y0 = (s->g.y1 + MARGIN + 1) & ~1;
    o->w = (s->g.x2 - MARGIN - o->x0) & ~15;
    o->h = (s->g.y2 - MARGIN - o->y0) & ~15;

    /* The shift may vary by 0.35 px within a tile, i.e. be wrong by 0.17 px in its corners;
     * narrower ones are slower, and hardly better */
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
    while (o->tile_w > 16 && worst * o->tile_w > 90 * 256) o->tile_w >>= 1;
}

/* Sums over blocks of 4x4 Bayer cells, at a shift of 0 ... 1 cells (interpolated).
 * Inner cells count fully, wherever the shift is; this keeps errors from fine detail small. */
#define BLK (PT_TILE_H / 8)
typedef uint16_t __attribute__((may_alias)) halves;
#define COLS (PT_TILE_MAX / 8)
static void block_sums(const uint8_t * p, int stride, int w, int sx, int sy, int sum[BLK][COLS])
{
    int fx = sx >> 5, fy = sy >> 5;                     /* 1/16 cells */

    /* Two columns of Bayer cells at once: sums of the first cell in each block, and the other three */
    uint32_t first[BLK + 1][COLS * 2 + 2], rest[BLK][COLS * 2 + 2];
    int skip = (uintptr_t) p >> 1 & 1;
    const uint32_t * line = (const uint32_t *)(p - skip * 2);
    stride /= 4;
    for (int i = 0; i <= (w / 2 + skip) / 2; i++, line++)
    {
        const uint32_t * q = line;
        const uint32_t mask = 0x00FF00FF;
        uint32_t v, t;
        #define ROW v = *q; q += stride; t += v & mask; t += v >> 8 & mask;
        for (int j = 0; j < BLK; j++)
        {
            t = 0; ROW ROW                      first[j][i] = t;
            t = 0; ROW ROW ROW ROW ROW ROW      rest[j][i] = t;
        }
        t = 0; ROW ROW                          first[BLK][i] = t;
        #undef ROW
    }

    for (int j = 0; j < BLK; j++)
    {
        /* interpolated between lines: a part of the block below; both halves stay below 65536 */
        uint32_t line[COLS * 2 + 2];
        const uint32_t * a = first[j], * b = rest[j], * n = first[j + 1];
        for (int i = 0; i <= (w / 2 + skip) / 2; i++) line[i] = a[i] * (16 - fy) + n[i] * fy + b[i] * 16;

        const halves * c = (const halves *) line + skip;
        int before = c[0];
        for (int i = 0; i < w / 8; i++, c += 4)
        {
            int all = before + c[1] + c[2] + c[3];
            int next = c[4];                            /* between columns, the same */
            sum[j][i] = all * 16 + (next - before) * fx;
            before = next;
        }
    }
}   /* 64 pixels * 256 */

static int contrast(const uint8_t * p, int stride, int w)
{
    int lo = 1 << 20, hi = 0;
    for (int y = 0; y < PT_TILE_H; y += 4, p += 4 * stride)
        for (int x = 0; x < w; x += 4)
        {
            int c = p[x] + p[x+1] + p[x+stride] + p[x+stride+1];
            lo = MIN(lo, c); hi = MAX(hi, c);
        }
    return (hi - lo) / 4;
}

/* did anything in this tile move, or change? */
static int differs(int a[BLK][COLS], const struct tile * t, int k, int w, int limit)
{
    int b[BLK][COLS];
    block_sums(t->px[k], t->stride, w, t->sx[k], t->sy[k], b);
    for (int j = 0; j < BLK; j++)
        for (int i = 0; i < w / 8; i++)
        {
            int level = a[j][i] >> 10;                  /* code * 16 */
            int d = level - (((b[j][i] >> 10) * t->gain[k]) >> 12);
            /* noise; and at edges, alignment is not perfect */
            if (ABS(d) > limit + level / 32) return 1;
        }
    return 0;
}

/* centre of output pixel, see out_pos in ps_core.c */
static int out_pos(int X2, int scale) { return ((X2 + 1) * PS_ONE >> scale) - PS_ONE / 2; }       /* 1 or 2 */

static void fir_row(const struct filter * f, int phases, int off, int n, uint16_t * out)
{
    /* writes that miss the cache are slow, unless the line has been read before */
    for (int i = 0; i < n * phases; i += 16) (void) *(const volatile uint16_t *)(out + i);
    (void) *(const volatile uint16_t *)(out + n * phases - 1);
    void (*fir)(const struct filter *, int, int, uint16_t *) = phases == 4 ? fir_4 : phases == 2 ? fir_2 : fir_1;
    for (int i = 0; i < phases; i++) fir(f + i, off, n, out + i);
}

static void move_filter(struct filter * to, const struct filter * from, int offset)
{
    *to = *from;
    for (int i = 0; i < TAPS; i++) to->p[i] += offset;
}

void pt_render_band(const struct pt_set * s, struct pt_out * o, int y, void * memory)
{
    struct mem * m = memory;
    const int planes = o->green || o->yuv, S = o->scale, P = 2 * S, cfa = s->g.cfa, W = o->w * S;
    int gain[PT_MAX_FRAMES];
    y += o->y0;
    for (int k = 0; k < s->n; k++) gain[k] = iroot(s->gain[k] << 12);

    for (int tx = 0, w; tx < o->w; tx += w)
    {
        w = MIN(o->tile_w, o->w - tx);
        while (w & (w - 1)) w &= w - 1;                         /* 16, 32 or 64 */
        int x = o->x0 + tx, n = w / 2, limit = 0;
        int d[PT_MAX_FRAMES][2], ref[BLK][COLS];
        struct tile t;
        t.n = 0;
        t.stride = s->g.width;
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
            t.px[t.n] = (const uint8_t *) s->data[k] + (y + iy - s->first[k]) * t.stride + x + ix;
            t.sx[t.n] = d[k][0] - ix * PS_ONE;
            t.sy[t.n] = d[k][1] - iy * PS_ONE;
            t.gain[t.n] = gain[k];
            t.n++;
            if (t.n == 1)
            {
                block_sums(t.px[0], t.stride, w, 0, 0, ref);
                limit = 32 + contrast(t.px[0], t.stride, w) * 16 / 12;
            }
            else if (differs(ref, &t, t.n - 1, w, limit)) { t.n--; o->rejected++; }
        }

        /* First all filters, then line by line, which is better for the cache.
         * One sensor pixel further down and to the right, the Bayer pattern has green where
         * there was green, and blue instead of red. So there the filters are the same, just
         * moved, and only half of them have to be solved. */
        struct filter * raw = m->f, * green = raw + 16, * rb = green + 16;
        for (int i = 0; i < P * P; i++)
        {
            int Y = i / P, X = i % P, u = out_pos(2 * X, S), v = out_pos(2 * Y, S);
            int c = (cfa >> (((Y & 1) * 2 + (X & 1)) * 8)) & 0xFF;
            int from = i - S * P + (X < S ? S : -S), move = X < S ? t.stride - 1 : t.stride + 1;
            if (o->raw)
            {
                /* the output has its own Bayer pattern, so at 2x that's only true for green */
                if (Y >= S && (c == 1 || S == 1)) move_filter(raw + i, raw + from, move);
                else plan(m, &t, cfa, c, u, v, m->cov, raw + i);
            }
            if (planes)
            {
                if (Y >= S) move_filter(green + i, green + from, move);
                else plan(m, &t, cfa, 1, u, v, m->sharp, green + i);
            }
        }
        if (planes)
            for (int i = 0; i < S * S; i++)
            {
                int Y = i / S, X = i % S;
                plan(m, &t, cfa, 0, out_pos(4 * X + 1, S), out_pos(4 * Y + 1, S), m->cov, rb + i);
                if (S == 1) plan(m, &t, cfa, 2, out_pos(1, S), out_pos(1, S), m->cov, rb + 1);
                else move_filter(rb + 4 + (Y ^ 1) * 2 + (X ^ 1), rb + i, (Y ? -t.stride : t.stride) + (X ? -1 : 1));
            }

        line_func func_g = get_line_func(P, n), func_rb = get_line_func(S, n);
        for (int r = 0; r < PT_TILE_H; r += 2)
        {
            int off = r * t.stride;
            for (int Y = 0; Y < P; Y++)
            {
                int pos = (r * S + Y) * W + tx * S;
                if (o->raw) fir_row(raw + Y * P, P, off, n, o->raw + pos);
                if (o->green) fir_row(green + Y * P, P, off, n, o->green + pos);
            }
            if (o->green)
                for (int c = 0; c < 2; c++)
                    for (int Y = 0; Y < S; Y++)
                        fir_row(rb + (c * S + Y) * S, S, off, n, o->rb[c] + (r / 2 * S + Y) * (W / 2) + tx * S / 2);
            if (o->yuv)
            {
                /* a few lines at a time, so that nothing of this leaves the cache */
                const int row = PS_COLOR_ROW / 2;       /* pixels */
                uint16_t * g = (uint16_t *)(((uintptr_t) m->line + PS_COLOR_ROW - 1) & -PS_COLOR_ROW), * c = g + 4 * row;
                for (int Y = 0; Y < P; Y++) fir_line(func_g, green + Y * P, P, off, n, g + Y * row);
                for (int i = 0; i < 2 * S; i++) fir_line(func_rb, rb + i * S, S, off, n, c + (S == 2 ? (i & 1) * 2 + (i >> 1) : i) * row / 2);
                for (int Y = 0; Y < S; Y++)
                    ps_color_uyvy(o->color, g + Y * 2 * row, c + Y * row, n * S, o->yuv + ((r * S + Y * 2) * W + tx * S) / 2, W * 2);
            }
        }
    }
}
