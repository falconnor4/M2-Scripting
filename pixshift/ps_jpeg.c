/* pixshift: colour processing and baseline JPEG encoder. GPL v2 or later.
 * Setup uses a little floating point; everything per pixel is integer. */

#include "ps_jpeg.h"

#pragma GCC optimize ("O2")

#define ABS(a)    ((a) < 0 ? -(a) : (a))
#define MIN(a,b)  ((a) < (b) ? (a) : (b))
#define MAX(a,b)  ((a) > (b) ? (a) : (b))
#define COERCE(x,lo,hi) MAX(MIN((x),(hi)),(lo))

/* ----------------------------------------------------------------- colour */

static void get_matrix(const int32_t * r, float m[3][3])
{
    for (int i = 0; i < 9; i++) m[i / 3][i % 3] = (float) r[i * 2] / (float) r[i * 2 + 1];
}

void ps_wb_from_kelvin(const int32_t * matrix, int kelvin, int * gain_r, int * gain_b)
{
    /* chromaticity of the light source */
    float t = 1000.0f / (float) COERCE(kelvin, 2000, 12000), x, y;
    if (kelvin >= 4000)
    {
        /* CIE daylight locus */
        x = kelvin <= 7000 ? 0.244063f + t * (0.09911f + t * (2.9678f - t * 4.6070f))
                           : 0.237040f + t * (0.24748f + t * (1.9018f - t * 2.0064f));
        y = -3.0f * x * x + 2.870f * x - 0.275f;
    }
    else
    {
        /* black body, approximation by Kim et al. */
        x = 0.179910f + t * (0.8776956f - t * (0.2343589f + t * 0.2661239f));
        y = kelvin < 2222 ? -0.20219683f + x * (2.18555832f - x * (1.34811020f + x * 1.1063814f))
                          : -0.16748867f + x * (2.09137015f - x * (1.37418593f + x * 0.9549476f));
    }
    float m[3][3], w[3] = {x / y, 1.0f, (1.0f - x - y) / y}, c[3];
    get_matrix(matrix, m);
    for (int i = 0; i < 3; i++) c[i] = m[i][0] * w[0] + m[i][1] * w[1] + m[i][2] * w[2];
    *gain_r = (int)(c[1] / c[0] * 4096.0f);
    *gain_b = (int)(c[1] / c[2] * 4096.0f);
}

int ps_auto_kelvin(const int32_t * matrix, int r, int g, int b)
{
    float best = 1e9f;
    int best_k = 5200;
    if (r < 1 || g < 1 || b < 1) return best_k;
    for (int k = 2800; k <= 8000; k += 200)
    {
        int gr, gb;
        ps_wb_from_kelvin(matrix, k, &gr, &gb);
        float er = (float) r * (float) gr / 4096.0f / (float) g - 1.0f;
        float eb = (float) b * (float) gb / 4096.0f / (float) g - 1.0f;
        float e = er * er + eb * eb;
        if (e < best) { best = e; best_k = k; }
    }
    return best_k;
}

/* x^(1/n) by Newton's method, 0 < x <= 1; n = 2 or 3 */
static float root(float x, int n)
{
    float y = 1.0f;
    for (int i = 0; i < 16; i++)
        y = n == 2 ? 0.5f * (y + x / y) : (2.0f * y + x / (y * y)) * (1.0f / 3.0f);
    return y;
}

void ps_color_init(struct ps_color * c, const int32_t * matrix, int gain_r, int gain_b, int black, int white)
{
    static const float xyz_rgb[3][3] = {
        {0.4124564f, 0.3575761f, 0.1804375f},
        {0.2126729f, 0.7151522f, 0.0721750f},
        {0.0193339f, 0.1191920f, 0.9503041f},
    };
    float m[3][3], a[3][3];
    get_matrix(matrix, m);

    /* sRGB -> camera; rows are normalized, as white balance is done separately */
    for (int i = 0; i < 3; i++)
    {
        float sum = 0;
        for (int j = 0; j < 3; j++)
        {
            a[i][j] = m[i][0] * xyz_rgb[0][j] + m[i][1] * xyz_rgb[1][j] + m[i][2] * xyz_rgb[2][j];
            sum += a[i][j];
        }
        for (int j = 0; j < 3; j++) a[i][j] /= sum;
    }

    /* invert */
    float det = 0;
    for (int j = 0; j < 3; j++)
        det += a[0][j] * (a[1][(j+1)%3] * a[2][(j+2)%3] - a[1][(j+2)%3] * a[2][(j+1)%3]);
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            float v = a[(j+1)%3][(i+1)%3] * a[(j+2)%3][(i+2)%3] - a[(j+1)%3][(i+2)%3] * a[(j+2)%3][(i+1)%3];
            v = v / det * 4096.0f;
            c->m[i][j] = (int)(v + (v < 0 ? -0.5f : 0.5f));
        }
        c->m[i][i] += 4096 - c->m[i][0] - c->m[i][1] - c->m[i][2];      /* keep grey grey */
    }

    c->black = black;
    c->range = MAX(white - black, 1);
    float norm = 16383.0f / (float) c->range;
    c->wb[0] = (int)((float) gain_r * norm);
    c->wb[1] = (int)(4096.0f * norm);
    c->wb[2] = (int)((float) gain_b * norm);

    /* tone curve: brighter midtones, soft highlights, then sRGB gamma */
    for (int i = 0; i < 4096; i++)
    {
        float x = ((float) i + 0.5f) * (1.0f / 4096.0f);
        x = x * 2.0f * (1.0f + x * 0.5f) / (1.0f + x * 2.0f);
        float v;
        if (x < 0.0031308f) v = 12.92f * x;
        else
        {
            float r3 = root(x, 3);
            v = 1.055f * r3 * root(root(r3, 2), 2) - 0.055f;            /* x^(5/12) */
        }
        c->curve[i] = COERCE((int)(v * 255.0f + 0.5f), 0, 255);
    }
}

#define CURVE(v) (c->curve[(uint32_t)(v) > 16383 ? ((v) < 0 ? 0 : 4095) : (v) >> 2])

void ps_color_rows(const struct ps_color * c, const uint16_t * g0, const uint16_t * g1,
                   const uint16_t * r, const uint16_t * b, int width,
                   uint8_t * y0, uint8_t * y1, uint8_t * cb, uint8_t * cr)
{
    int black = c->black;
    int wr = c->wb[0], wg = c->wb[1], wb = c->wb[2];
    /* The sensor clips each colour at the same level, but gains differ, so
     * limit them all to the level where green clips; it keeps highlights white */
    for (int x = 0; x < width; x += 2)
    {
        int a[4] = {
            ((g0[x] - black) * wg) >> 12, ((g0[x+1] - black) * wg) >> 12,
            ((g1[x] - black) * wg) >> 12, ((g1[x+1] - black) * wg) >> 12,
        };
        int G = MIN((a[0] + a[1] + a[2] + a[3]) >> 2, 16383);
        int R = ((*r++ - black) * wr) >> 12;
        int B = ((*b++ - black) * wb) >> 12;
        R = MIN(R, 16383);
        B = MIN(B, 16383);

        int cR = (R * c->m[0][0] + G * c->m[0][1] + B * c->m[0][2]) >> 12;
        int cG = (R * c->m[1][0] + G * c->m[1][1] + B * c->m[1][2]) >> 12;
        int cB = (R * c->m[2][0] + G * c->m[2][1] + B * c->m[2][2]) >> 12;

        /* fine detail comes from green and is the same in all channels
         * (matrix rows add up to 1, so it can be added after the matrix) */
        uint8_t * out[2] = {y0 + x, y1 + x};
        for (int i = 0; i < 4; i++)
        {
            int d = a[i] - G;
            int Y = 77 * CURVE(cR + d) + 150 * CURVE(cG + d) + 29 * CURVE(cB + d);
            out[i >> 1][i & 1] = (Y + 128) >> 8;
        }

        int sR = CURVE(cR), sG = CURVE(cG), sB = CURVE(cB);
        int u = (-43 * sR -  85 * sG + 128 * sB + 128) >> 8;
        int v = (128 * sR - 107 * sG -  21 * sB + 128) >> 8;
        *cb++ = COERCE(u, -128, 127) + 128;
        *cr++ = COERCE(v, -128, 127) + 128;
    }
}

/* The same for levels stored as square roots (pt_encode, times 64). Colour is only
 * computed for each block of 2x2 pixels; detail within it comes from green, through
 * the tone curve. Square root and gamma are nearly the same, so it's almost linear.
 * range: levels covered by codes, including the offset */
void ps_color_init_codes(struct ps_color * c, int offset, int range)
{
    for (int i = 0; i < 3; i++)
    {
        /* code 255 * 64, squared, is 16256 << 14 */
        c->sq[i] = (int)((float) c->wb[i] * (float) range / 16256.0f + 0.5f);       /* Q12 */
        c->sub[i] = (offset * c->wb[i]) >> 12;
        c->sq[i] = MIN(c->sq[i], 32767);
        c->k[5 + i] = (c->m[i][0] & 0xFFFF) | (uint32_t) c->m[i][2] << 16;
    }
    c->k[0] = c->sq[1];
    c->k[1] = c->sq[0] | c->sq[2] << 16;
    c->k[2] = -c->sub[1] * 1024; c->k[3] = -c->sub[0] * 1024; c->k[4] = -c->sub[2] * 1024;
    c->k[8] = 77 | 150 << 16;
    c->k[9] = 29 | 144 << 16;
    for (int i = 0; i < 2048; i++)
    {
        int v = i * 8 + 4, l = ((((v * v) >> 14) * c->sq[1]) >> 12) - c->sub[1];
        c->tone[i] = c->curve[COERCE(l, 0, 16383) >> 2];
    }
}

void ps_color_codes(const struct ps_color * c, const uint16_t * g0, const uint16_t * g1,
                    const uint16_t * r, const uint16_t * b, int width,
                    uint8_t * y0, uint8_t * y1, uint8_t * cb, uint8_t * cr)
{
    const uint8_t * tone = c->tone;
    while (width > 0)
    {
        /* in short pieces, so that everything stays in the cache */
        int16_t base[64], * p = base;
        int n = MIN(width, 128);
        width -= n;

        /* writes that miss the cache are slow, unless the line has been read before */
        for (int i = 0; i < n; i += 32)
        {
            (void) *(volatile uint8_t *)(y0 + i); (void) *(volatile uint8_t *)(y1 + i);
            (void) *(volatile uint8_t *)(cb + i / 2); (void) *(volatile uint8_t *)(cr + i / 2);
        }

        /* first colour ... */
        const uint16_t * q0 = g0, * q1 = g1, * end = g0 + n;
        do
        {
            uint32_t g = (q0[0] + q0[1] + q1[0] + q1[1]) >> 2, x;
            q0 += 2; q1 += 2;

            /* linear; all limited to where green clips, to keep highlights white */
            int G = (((g * g) >> 14) * c->sq[1] >> 12) - c->sub[1];
            x = *r++;
            int R = (((x * x) >> 14) * c->sq[0] >> 12) - c->sub[0];
            x = *b++;
            int B = (((x * x) >> 14) * c->sq[2] >> 12) - c->sub[2];
            G = MIN(G, 16383);
            R = MIN(R, 16383) - G;
            B = MIN(B, 16383) - G;

            /* matrix rows add up to 1 */
            int cR = G + ((R * c->m[0][0] + B * c->m[0][2]) >> 12);
            int cG = G + ((R * c->m[1][0] + B * c->m[1][2]) >> 12);
            int cB = G + ((R * c->m[2][0] + B * c->m[2][2]) >> 12);
            if ((uint32_t)(cR | cG | cB) > 16383)
            {
                cR = COERCE(cR, 0, 16383);
                cG = COERCE(cG, 0, 16383);
                cB = COERCE(cB, 0, 16383);
            }
            cR = c->curve[cR >> 2]; cG = c->curve[cG >> 2]; cB = c->curve[cB >> 2];

            int Y = 77 * cR + 150 * cG + 29 * cB + 128;         /* Q8 */
            *p++ = (Y >> 8) - tone[g >> 3];
            int u = (((cB << 8) - Y) * 144 + (128 << 16) + 50000) >> 16;
            int v = (((cR << 8) - Y) * 183 + (128 << 16) + 56000) >> 16;
            *cb++ = MIN(u, 255);
            *cr++ = MIN(v, 255);
        }
        while (q0 != end);

        /* ... then detail */
        for (int i = 0; i < 2; i++)
        {
            const uint16_t * q = i ? g1 : g0;
            uint8_t * y = i ? y1 : y0, * stop = y + n;
            p = base;
            do
            {
                int d = *p++, s = d + tone[q[0] >> 3], t = d + tone[q[1] >> 3];
                q += 2;
                if ((uint32_t)(s | t) > 255) { s = COERCE(s, 0, 255); t = COERCE(t, 0, 255); }
                y[0] = s; y[1] = t;
                y += 2;
            }
            while (y != stop);
        }
        g0 += n; g1 += n; y0 += n; y1 += n;
    }
}

typedef char check_color[__builtin_offsetof(struct ps_color, tone) - __builtin_offsetof(struct ps_color, k) == 40 ? 1 : -1];

#if defined(__arm__) && !defined(__thumb__)
/* About 90 instructions for 4 pixels; the compiler needs 130. See below for what it does.
 * r0: green, r1: red and blue, r2: dst, r3: stride, r4: tone (constants before it), r5: curve; [sp]: end */
__attribute__((naked, noinline)) static void color_loop(const uint16_t * g, const uint16_t * rb, uint32_t * dst, int stride,
                                                        const uint8_t * tone, const uint8_t * curve, const uint16_t * end)
{
    asm("push   {r4-r11, lr}\n"
        "ldr    r4, [sp, #36]\n"
        "ldr    r5, [sp, #40]\n"
        "ldr    r6, [sp, #44]\n"
        "push   {r6}\n"
        "1:\n"
        "ldr    r6, [r0]\n"
        "ldr    r7, [r0, #256]\n"
        "ldrh   r8, [r1, #128]\n"               /* blue */
        "ldrh   r9, [r1], #2\n"                 /* red */
        "add    r6, r6, r7\n"
        "add    r6, r6, r6, lsl #16\n"
        "mov    r6, r6, lsr #18\n"              /* green, average of 4 */
        "ldrb   r10, [r4, r6, lsr #3]\n"
        "ldr    r11, [r4, #-40]\n"
        "smulbb r6, r6, r6\n"
        "ldr    r12, [r4, #-32]\n"
        "smulbb r9, r9, r9\n"
        "smlawb r6, r6, r11, r12\n"
        "ldr    r11, [r4, #-36]\n"
        "ldr    r12, [r4, #-28]\n"
        "smulbb r8, r8, r8\n"
        "ldr    r14, [r4, #-24]\n"
        "smlawb r9, r9, r11, r12\n"
        "cmp    r6, #0xFF0000\n"
        "smlawt r8, r8, r11, r14\n"
        "movge  r6, #0xFF0000\n"
        "cmp    r9, #0xFF0000\n"
        "ldr    r11, [r4, #-20]\n"
        "movge  r9, #0xFF0000\n"
        "cmp    r8, #0xFF0000\n"
        "ldr    r12, [r4, #-16]\n"
        "movge  r8, #0xFF0000\n"
        "sub    r9, r9, r6\n"
        "sub    r8, r8, r6\n"
        "smulwb r7, r9, r11\n"
        "ldr    r14, [r4, #-12]\n"
        "smlawt r7, r8, r11, r7\n"
        "smulwb r11, r9, r12\n"
        "mov    r6, r6, asr #10\n"
        "smlawt r11, r8, r12, r11\n"
        "smulwb r12, r9, r14\n"
        "add    r7, r6, r7, asr #6\n"           /* red */
        "smlawt r12, r8, r14, r12\n"
        "add    r11, r6, r11, asr #6\n"         /* green */
        "orr    r14, r7, r11\n"
        "add    r12, r6, r12, asr #6\n"         /* blue */
        "orr    r14, r14, r12\n"
        "movs   r14, r14, lsr #14\n"
        "bne    3f\n"
        "2:\n"
        "ldrb   r7, [r5, r7, lsr #2]\n"
        "ldrb   r11, [r5, r11, lsr #2]\n"
        "ldr    r14, [r4, #-8]\n"
        "ldrb   r12, [r5, r12, lsr #2]\n"
        "smulbb r6, r7, r14\n"
        "ldr    r8, [r4, #-4]\n"
        "smlabt r6, r11, r14, r6\n"
        "mov    r14, #182\n"
        "smlabb r6, r12, r8, r6\n"
        "ldr    r9, [r0, #256]\n"
        "add    r6, r6, #128\n"
        "rsb    r10, r10, r6, lsr #8\n"         /* what to add to green */
        "sub    r6, r6, #324\n"
        "rsb    r12, r6, r12, lsl #8\n"
        "rsb    r7, r6, r7, lsl #8\n"
        "smulwt r12, r12, r8\n"
        "ldr    r8, [r0], #4\n"
        "smulwb r7, r7, r14\n"
        "add    r10, r10, #256\n"
        "and    r12, r12, #255\n"
        "add    r10, r10, r10, lsl #16\n"
        "and    r7, r7, #255\n"
        "sub    r12, r12, #0x10000\n"
        "add    r12, r12, r7, lsl #16\n"        /* U, V */
        "mov    r7, r8, lsl #16\n"
        "ldrb   r8, [r4, r8, lsr #19]\n"
        "mov    r11, r9, lsl #16\n"
        "ldrb   r7, [r4, r7, lsr #19]\n"
        "ldrb   r9, [r4, r9, lsr #19]\n"
        "ldrb   r11, [r4, r11, lsr #19]\n"
        "add    r8, r10, r8, lsl #16\n"
        "add    r8, r8, r7\n"                   /* 256 + Y, two of them */
        "add    r9, r10, r9, lsl #16\n"
        "add    r9, r9, r11\n"
        "and    r7, r8, r9\n"
        "tst    r7, #0x100\n"
        "tstne  r7, #0x1000000\n"
        "beq    4f\n"
        "5:\n"
        "ldr    r7, [sp]\n"
        "add    r9, r12, r9, lsl #8\n"
        "add    r8, r12, r8, lsl #8\n"
        "cmp    r0, r7\n"
        "str    r9, [r2, r3]\n"
        "str    r8, [r2], #4\n"
        "bne    1b\n"
        "add    sp, sp, #4\n"
        "pop    {r4-r11, pc}\n"

        "3:\n"                                  /* colours out of range */
        "bic    r7, r7, r7, asr #31\n"
        "bic    r11, r11, r11, asr #31\n"
        "bic    r12, r12, r12, asr #31\n"
        "cmp    r7, #0x4000\n"
        "movge  r7, #0x3FC0\n"
        "cmp    r11, #0x4000\n"
        "movge  r11, #0x3FC0\n"
        "cmp    r12, #0x4000\n"
        "movge  r12, #0x3FC0\n"
        "b      2b\n"

        "4:\n"                                  /* brightness out of range */
        ".macro limit reg, pos\n"
        "mov    r7, \\reg, lsl #22 - \\pos\n"
        "mov    r7, r7, lsr #22\n"
        "bic    \\reg, \\reg, r7, lsl #\\pos\n"
        "cmp    r7, #256\n"
        "movlt  r7, #256\n"
        "cmp    r7, #512\n"
        "movge  r7, #508\n"
        "orrge  r7, r7, #3\n"
        "orr    \\reg, \\reg, r7, lsl #\\pos\n"
        ".endm\n"
        "limit  r8, 0\n"
        "limit  r8, 16\n"
        "limit  r9, 0\n"
        "limit  r9, 16\n"
        ".purgem limit\n"
        "b      5b\n");
}
#else
#define MULW(a, b) ((int)(((int64_t)(a) * (int16_t)(b)) >> 16))
static void color_loop(const uint16_t * g, const uint16_t * rb, uint32_t * dst, int stride,
                       const uint8_t * tone, const uint8_t * curve, const uint16_t * end)
{
    const int row = PS_COLOR_ROW / 2;
    const int32_t * k = (const int32_t *) tone - 10;
    for (; g < end; g += 2, rb++, dst++)
    {
        int a = (g[0] + g[1] + g[row] + g[row + 1]) >> 2, base = tone[a >> 3];

        /* linear, Q10; all limited to where green clips, to keep highlights white */
        int G = MULW(a * a, k[0]) + k[2];
        int R = MULW(rb[0] * rb[0], k[1]) + k[3];
        int B = MULW(rb[row / 2] * rb[row / 2], k[1] >> 16) + k[4];
        G = MIN(G, 0xFF0000); R = MIN(R, 0xFF0000) - G; B = MIN(B, 0xFF0000) - G;
        G >>= 10;

        /* matrix rows add up to 1 */
        int c[3];
        for (int i = 0; i < 3; i++)
        {
            int v = G + ((MULW(R, k[5 + i]) + MULW(B, k[5 + i] >> 16)) >> 6);
            c[i] = curve[(v < 0 ? 0 : v > 16383 ? 0x3FC0 : v) >> 2];
        }
        int Y = 77 * c[0] + 150 * c[1] + 29 * c[2] + 128;       /* Q8 */
        base = (Y >> 8) - base;
        Y -= 324;                                               /* rounding */
        uint32_t uv = (MULW((c[2] << 8) - Y, 144) & 255) | (MULW((c[0] << 8) - Y, 182) & 255) << 16;

        /* detail comes from green, through the tone curve */
        for (int i = 0; i < 2; i++)
        {
            int y0 = base + tone[g[i * row] >> 3], y1 = base + tone[g[i * row + 1] >> 3];
            dst[i * stride / 4] = uv | COERCE(y0, 0, 255) << 8 | (uint32_t) COERCE(y1, 0, 255) << 24;
        }
    }
}
#endif

void ps_color_uyvy(const struct ps_color * c, const uint16_t * g, const uint16_t * rb, int n, uint32_t * dst, int stride)
{
    color_loop(g, rb, dst, stride, c->tone, c->curve, g + n * 2);
}

/* ------------------------------------------------------------------- JPEG */

static const uint8_t zigzag[64] = {
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

/* tables from ITU T.81, Annex K */
static const uint8_t std_q[2][64] = {{
    16, 11, 10, 16,  24,  40,  51,  61, 12, 12, 14, 19,  26,  58,  60,  55,
    14, 13, 16, 24,  40,  57,  69,  56, 14, 17, 22, 29,  51,  87,  80,  62,
    18, 22, 37, 56,  68, 109, 103,  77, 24, 35, 55, 64,  81, 104, 113,  92,
    49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103,  99,
}, {
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
}};

static const uint8_t dc_bits[2][16] = {
    {0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0},
    {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0},
};
static const uint8_t dc_vals[12] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
static const uint8_t ac_bits[2][16] = {
    {0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d},
    {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77},
};
static const uint8_t ac_vals[2][162] = {{
    0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,0x41,0x06,0x13,0x51,0x61,0x07,
    0x22,0x71,0x14,0x32,0x81,0x91,0xa1,0x08,0x23,0x42,0xb1,0xc1,0x15,0x52,0xd1,0xf0,
    0x24,0x33,0x62,0x72,0x82,0x09,0x0a,0x16,0x17,0x18,0x19,0x1a,0x25,0x26,0x27,0x28,
    0x29,0x2a,0x34,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,0x49,
    0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,0x69,
    0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x83,0x84,0x85,0x86,0x87,0x88,0x89,
    0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,0xa6,0xa7,
    0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,0xc4,0xc5,
    0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,0xe1,0xe2,
    0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf1,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
    0xf9,0xfa,
}, {
    0x00,0x01,0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,
    0x13,0x22,0x32,0x81,0x08,0x14,0x42,0x91,0xa1,0xb1,0xc1,0x09,0x23,0x33,0x52,0xf0,
    0x15,0x62,0x72,0xd1,0x0a,0x16,0x24,0x34,0xe1,0x25,0xf1,0x17,0x18,0x19,0x1a,0x26,
    0x27,0x28,0x29,0x2a,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,
    0x49,0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,
    0x69,0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x82,0x83,0x84,0x85,0x86,0x87,
    0x88,0x89,0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,
    0xa6,0xa7,0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,
    0xc4,0xc5,0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,
    0xe2,0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
    0xf9,0xfa,
}};

static void put_byte(struct ps_jpeg * j, int v) { *j->out++ = v; }
static void put_word(struct ps_jpeg * j, int v) { put_byte(j, v >> 8); put_byte(j, v); }

static void put_huff(struct ps_jpeg * j, int ac, int ch)
{
    const uint8_t * bits = ac ? ac_bits[ch] : dc_bits[ch];
    const uint8_t * vals = ac ? ac_vals[ch] : dc_vals;
    int n = ac ? 162 : 12;
    put_word(j, 0xFFC4);
    put_word(j, 19 + n);
    put_byte(j, ac << 4 | ch);
    for (int i = 0; i < 16; i++) put_byte(j, bits[i]);
    for (int i = 0; i < n; i++) put_byte(j, vals[i]);

    int code = 0, k = 0;
    for (int len = 1; len <= 16; len++, code <<= 1)
        for (int i = 0; i < bits[len-1]; i++, k++)
        {
            /* code, followed by room for the extra bits; and total length */
            int extra = vals[k] & 15;
            j->huff[ac][ch][vals[k]] = (uint32_t) code++ << (extra + 5) | (len + extra);
        }
}

static void put_start(struct ps_jpeg * j)
{
    static const uint8_t jfif[] = {0xFF,0xD8, 0xFF,0xE0,0,16,'J','F','I','F',0,1,1,1,0,240,0,240,0,0};
    for (unsigned i = 0; i < sizeof(jfif); i++) put_byte(j, jfif[i]);

    if (j->orientation)
    {
        /* smallest possible Exif block: only this tag */
        static const uint8_t exif[] = {0xFF,0xE1,0,34, 'E','x','i','f',0,0, 'M','M',0,42,0,0,0,8, 0,1, 0x01,0x12,0,3,0,0,0,1,0};
        for (unsigned i = 0; i < sizeof(exif); i++) put_byte(j, exif[i]);
        put_byte(j, j->orientation);
        for (int i = 0; i < 6; i++) put_byte(j, 0);
    }
}

void ps_jpeg_begin(struct ps_jpeg * j, int width, int height, int quality)
{
    put_start(j);
    int scale = quality < 50 ? 5000 / MAX(quality, 1) : 200 - MIN(quality, 100) * 2;
    for (int t = 0; t < 2; t++)
    {
        put_word(j, 0xFFDB); put_word(j, 67); put_byte(j, t);
        for (int i = 0; i < 64; i++)
        {
            int q = COERCE((std_q[t][i] * scale + 50) / 100, 1, 255);
            j->q[t][i] = q;
        }
        for (int i = 0; i < 64; i++)
        {
            /* the DCT leaves out these factors, and its input is doubled */
            static const float aan[8] = {1.0f, 1.387039845f, 1.306562965f, 1.175875602f, 1.0f, 0.785694958f, 0.541196100f, 0.275899379f};
            int k = zigzag[i];
            put_byte(j, j->q[t][k]);
            j->zz[t][i].pos = ((k & 7) << 3 | k >> 3) * 2;      /* rows and columns are swapped */
            j->zz[t][i].rq = (int)(1048576.0f / ((float) j->q[t][k] * 16.0f * aan[k & 7] * aan[k >> 3]) + 0.5f);
        }
        j->zz[t][64].pos = 128;                                 /* end marker, see encode_block */
        j->zz[t][64].rq = 16384;
    }

    put_word(j, 0xFFC0); put_word(j, 17); put_byte(j, 8);
    put_word(j, height); put_word(j, width);
    static const uint8_t comp[] = {3, 1,0x22,0, 2,0x11,1, 3,0x11,1};
    for (unsigned i = 0; i < sizeof(comp); i++) put_byte(j, comp[i]);

    for (int ch = 0; ch < 2; ch++) { put_huff(j, 0, ch); put_huff(j, 1, ch); }

    static const uint8_t sos[] = {0xFF,0xDA,0,12, 3, 1,0x00, 2,0x11, 3,0x11, 0,63,0};
    for (unsigned i = 0; i < sizeof(sos); i++) put_byte(j, sos[i]);

    j->bits = 0; j->nbits = 32;
    j->dc[0] = j->dc[1] = j->dc[2] = 0;
}

/* nbits: how many are free */
static inline __attribute__((always_inline)) void put_bits(struct ps_jpeg * j, uint32_t v, int n)
{
    int left = j->nbits - n;
    if (left > 0) { j->bits |= v << left; j->nbits = left; return; }

    uint32_t w = j->bits | v >> -left;
    j->nbits = left + 32;
    j->bits = left ? v << (left + 32) : 0;
    uint8_t * out = j->out;
    if ((w & 0x80808080) & ((w & 0x7F7F7F7F) + 0x01010101))     /* any 0xFF? */
    {
        for (int s = 24; s >= 0; s -= 8)
        {
            uint8_t b = w >> s;
            *out++ = b;
            if (b == 0xFF) *out++ = 0;
        }
    }
    else
    {
        out[0] = w >> 24; out[1] = w >> 16; out[2] = w >> 8; out[3] = w;
        out += 4;
    }
    j->out = out;
}

/* Two columns at once: v = high * 65536 + low, both signed. Sums and differences
 * just work. Only for multiplications they have to be separated, and there, high
 * may be 1 too low, because of the sign of the other one; that hardly matters. */
typedef uint32_t pair;
#define PAIR(h, l) (((uint32_t)((h) >> 14) << 16) + (uint32_t)((l) >> 14))

/* half of a word * half of another one: b = bottom, t = top */
#if defined(__arm__)
#define SMUL(x, y) static inline __attribute__((always_inline)) int32_t mul_##x##y(pair a, uint32_t c) { int32_t r; asm("smul" #x #y " %0, %1, %2" : "=r"(r) : "r"(a), "r"(c)); return r; }
#else
#define PS_HALF_b(v) ((int16_t)(v))
#define PS_HALF_t(v) ((int32_t)(v) >> 16)
#define SMUL(x, y) static inline int32_t mul_##x##y(pair a, uint32_t c) { return PS_HALF_##x(a) * PS_HALF_##y(c); }
#endif
SMUL(b, b) SMUL(b, t) SMUL(t, b) SMUL(t, t)

#define C(x)      ((uint32_t)((x) * 16384.0 + 0.5))
#define C01       (C(0.707106781) | C(0.541196100) << 16)
#define C23       (C(1.306562965) | C(0.382683433) << 16)

/* Arai, Agui, Nakajima; s = distance between rows; o = distance in output */
static inline __attribute__((always_inline)) void dct_1d(const pair * d, int s, pair * q, int o)
{
    pair a, b, t0, t1, t2, t3, t4, t5, t6, t7;
    a = d[0];   b = d[7*s]; t0 = a + b; t7 = a - b;
    a = d[s];   b = d[6*s]; t1 = a + b; t6 = a - b;
    a = d[2*s]; b = d[5*s]; t2 = a + b; t5 = a - b;
    a = d[3*s]; b = d[4*s]; t3 = a + b; t4 = a - b;

    a = t0 + t3; t3 = t0 - t3;
    b = t1 + t2; t2 = t1 - t2;
    q[0]   = a + b;
    q[4*o] = a - b;
    t2 += t3;
    t2 = PAIR(mul_tb(t2, C01), mul_bb(t2, C01));
    q[2*o] = t3 + t2;
    q[6*o] = t3 - t2;

    t4 += t5; t5 += t6; t6 += t7;
    int l = mul_bt(t4, C01), h = mul_tt(t4, C01), m = mul_bb(t6, C23), n = mul_tb(t6, C23);
    t4 -= t6;                           /* smaller than 2^15, see tests/test_jpeg.py */
    int x = mul_bt(t4, C23), y = mul_tt(t4, C23);
    l += x; m += x; h += y; n += y;
    t4 = PAIR(h, l);
    t6 = PAIR(n, m);
    t5 = PAIR(mul_tb(t5, C01), mul_bb(t5, C01));
    a = t7 + t5; b = t7 - t5;
    q[5*o] = b + t4;
    q[3*o] = b - t4;
    q[o]   = a + t6;
    q[7*o] = a - t6;
}

/* 8x8 pixels, aligned; output: two values per word, columns and rows swapped */
static __attribute__((noinline)) void dct(const uint8_t * src, int pitch, pair * out)
{
    pair d[32], * p = d;
    const uint32_t mask = 0x01FE01FE;
    for (int y = 0; y < 8; y++, src += pitch)
        for (int x = 0; x < 2; x++)
        {
            uint32_t v = ((const uint32_t *) src)[x];
            *p++ = v << 1 & mask;       /* pixels 0 and 2, doubled */
            *p++ = v >> 7 & mask;       /* 1 and 3 */
        }
    for (int i = 0; i < 4; i++) dct_1d(d + i, 4, d + i, 4);

    /* swap rows and columns; the words are columns 0+2, 1+3, 4+6, 5+7 */
    pair t[32];
    const pair * q = d;
    for (p = t; p < t + 4; p++, q += 8)
        for (int x = 0; x < 4; x++)
        {
            pair a = q[x], b = q[x + 4], * r = p + (x + (x & 2)) * 4;
            r[0] = (a & 0xFFFF) | b << 16;
            r[8] = a >> 16 | (b & 0xFFFF0000);
        }
    for (int i = 0; i < 4; i++) dct_1d(t + i, 4, out + i, 4);
}

static void encode_block(struct ps_jpeg * j, const uint8_t * src, int pitch, int comp)
{
    uint32_t block[33];
    int t = comp > 0;
    dct(src, pitch, block);
    block[0] -= 128 * 2 * 64;           /* pixels are 0 ... 255 */
    block[32] = 16384;                  /* never 0, see below */

    const char * d = (const char *) block;
    const struct ps_zz * z = j->zz[t], * last = z, * end = z + 64;
    const uint32_t * dc = j->huff[0][t], * ac = j->huff[1][t];

    int v = (*(const int16_t *) d * z->rq + (1 << 19)) >> 20, diff = v - j->dc[comp];
    j->dc[comp] = v;
    int n = diff ? 32 - __builtin_clz(ABS(diff)) : 0;
    uint32_t h = dc[n];
    put_bits(j, h >> 5 | (((diff >> 31) + diff) & ((1 << n) - 1)), h & 31);

    for (;;)
    {
        /* most of them are 0; the last one isn't */
        do { z++; v = (*(const int16_t *)(d + z->pos) * z->rq + (1 << 19)) >> 20; } while (!v);
        if (z == end) break;
        int run = z - last - 1;
        last = z;
        for (; run > 15; run -= 16) put_bits(j, ac[0xF0] >> 5, ac[0xF0] & 31);
        n = 32 - __builtin_clz(ABS(v));
        h = ac[run << 4 | n];
        put_bits(j, h >> 5 | (((v >> 31) + v) & ((1 << n) - 1)), h & 31);
    }
    if (last != end - 1) put_bits(j, ac[0] >> 5, ac[0] & 31);
}

void ps_jpeg_mcu(struct ps_jpeg * j, const uint8_t * y, const uint8_t * cb, const uint8_t * cr, int width)
{
    encode_block(j, y, width, 0);
    encode_block(j, y + 8, width, 0);
    encode_block(j, y + 8 * width, width, 0);
    encode_block(j, y + 8 * width + 8, width, 0);
    encode_block(j, cb, width / 2, 1);
    encode_block(j, cr, width / 2, 2);
}

void ps_jpeg_end(struct ps_jpeg * j)
{
    /* fill up with ones */
    uint32_t w = j->bits;
    if (j->nbits < 32) w |= (1u << j->nbits) - 1;
    for (; j->nbits < 32; w <<= 8, j->nbits += 8)
    {
        put_byte(j, w >> 24);
        if (w >> 24 == 0xFF) put_byte(j, 0);
    }
    put_word(j, 0xFFD9);
}

/* ------------------------------------------------------------------ bands */

int ps_jpeg_find_data(const uint8_t * p, int size, int width, int height, int * start, int * end)
{
    int i = 2, sof = 0;
    if (size < 64 || p[0] != 0xFF || p[1] != 0xD8) return 0;
    for (;;)
    {
        if (i + 20 > size || i > PS_JPEG_HEADER_MAX - 64 || p[i] != 0xFF) return 0;
        int m = p[i + 1], len = p[i + 2] << 8 | p[i + 3];
        if (m == 0xC0)
        {
            const uint8_t * s = p + i + 4;
            if (len != 17 || s[0] != 8 || (s[1] << 8 | s[2]) != height || (s[3] << 8 | s[4]) != width) return 0;
            if (s[5] != 3 || s[7] != 0x21 || s[10] != 0x11 || s[13] != 0x11) return 0;
            sof = 1;
        }
        i += 2 + len;
        if (m == 0xDA) break;
    }
    *start = i;

    /* there may be something after the end */
    for (int e = size - 2; sof && e > i && e > size - 256; e--)
        if (p[e] == 0xFF && p[e + 1] == 0xD9) { *end = e; return 1; }
    return 0;
}

int ps_jpeg_join_header(const uint8_t * p, int start, int width, int height, int band_height, int orientation, uint8_t * out)
{
    struct ps_jpeg j;
    j.out = out;
    j.orientation = orientation;
    put_start(&j);
    for (int i = 2, len; i < start; i += len)
    {
        int m = p[i + 1];
        len = 2 + (p[i + 2] << 8 | p[i + 3]);
        if (m >= 0xE0) continue;                /* we have our own */
        if (m == 0xDA)
        {
            put_word(&j, 0xFFDD); put_word(&j, 4);
            put_word(&j, (width / 16) * (band_height / 8));
        }
        uint8_t * q = j.out;
        for (int k = 0; k < len; k++) put_byte(&j, p[i + k]);
        if (m == 0xC0) { q[5] = height >> 8; q[6] = height; }
    }
    return j.out - out;
}

void ps_jpeg_uyvy(const uint8_t * y, const uint8_t * cb, const uint8_t * cr, int width, uint32_t * dst)
{
    const uint16_t * p = (const uint16_t *) y;
    for (int n = width / 2; n > 0; n--)
    {
        uint32_t v = *p++;
        *dst++ = (*cb++ | (v & 0xFF) << 8 | *cr++ << 16 | (v & 0xFF00) << 16) ^ 0x00800080;
    }
}
