/* pixshift: colour processing and baseline JPEG encoder. GPL v2 or later.
 * Setup uses a little floating point; everything per pixel is integer. */

#include "ps_jpeg.h"

#pragma GCC optimize ("O2")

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
                   int8_t * y0, int8_t * y1, int8_t * cb, int8_t * cr)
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
        int8_t * out[2] = {y0 + x, y1 + x};
        for (int i = 0; i < 4; i++)
        {
            int d = a[i] - G;
            int Y = 77 * CURVE(cR + d) + 150 * CURVE(cG + d) + 29 * CURVE(cB + d);
            out[i >> 1][i & 1] = ((Y + 128) >> 8) - 128;
        }

        int sR = CURVE(cR), sG = CURVE(cG), sB = CURVE(cB);
        int u = (-43 * sR -  85 * sG + 128 * sB + 128) >> 8;
        int v = (128 * sR - 107 * sG -  21 * sB + 128) >> 8;
        *cb++ = COERCE(u, -128, 127);
        *cr++ = COERCE(v, -128, 127);
    }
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
            j->code[ac][ch][vals[k]] = code++;
            j->size[ac][ch][vals[k]] = len;
        }
}

void ps_jpeg_begin(struct ps_jpeg * j, int width, int height, int quality)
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

    int scale = quality < 50 ? 5000 / MAX(quality, 1) : 200 - MIN(quality, 100) * 2;
    for (int t = 0; t < 2; t++)
    {
        put_word(j, 0xFFDB); put_word(j, 67); put_byte(j, t);
        for (int i = 0; i < 64; i++)
        {
            int q = COERCE((std_q[t][i] * scale + 50) / 100, 1, 255);
            j->q[t][i] = q;
            j->rq[t][i] = (65536 + q * 4) / (q * 8);    /* DCT output is scaled by 8 */
        }
        for (int i = 0; i < 64; i++) put_byte(j, j->q[t][zigzag[i]]);
    }

    put_word(j, 0xFFC0); put_word(j, 17); put_byte(j, 8);
    put_word(j, height); put_word(j, width);
    static const uint8_t comp[] = {3, 1,0x22,0, 2,0x11,1, 3,0x11,1};
    for (unsigned i = 0; i < sizeof(comp); i++) put_byte(j, comp[i]);

    for (int ch = 0; ch < 2; ch++) { put_huff(j, 0, ch); put_huff(j, 1, ch); }

    static const uint8_t sos[] = {0xFF,0xDA,0,12, 3, 1,0x00, 2,0x11, 3,0x11, 0,63,0};
    for (unsigned i = 0; i < sizeof(sos); i++) put_byte(j, sos[i]);

    j->bits = 0; j->nbits = 0;
    j->dc[0] = j->dc[1] = j->dc[2] = 0;
}

static inline void put_bits(struct ps_jpeg * j, uint32_t v, int n)
{
    j->bits = (j->bits << n) | v;       /* at most 7 + 16 bits pending */
    j->nbits += n;
    while (j->nbits >= 8)
    {
        uint8_t b = j->bits >> (j->nbits - 8);
        *j->out++ = b;
        if (b == 0xFF) *j->out++ = 0;
        j->nbits -= 8;
    }
}

/* One 1-D pass of the DCT (Loeffler, Ligtenberg, Moschytz), 13-bit constants */
#define C(x) ((int)((x) * 8192.0 + 0.5))
static void dct_1d(int16_t * d, int s, int up, int down)
{
    int a0 = d[0] + d[7*s], a7 = d[0] - d[7*s];
    int a1 = d[s] + d[6*s], a6 = d[s] - d[6*s];
    int a2 = d[2*s] + d[5*s], a5 = d[2*s] - d[5*s];
    int a3 = d[3*s] + d[4*s], a4 = d[3*s] - d[4*s];
    int r = 1 << (down - 1);

    int b0 = a0 + a3, b3 = a0 - a3, b1 = a1 + a2, b2 = a1 - a2;
    if (up)
    {
        d[0]   = (b0 + b1) * 4;
        d[4*s] = (b0 - b1) * 4;
    }
    else
    {
        d[0]   = (b0 + b1 + 2) >> 2;
        d[4*s] = (b0 - b1 + 2) >> 2;
    }
    int z = (b2 + b3) * C(0.541196100);
    d[2*s] = (z + b3 * C(0.765366865) + r) >> down;
    d[6*s] = (z - b2 * C(1.847759065) + r) >> down;

    int z1 = (a4 + a7) * -C(0.899976223), z2 = (a5 + a6) * -C(2.562915447);
    int z3 = a4 + a6, z4 = a5 + a7;
    int z5 = (z3 + z4) * C(1.175875602);
    z3 = z3 * -C(1.961570560) + z5;
    z4 = z4 * -C(0.390180644) + z5;
    d[7*s] = (a4 * C(0.298631336) + z1 + z3 + r) >> down;
    d[5*s] = (a5 * C(2.053119869) + z2 + z4 + r) >> down;
    d[3*s] = (a6 * C(3.072711026) + z2 + z3 + r) >> down;
    d[s]   = (a7 * C(1.501321110) + z1 + z4 + r) >> down;
}

static inline int bit_length(int v) { return v ? 32 - __builtin_clz(v) : 0; }

static void encode_block(struct ps_jpeg * j, int16_t * d, int comp)
{
    int t = comp > 0;
    for (int i = 0; i < 8; i++) dct_1d(d + i * 8, 1, 1, 11);
    for (int i = 0; i < 8; i++) dct_1d(d + i, 8, 0, 15);

    int run = 0;
    for (int i = 0; i < 64; i++)
    {
        int k = zigzag[i];
        int v = d[k];
        int a = ((v < 0 ? -v : v) * j->rq[t][k] + 32768) >> 16;
        if (i == 0)
        {
            v = v < 0 ? -a : a;
            int diff = v - j->dc[comp];
            j->dc[comp] = v;
            int n = bit_length(diff < 0 ? -diff : diff);
            put_bits(j, j->code[0][t][n], j->size[0][t][n]);
            if (n) put_bits(j, (diff < 0 ? diff - 1 : diff) & ((1 << n) - 1), n);
            continue;
        }
        if (!a) { run++; continue; }
        for (; run > 15; run -= 16) put_bits(j, j->code[1][t][0xF0], j->size[1][t][0xF0]);
        a = MIN(a, 1023);
        int n = bit_length(a);
        int sym = run << 4 | n;
        put_bits(j, j->code[1][t][sym], j->size[1][t][sym]);
        put_bits(j, (v < 0 ? ~a : a) & ((1 << n) - 1), n);
        run = 0;
    }
    if (run) put_bits(j, j->code[1][t][0], j->size[1][t][0]);
}

void ps_jpeg_mcu(struct ps_jpeg * j, int16_t y[4][64], int16_t cb[64], int16_t cr[64])
{
    for (int i = 0; i < 4; i++) encode_block(j, y[i], 0);
    encode_block(j, cb, 1);
    encode_block(j, cr, 2);
}

void ps_jpeg_end(struct ps_jpeg * j)
{
    if (j->nbits) put_bits(j, (1 << (8 - j->nbits)) - 1, 8 - j->nbits);
    put_word(j, 0xFFD9);
}

static void get_block(const int8_t * p, int pitch, int16_t * out)
{
    for (int y = 0; y < 8; y++, p += pitch)
        for (int x = 0; x < 8; x++) *out++ = p[x];
}

void ps_jpeg_get_mcu(const int8_t * y, const int8_t * cb, const int8_t * cr, int width, int x,
                     int16_t oy[4][64], int16_t ocb[64], int16_t ocr[64])
{
    get_block(y + x, width, oy[0]);
    get_block(y + x + 8, width, oy[1]);
    get_block(y + x + 8 * width, width, oy[2]);
    get_block(y + x + 8 * width + 8, width, oy[3]);
    get_block(cb + x / 2, width / 2, ocb);
    get_block(cr + x / 2, width / 2, ocr);
}
