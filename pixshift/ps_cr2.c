/* pixshift: Canon CR2 reader (portable). GPL v2 or later.
 * Format: TIFF, with raw data as lossless JPEG (ITU T.81, process 14), where
 * the image was cut in vertical slices before compression. */

#include "ps_cr2.h"
#include "ps_core.h"
#include <string.h>

#pragma GCC optimize ("O2")

/* --------------------------------------------------------------- metadata */

struct tiff { const uint8_t * p; uint32_t size; };

static uint32_t get16(const struct tiff * t, uint32_t o) { return o + 2 <= t->size ? t->p[o] | t->p[o+1] << 8 : 0; }
static uint32_t get32(const struct tiff * t, uint32_t o) { return get16(t, o) | get16(t, o + 2) << 16; }

/* offset of the value (not of the entry), or 0 */
static uint32_t find_tag(const struct tiff * t, uint32_t ifd, uint32_t tag, uint32_t * count)
{
    static const uint8_t sizes[] = {0, 1, 1, 2, 4, 8, 1, 1, 2, 4, 8, 4, 8};
    if (!ifd || ifd >= t->size) return 0;
    int n = get16(t, ifd);
    for (int i = 0; i < n; i++)
    {
        uint32_t e = ifd + 2 + i * 12;
        if (e + 12 > t->size) return 0;
        if (get16(t, e) != tag) continue;
        uint32_t type = get16(t, e + 2), c = get32(t, e + 4);
        if (type >= sizeof(sizes) || c > t->size) return 0;
        uint32_t o = c * sizes[type] <= 4 ? e + 8 : get32(t, e + 8);
        if (o > t->size || c * sizes[type] > t->size - o) return 0;
        if (count) *count = c;
        return o;
    }
    return 0;
}

static uint32_t tag_int(const struct tiff * t, uint32_t ifd, uint32_t tag)
{
    uint32_t o = find_tag(t, ifd, tag, 0);
    if (!o) return 0;
    /* works for SHORT and LONG, as unused bytes of short values are 0 */
    return get32(t, o);
}

/* rational * scale */
static int tag_ratio(const struct tiff * t, uint32_t ifd, uint32_t tag, int scale)
{
    uint32_t o = find_tag(t, ifd, tag, 0);
    if (!o) return 0;
    uint32_t a = get32(t, o), b = get32(t, o + 4);
    if (!b) return 0;
    return (int)((float)(int) a * (float) scale / (float)(int) b + 0.5f);
}

static int digits(const uint8_t * p, int n)
{
    int v = 0;
    for (; n > 0; n--, p++) v = v * 10 + (*p - '0');
    return v;
}

int ps_cr2_parse(const uint8_t * head, uint32_t size, struct ps_cr2 * c)
{
    struct tiff t = {head, size};
    for (unsigned i = 0; i < sizeof(*c); i++) ((uint8_t *) c)[i] = 0;
    if (size < 64 || get32(&t, 0) != 0x002A4949 || get16(&t, 8) != 0x5243) return 0;

    uint32_t ifd0 = get32(&t, 4), raw = get32(&t, 12), n = 0;
    uint32_t exif = tag_int(&t, ifd0, 0x8769);
    uint32_t mn = find_tag(&t, exif, 0x927C, 0);

    c->offset = tag_int(&t, raw, 0x111);
    c->size = tag_int(&t, raw, 0x117);
    uint32_t s = find_tag(&t, raw, 0xC640, &n);
    if (s && n >= 3)
    {
        c->slices = get16(&t, s) + 1;
        c->slice_w = get16(&t, s + 2);
        c->last_w = get16(&t, s + 4);
    }

    uint32_t si = find_tag(&t, mn, 0xE0, &n);
    if (!si || n < 9 || !c->offset || !c->size) return 0;
    c->width  = get16(&t, si + 2);
    c->height = get16(&t, si + 4);
    c->x1 = get16(&t, si + 10);
    c->y1 = get16(&t, si + 12);
    c->x2 = get16(&t, si + 14) + 1;
    c->y2 = get16(&t, si + 16) + 1;
    if (c->slices <= 1) { c->slices = 1; c->slice_w = c->last_w = c->width; }

    if (c->width & 7 || c->slice_w & 7 || c->last_w & 7) return 0;
    if (c->slice_w > 4096 * 2 || c->last_w > 4096 * 2) return 0;
    if (c->slice_w * (c->slices - 1) + c->last_w != c->width) return 0;
    if (c->x2 > c->width || c->y2 > c->height || c->x1 >= c->x2 || c->y1 >= c->y2) return 0;

    c->iso = tag_int(&t, exif, 0x8827) & 0xFFFF;
    c->shutter_us = tag_ratio(&t, exif, 0x829A, 1000000);
    c->aperture_x10 = tag_ratio(&t, exif, 0x829D, 10);
    c->focal_mm = tag_ratio(&t, exif, 0x920A, 1);
    c->orientation = tag_int(&t, ifd0, 0x112) & 0xFFFF;
    if (c->orientation < 1 || c->orientation > 8) c->orientation = 1;

    /* "YYYY:MM:DD HH:MM:SS"; months are not equally long, but it hardly matters */
    uint32_t d = find_tag(&t, exif, 0x9003, &n);
    if (d && n >= 19)
    {
        const uint8_t * p = head + d;
        int day = (digits(p, 4) - 2000) * 372 + digits(p + 5, 2) * 31 + digits(p + 8, 2);
        c->time = (day % 20000) * 86400 + digits(p + 11, 2) * 3600 + digits(p + 14, 2) * 60 + digits(p + 17, 2);
    }

    /* white balance as shot: R G G B, green = 1024 in all cameras of this generation */
    uint32_t cd = find_tag(&t, mn, 0x4001, &n);
    if (cd && n > 67)
    {
        int r = get16(&t, cd + 63 * 2), g = get16(&t, cd + 64 * 2), g2 = get16(&t, cd + 65 * 2), b = get16(&t, cd + 66 * 2);
        if (g == 1024 && g2 == 1024 && r > 700 && r < 6000 && b > 700 && b < 6000)
        {
            c->gain_r = r * 4;
            c->gain_b = b * 4;
        }
    }
    return 1;
}

/* ---------------------------------------------------------- lossless JPEG */

/* First, bytes are read ahead into a small buffer without the zeros stuffed after
 * 0xFF, so that the inner loop only has to pick up 16 bits now and then. */
#define AHEAD 512                       /* 16-bit words */
struct bits
{
    /* the part used by decode_fast; don't move */
    uint32_t acc;                       /* MSB first */
    int n;                              /* valid bits in acc */
    const uint16_t * q;
    uint32_t any;                       /* all pixel values together */

    const uint16_t * qend;
    const struct ps_cr2_in * in;
    const uint8_t * p, * end;
    uint32_t left;                      /* bytes not read yet from file */
    int eof;                            /* words needed after the end */
    int over;                           /* no more data */
    uint32_t ahead[AHEAD / 2 + 2];
};

static int next_byte(struct bits * b)
{
    if (b->p == b->end)
    {
        int size = b->in->buf_size;
        if ((uint32_t) size > b->left) size = b->left;
        if (size > 0) size = b->in->read(b->in->ctx, b->in->buf, size);
        if (size <= 0) { b->over = 1; return 0; }
        b->left -= size;
        b->p = b->in->buf;
        b->end = b->p + size;
    }
    return *b->p++;
}

static __attribute__((noinline)) void read_ahead(struct bits * b)
{
    uint32_t * o = b->ahead, * end = o + AHEAD / 2;
    int words = 0;
    while (o < end && !b->over)
    {
        /* four bytes at once, unless there is a 0xFF */
        const uint8_t * p = b->p;
        int k = (uintptr_t) p & 3, n = (b->end - p - 4) / 4;
        if (n > end - o) n = end - o;
        const uint32_t * w = (const uint32_t *)(p - k);
        uint32_t * o0 = o;
        #define COPY(get) for (; n > 0; n--) \
        { \
            uint32_t v = get; \
            if (((v & 0x7F7F7F7F) + 0x01010101) & v & 0x80808080) break; \
            *o++ = (v & 0x00FF00FF) << 8 | (v >> 8 & 0x00FF00FF); \
        }
        if (n > 0 && k)
        {
            uint32_t a = *w++, c;
            int r = k * 8, l = 32 - r;
            COPY((c = *w++, v = a >> r | c << l, a = c, v))
        }
        else COPY(*w++)
        p += (o - o0) * 4;
        b->p = p;
        words = (o - b->ahead) * 2;
        if (o == end) break;

        uint32_t v = 0;
        for (int i = 0; i < 4; i++)
        {
            int c = next_byte(b);
            if (b->over) break;
            if (c == 0xFF && next_byte(b)) { b->over = 1; break; }      /* a marker: end of data */
            v |= (uint32_t) c << (i ^ 1) * 8;
            words = (o - b->ahead) * 2 + i / 2 + 1;
        }
        *o++ = v;
    }
    b->q = (const uint16_t *) b->ahead;
    b->qend = b->q + words;
}

/* at least 17 bits afterwards */
static void refill(struct bits * b)
{
    if (b->n > 16) return;
    if (b->q == b->qend && !b->over) read_ahead(b);
    if (b->q == b->qend) b->eof++;
    else b->acc |= (uint32_t) *b->q++ << (16 - b->n);
    b->n += 16;
}

struct huff
{
    /* for the next 8 bits: (what to add to all bits of this symbol) << 8 | their number, 255 = do it the slow way */
    int fast[256];
    int maxcode[18], valptr[17];
    uint8_t vals[17];
};

static int make_huff(struct huff * h, const uint8_t * counts, const uint8_t * vals, int nvals)
{
    int code = 0, k = 0;
    for (int i = 0; i < 256; i++) h->fast[i] = 255;
    for (int len = 1; len <= 16; len++)
    {
        h->valptr[len] = k - code;
        for (int i = 0; i < counts[len - 1]; i++, k++, code++)
        {
            if (k >= nvals || k >= 17 || vals[k] > 16 || code >= 1 << len) return 0;
            int cat = h->vals[k] = vals[k];
            if (len > 8 || (len == 8 && cat) || cat > 14) continue;
            int s = 8 - len;
            for (int j = 0; j < 1 << s; j++)
            {
                /* the first of the additional bits is 0 for negative differences */
                int add = -(code << cat);
                if (cat && !(j >> (s - 1))) add -= (1 << cat) - 1;
                h->fast[(code << s) + j] = add * 256 + len + cat;
            }
        }
        h->maxcode[len] = code;
        code <<= 1;
    }
    return k > 0;
}

static __attribute__((noinline)) int get_diff(struct bits * b, const struct huff * h)
{
    refill(b);
    int len = 1;
    for (; len <= 16; len++)
        if ((int)(b->acc >> (32 - len)) < h->maxcode[len]) break;
    if (len > 16) { b->eof += 16; b->n = 0; b->acc = 0; return 0; }
    int cat = h->vals[h->valptr[len] + (int)(b->acc >> (32 - len))];
    b->acc <<= len;
    b->n -= len;
    if (!cat) return 0;
    if (cat == 16) return 32768;
    refill(b);
    int v = b->acc >> (32 - cat);
    b->acc <<= cat;
    b->n -= cat;
    if (!(v >> (cat - 1))) v -= (1 << cat) - 1;
    return v;
}

/* Pairs of pixels, with alternating tables, predicted from what is pitch bytes
 * before them. Stops at the end, or before a pixel that has to be done the slow
 * way. Takes up to 16 bits per pixel from b->q. */
#ifdef __arm__
static __attribute__((naked, noinline)) uint16_t * decode_fast(struct bits * b, uint16_t * out, uint16_t * end, const int * h0, const int * h1, int pitch)
{
    /* r4 bits, r5 their number, r6 input, r7 any, r8 h1, r9 pitch */
    #define SYMBOL(table) \
        "cmp    r5, #16\n" \
        "ldrhle r12, [r6], #2\n" \
        "rsble  r11, r5, #16\n" \
        "addle  r5, r5, #16\n" \
        "orrle  r4, r4, r12, lsl r11\n" \
        "mov    r12, r4, lsr #24\n" \
        "ldr    r10, [" table ", r12, lsl #2]\n" \
        "ldrh   lr, [r1, -r9]\n" \
        "and    r12, r10, #255\n" \
        "subs   r5, r5, r12\n" \
        "bmi    2f\n" \
        "rsb    r11, r12, #32\n" \
        "mov    r11, r4, lsr r11\n" \
        "mov    r4, r4, lsl r12\n" \
        "add    r11, r11, r10, asr #8\n" \
        "add    lr, lr, r11\n" \
        "orr    r7, r7, lr\n" \
        "strh   lr, [r1], #2\n"
    asm volatile (
        ".syntax unified\n"
        "push   {r4-r11, lr}\n"
        "ldr    r8, [sp, #36]\n"
        "ldr    r9, [sp, #40]\n"
        "ldmia  r0, {r4-r7}\n"
        "1:\n"
        SYMBOL("r3")
        SYMBOL("r8")
        "cmp    r1, r2\n"
        "bne    1b\n"
        "b      3f\n"
        "2:\n"
        "add    r5, r5, r12\n"
        "3:\n"
        "stmia  r0, {r4-r7}\n"
        "mov    r0, r1\n"
        "pop    {r4-r11, pc}\n"
    );
}
#else
static uint16_t * decode_fast(struct bits * b, uint16_t * out, uint16_t * end, const int * h0, const int * h1, int pitch)
{
    for (int i = 0; out != end; i ^= 1)
    {
        if (b->n <= 16) { b->acc |= (uint32_t) *b->q++ << (16 - b->n); b->n += 16; }
        int e = (i ? h1 : h0)[b->acc >> 24], bits = e & 255;
        if (bits > b->n) break;
        int v = out[-pitch / 2] + (int)(b->acc >> (32 - bits)) + (e >> 8);
        b->acc = bits == 32 ? 0 : b->acc << bits;
        b->n -= bits;
        b->any |= v;
        *out++ = v;
    }
    return out;
}
#endif

/* rows: 0 = decode everything, otherwise only compare this many rows with what's there */
static int decode(const struct ps_cr2 * c, const struct ps_cr2_in * in, void * frame, void * work, int (*progress)(int percent), int rows)
{
    struct mem { struct bits b; struct huff h[2]; uint16_t before[4]; } * m0 = work;
    struct bits * b = &m0->b;
    struct huff * h = m0->h;
    uint16_t * line = m0->before + 4;   /* up to 4 pixels before the first one are used */
    memset(b, 0, sizeof(*b));
    b->in = in;
    b->left = c->size;
    int have[2] = {0, 0}, table[4] = {0, 0, 0, 0};
    int comps = 0, jw = 0, jh = 0;

    /* markers */
    if (next_byte(b) != 0xFF || next_byte(b) != 0xD8) return 0;
    for (;;)
    {
        if (next_byte(b) != 0xFF || b->over) return 0;
        int m = next_byte(b);
        int len = next_byte(b) << 8; len |= next_byte(b); len -= 2;
        uint8_t seg[256];
        if (len < 6) return 0;
        for (int i = 0; i < len; i++) { int v = next_byte(b); if (i < 256) seg[i] = v; }
        if (len > 256) len = 256;
        if (m == 0xC4)
        {
            for (int i = 0; i + 17 < len;)
            {
                int id = seg[i], n = 0;
                for (int k = 0; k < 16; k++) n += seg[i + 1 + k];
                if (id > 1 || i + 17 + n > len || !make_huff(&h[id], seg + i + 1, seg + i + 17, n)) return 0;
                have[id] = 1;
                i += 17 + n;
            }
        }
        else if (m == 0xC3)
        {
            jh = seg[1] << 8 | seg[2]; jw = seg[3] << 8 | seg[4]; comps = seg[5];
            if (seg[0] != 14 || (comps != 2 && comps != 4) || len < 6 + comps * 3) return 0;
            for (int i = 0; i < comps; i++) if (seg[7 + i * 3] != 0x11) return 0;
        }
        else if (m == 0xDA)
        {
            if (seg[0] != comps || !comps || len < 4 + comps * 2) return 0;
            for (int i = 0; i < comps; i++) { table[i] = seg[2 + i * 2] >> 4; if (table[i] > 1 || !have[table[i]]) return 0; }
            if (seg[1 + comps * 2] != 1 || seg[3 + comps * 2] != 0) return 0;   /* predictor 1, no point transform */
            break;
        }
    }
    if (jw * comps * jh != c->width * c->height) return 0;

    /* The JPEG rows run through each slice, one after another, and have nothing
     * to do with rows of the sensor. */
    int first[4], jcol = 0, jwide = jw * comps, bad = 0;
    for (int i = 0; i < 4; i++) { first[i] = 1 << 13; m0->before[i] = 0; }
    int fast = table[0] == table[2 % comps] && table[1] == table[3 % comps];

    for (int s = 0; s < c->slices; s++)
    {
        int w = s == c->slices - 1 ? c->last_w : c->slice_w;
        uint8_t * out = (uint8_t *) frame + s * c->slice_w / 8 * 14;
        for (int y = 0; y < c->height; y++, out += c->width / 8 * 14)
        {
            /* widths of slices and JPEG rows are multiples of the number of components */
            b->any = 0;
            for (int x = 0; x < w;)
            {
                int n = jwide - jcol;
                if (n > w - x) n = w - x;
                if (jcol == 0)
                {
                    for (int i = 0; i < comps; i++)
                    {
                        first[i] += get_diff(b, &h[table[i]]);
                        b->any |= first[i];
                        line[x + i] = first[i];
                    }
                    x += comps;
                    n -= comps;
                    jcol += comps;
                }
                jcol += n;
                for (int end = x + n, k = 0; x < end;)
                {
                    int count = b->qend - b->q;
                    if (count > end - x) count = end - x;
                    count &= ~1;
                    if (fast && count && !(k & 1))
                    {
                        int done = decode_fast(b, line + x, line + x + count, h[table[0]].fast, h[table[1]].fast, comps * 2) - (line + x);
                        x += done;
                        k += done;
                        if (done == count) continue;
                    }
                    int v = line[x - comps] + get_diff(b, &h[table[k++ & (comps - 1)]]);
                    b->any |= v;
                    line[x++] = v;
                }
                if (jcol == jwide) jcol = 0;
            }
            for (int i = 1; i <= comps; i++) line[-i] = line[w - i];
            bad |= b->any >> 14;
            if (rows)
            {
                /* packed data is smaller, so this works in place */
                ps_pack_line(line, w, line);
                const uint16_t * p = (const uint16_t *) out;
                for (int i = 0; i < w / 8 * 7; i++) if (line[i] != p[i]) return 0;
                if (y + 1 == rows) return !bad && b->eof <= 8;
                continue;
            }
            ps_pack_line(line, w, out);
            if ((y & 127) == 0 && ((bad | (b->eof > 8)) || (progress && !progress((s * c->height + y) * 100 / (c->slices * c->height))))) return 0;
        }
    }
    return !bad && b->eof <= 8;
}

int ps_cr2_decode(const struct ps_cr2 * c, const struct ps_cr2_in * in, void * frame, void * work, int (*progress)(int percent))
{
    return decode(c, in, frame, work, progress, 0);
}

int ps_cr2_check(const struct ps_cr2 * c, const struct ps_cr2_in * in, const void * frame, void * work, int rows)
{
    return decode(c, in, (void *) frame, work, 0, rows);
}
