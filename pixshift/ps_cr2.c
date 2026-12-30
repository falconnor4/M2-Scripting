/* pixshift: Canon CR2 reader (portable). GPL v2 or later.
 * Format: TIFF, with raw data as lossless JPEG (ITU T.81, process 14), where
 * the image was cut in vertical slices before compression. */

#include "ps_cr2.h"
#include "ps_core.h"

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

struct bits
{
    const struct ps_cr2_in * in;
    const uint8_t * p, * end;
    uint32_t left;                      /* bytes not read yet from file */
    uint32_t acc;                       /* MSB first */
    int n;                              /* valid bits in acc */
    int eof;
};

static int next_byte(struct bits * b)
{
    if (b->p == b->end)
    {
        int size = b->in->buf_size;
        if ((uint32_t) size > b->left) size = b->left;
        if (size > 0) size = b->in->read(b->in->ctx, b->in->buf, size);
        if (size <= 0) { b->eof++; return 0; }
        b->left -= size;
        b->p = b->in->buf;
        b->end = b->p + size;
    }
    return *b->p++;
}

static __attribute__((noinline)) void refill_slow(struct bits * b)
{
    while (b->n <= 24)
    {
        int v = next_byte(b);
        if (v == 0xFF)
        {
            int m = next_byte(b);
            if (m) { b->eof++; v = 0; }         /* a marker: end of data */
        }
        b->acc |= (uint32_t) v << (24 - b->n);
        b->n += 8;
    }
}

/* at least 25 bits afterwards */
static inline __attribute__((always_inline)) void refill(struct bits * b)
{
    /* two plain bytes, most of the time */
    if (b->n > 24) return;
    if (b->n <= 16 && b->end - b->p >= 2 && b->p[0] != 0xFF && b->p[1] != 0xFF)
    {
        b->acc |= (uint32_t)(b->p[0] << 8 | b->p[1]) << (16 - b->n);
        b->n += 16;
        b->p += 2;
        if (b->n > 24) return;
    }
    refill_slow(b);
}

#define LUT_BITS 11
struct huff
{
    /* sign << 15 not needed: entry = code length + category, 0 = longer than LUT_BITS */
    uint8_t len[1 << LUT_BITS], cat[1 << LUT_BITS];
    int maxcode[18], valptr[17];
    uint8_t vals[17];
};

static int make_huff(struct huff * h, const uint8_t * counts, const uint8_t * vals, int nvals)
{
    int code = 0, k = 0;
    for (int i = 0; i < 1 << LUT_BITS; i++) h->len[i] = 0;
    for (int len = 1; len <= 16; len++)
    {
        h->valptr[len] = k - code;
        for (int i = 0; i < counts[len - 1]; i++, k++, code++)
        {
            if (k >= nvals || k >= 17 || vals[k] > 16 || code >= 1 << len) return 0;
            h->vals[k] = vals[k];
            if (len > LUT_BITS) continue;
            int s = LUT_BITS - len;
            for (int j = 0; j < 1 << s; j++)
            {
                h->len[(code << s) + j] = len;
                h->cat[(code << s) + j] = vals[k];
            }
        }
        h->maxcode[len] = code;
        code <<= 1;
    }
    return k > 0;
}

static inline __attribute__((always_inline)) int get_diff(struct bits * b, const struct huff * h)
{
    refill(b);
    int i = b->acc >> (32 - LUT_BITS);
    int len = h->len[i], cat = h->cat[i];
    if (!len)
    {
        for (len = LUT_BITS + 1; len <= 16; len++)
            if ((int)(b->acc >> (32 - len)) < h->maxcode[len]) break;
        if (len > 16) { b->eof += 16; b->n = 0; b->acc = 0; return 0; }
        cat = h->vals[h->valptr[len] + (b->acc >> (32 - len))];
    }
    b->acc <<= len;
    b->n -= len;
    if (!cat) return 0;
    if (cat == 16) return 32768;
    if (b->n < cat) refill(b);
    int v = b->acc >> (32 - cat);
    b->acc <<= cat;
    b->n -= cat;
    if (!(v >> (cat - 1))) v -= (1 << cat) - 1;
    return v;
}

int ps_cr2_decode(const struct ps_cr2 * c, const struct ps_cr2_in * in, void * frame, void * work, int (*progress)(int percent))
{
    struct bits b = { .in = in, .left = c->size };
    struct huff * h = work;             /* two tables */
    int16_t * line = (int16_t *)(((uintptr_t)(h + 2) + 7) & ~(uintptr_t) 7);
    int have[2] = {0, 0}, table[4] = {0, 0, 0, 0};
    int comps = 0, jw = 0, jh = 0;

    /* markers */
    if (next_byte(&b) != 0xFF || next_byte(&b) != 0xD8) return 0;
    for (;;)
    {
        if (next_byte(&b) != 0xFF || b.eof) return 0;
        int m = next_byte(&b);
        int len = next_byte(&b) << 8; len |= next_byte(&b); len -= 2;
        uint8_t seg[256];
        if (len < 6) return 0;
        for (int i = 0; i < len; i++) { int v = next_byte(&b); if (i < 256) seg[i] = v; }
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
    int first[4], pred[4], jcol = 0, jwide = jw * comps;
    for (int i = 0; i < 4; i++) first[i] = pred[i] = 1 << 13;
    int cm = comps - 1, bad = 0;

    for (int s = 0; s < c->slices; s++)
    {
        int w = s == c->slices - 1 ? c->last_w : c->slice_w;
        uint8_t * out = (uint8_t *) frame + s * c->slice_w / 8 * 14;
        for (int y = 0; y < c->height; y++, out += c->width / 8 * 14)
        {
            /* widths of slices and JPEG rows are multiples of the number of components */
            for (int x = 0; x < w;)
            {
                int n = jwide - jcol;
                if (n > w - x) n = w - x;
                if (jcol == 0)
                {
                    for (int i = 0; i < comps; i++)
                    {
                        pred[i] = first[i] = first[i] + get_diff(&b, &h[table[i]]);
                        line[x++] = pred[i];
                    }
                    n -= comps;
                    jcol += comps;
                }
                jcol += n;
                if (comps == 2)
                {
                    const struct huff * h0 = &h[table[0]], * h1 = &h[table[1]];
                    int p0 = pred[0], p1 = pred[1];
                    for (; n > 0; n -= 2)
                    {
                        line[x++] = p0 += get_diff(&b, h0);
                        line[x++] = p1 += get_diff(&b, h1);
                    }
                    pred[0] = p0; pred[1] = p1;
                }
                else for (int i = 0; n > 0; n--, i = (i + 1) & cm)
                    line[x++] = pred[i] += get_diff(&b, &h[table[i]]);
                if (jcol == jwide) jcol = 0;
            }
            uint32_t any = 0;
            for (int x = 0; x < w; x++) any |= (uint16_t) line[x];
            bad += any >> 14;
            ps_pack_line((const uint16_t *) line, w, out);
            if ((y & 127) == 0 && ((bad | (b.eof > 8)) || (progress && !progress((s * c->height + y) * 100 / (c->slices * c->height))))) return 0;
        }
    }
    return !bad && b.eof <= 8;
}
