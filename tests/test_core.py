#!/usr/bin/env python3
"""Host tests for ps_core.c: simulates a Bayer sensor seeing a shifted scene.

Needs gcc and numpy; rawpy (optional) checks the DNG with LibRaw.
Usage: test_core.py [output.dng]"""
import ctypes as C, multiprocessing, os, subprocess, sys, tempfile
import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
tmp = tempfile.mkdtemp()
so = os.path.join(tmp, "core.so")
subprocess.check_call(["gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC", "-ffast-math",
                       "-o", so] + [os.path.join(here, "../pixshift", f) for f in ("ps_core.c", "ps_jpeg.c")])
L = C.CDLL(so)

class Geom(C.Structure):
    _fields_ = [(n, C.c_int) for n in "width height pitch x1 y1 x2 y2 cfa".split()]
class Cells(C.Structure):
    _fields_ = [("w", C.c_int), ("h", C.c_int), ("px", C.c_void_p)]
class Shift(C.Structure):
    _fields_ = [("dx", C.c_int), ("dy", C.c_int), ("err", C.c_int)]
class Motion(C.Structure):
    _fields_ = [("s", Shift * 3)]
class Tap(C.Structure):
    _fields_ = [(n, C.c_int16) for n in "frame di dj w".split()]
class Area(C.Structure):
    _fields_ = [(n, C.c_int) for n in "x0 y0 w h".split()]
class Plan(C.Structure):
    _fields_ = [(n, C.c_int) for n in "worst noise_pct".split()] + [("tap", Tap * 8 * 4 * 4)]
class JPlan(C.Structure):
    _fields_ = [("g", Tap * 8 * 4 * 4), ("rb", Tap * 8 * 2 * 2 * 2)]
class Render(C.Structure):
    _fields_ = [("g", C.c_void_p), ("area", Area), ("n", C.c_int), ("len", C.c_int), ("data", C.c_void_p * 32),
                ("first", C.c_int * 32), ("tag", C.c_int * 4 * 32), ("lines", C.c_void_p), ("acc", C.c_void_p), ("out", C.c_void_p)]
class DngInfo(C.Structure):
    _fields_ = [(n, C.c_int) for n in "width height black white cfa".split()] + \
               [("cm", C.c_void_p), ("gr", C.c_int), ("gb", C.c_int), ("model", C.c_char_p)] + [(n, C.c_int) for n in "iso shutter ap focal".split()]
class Color(C.Structure):
    _fields_ = [("black", C.c_int), ("range", C.c_int), ("wb", C.c_int * 3), ("m", C.c_int * 9), ("curve", C.c_uint8 * 4096)]
class Jpeg(C.Structure):
    _fields_ = [("out", C.c_void_p), ("bits", C.c_uint32), ("nbits", C.c_int), ("dc", C.c_int * 3), ("q", C.c_uint8 * 128),
                ("rq", C.c_uint32 * 128), ("code", C.c_uint16 * 1024), ("size", C.c_uint8 * 1024)]
CM = (C.c_int32 * 18)(6602, 10000, -841, 10000, -939, 10000, -4472, 10000, 12458, 10000, 2247, 10000, -975, 10000, 2039, 10000, 6148, 10000)
for f in (L.ps_render_row, L.ps_render_green, L.ps_render_rb): f.restype = C.POINTER(C.c_uint16)

W, H, OS = 512, 1104, 6         # sensor size; scene oversampling
RGGB, GRBG = 0x02010100, 0x01020001
BLACK = 2048
rng = np.random.default_rng(1)

def make_scene():
    """1/f texture + hard edges + star chart, already blurred by a square pixel aperture"""
    h, w = H * OS, W * OS
    n = rng.standard_normal((h, w)).astype(np.float32)
    f = np.fft.rfft2(n)
    r = np.hypot(np.fft.fftfreq(h)[:, None], np.fft.rfftfreq(w)[None]); r[0, 0] = 1
    tex = np.fft.irfft2(f / r ** 1.2, s=(h, w)); tex /= tex.std()
    y, x = np.mgrid[0:h, 0:w].astype(np.float32)
    s = 0.5 + 0.1 * tex
    for _ in range(60):
        cx, cy, a = rng.uniform(0, w), rng.uniform(0, h), rng.uniform(0, 3.14)
        u = (x - cx) * np.cos(a) + (y - cy) * np.sin(a); v = -(x - cx) * np.sin(a) + (y - cy) * np.cos(a)
        s += rng.uniform(-.2, .2) * ((abs(u) < rng.uniform(30, 500)) & (abs(v) < rng.uniform(5, 200)))
    d = np.hypot(x - w / 2, y - h / 2)
    star = 0.5 + 0.4 * np.sign(np.sin(36 * np.arctan2(y - h / 2, x - w / 2)))
    s = np.where(d < 900, star, s)
    s = np.clip(s, 0.02, 0.98)
    rgb = []
    for gain in (0.6 + 0.1 * np.sin(x / 700), 1.0, 0.7 + 0.1 * np.cos(y / 500)):
        c = np.cumsum(np.cumsum(np.pad(s * gain, ((1, 0), (1, 0))), 0, dtype=np.float64), 1)
        rgb.append((c[OS:, OS:] - c[:-OS, OS:] - c[OS:, :-OS] + c[:-OS, :-OS]) / OS ** 2)
    return rgb                  # rgb[c][y*OS, x*OS] = pixel with its corner there

def color(cfa, y, x):
    return (cfa >> (8 * ((y & 1) * 2 + (x & 1)))) & 0xFF

MARGIN = 48                     # room for shifts, in sensor pixels
FW, FH = (W - 2 * MARGIN) // 8 * 8, H - 2 * MARGIN
S = 2                           # output scale
BAND = 16                       # sensor lines per plan, as on the camera

def sensor(scene, sx, sy, cfa, noise, skew=(0, 0)):
    """sx, sy in 1/OS px: scene content moves by +(sx, sy); skew: additional motion from top to bottom"""
    img = np.zeros((FH, FW))
    y = np.arange(FH); t = y / FH - 0.5
    dx = np.round(sx + skew[0] * t).astype(int)[:, None]; dy = np.round(sy + skew[1] * t).astype(int)[:, None]
    yy = (MARGIN + y[:, None]) * OS - dy; xx = (MARGIN + np.arange(FW)[None]) * OS - dx
    for py in (0, 1):
        for px in (0, 1):
            img[py::2, px::2] = scene[color(cfa, py, px)][yy[py::2], xx[py::2, px::2]]
    img = BLACK + img * 10000
    if noise: img = img + rng.normal(0, 1, img.shape) * np.sqrt(8 ** 2 + (img - BLACK) * noise)
    return np.clip(np.round(img), 0, 16383).astype(np.uint16)

def pack(img):
    """14-bit, as written by the raw EDMAC"""
    bits = ((img[..., None] >> np.arange(13, -1, -1)) & 1).astype(np.uint8)
    b = np.packbits(bits.reshape(img.shape[0], -1), axis=1)
    return b.reshape(-1, 2)[:, ::-1].tobytes()

def truth(scene, a, cfa):
    # centre of output pixel = (X + 0.5) / S - 0.5 sensor pixels, always a multiple of 1/12;
    # interpolate the oversampled scene where needed
    def pos(o, n): return ((np.arange(n) + 0.5) / S - 0.5 + MARGIN + o) * OS
    y, x = pos(a.y0, a.h * S), pos(a.x0, a.w * S)
    iy, ix = np.floor(y + 1e-6).astype(int), np.floor(x + 1e-6).astype(int); fy, fx = (y - iy)[:, None], (x - ix)[None]
    full = [(c[np.ix_(iy, ix)] * (1 - fy) + c[np.ix_(iy + 1, ix)] * fy) * (1 - fx) +
            (c[np.ix_(iy, ix + 1)] * (1 - fy) + c[np.ix_(iy + 1, ix + 1)] * fy) * fx for c in scene]
    out = np.zeros_like(full[0])
    for py in (0, 1):
        for px in (0, 1): out[py::2, px::2] = full[color(cfa, py, px)][py::2, px::2]
    return BLACK + out * 10000

def renderer(g, area, bufs):
    mem = C.create_string_buffer(L.ps_render_mem(C.byref(g), len(bufs)))
    r = Render(); L.ps_render_init(C.byref(r), C.byref(g), C.byref(area), len(bufs), mem)
    for k, b in enumerate(bufs): r.data[k] = C.addressof(b); r.first[k] = 0
    r.keep = mem
    return r

def shifts_at(g, mot, n, row):
    s = (Shift * n)()
    for k in range(n): L.ps_shift_at(C.byref(g), C.byref(mot[k]), row, C.byref(s[k]))
    return s

def render(g, area, mot, bufs, sharpen=0):
    r = renderer(g, area, bufs); n = len(bufs); plan = Plan(); rows = []; worst = noise = 0
    for y in range(area.h * S):
        if y % (BAND * S) == 0:
            s = shifts_at(g, mot, n, area.y0 + y // S + BAND // 2)
            assert L.ps_make_plan(g.cfa, s, n, sharpen, C.byref(plan))
            worst = max(worst, plan.worst); noise = plan.noise_pct
            for Y in range(2 * S):
                for X in range(2 * S):
                    assert sum(t.w for t in plan.tap[Y][X]) == 8192
                    for t in plan.tap[Y][X]: assert color(g.cfa, t.dj, t.di) == color(g.cfa, Y, X), "colour mixup"
        rows.append(np.ctypeslib.as_array(L.ps_render_row(C.byref(r), C.byref(plan), y), (area.w * S,)).copy())
    return np.array(rows), worst, noise

def make_jpeg(g, area, mot, bufs, sharpen, gains, quality=92):
    """same sequence of calls as in pixshift.c"""
    r = renderer(g, area, bufs); n = len(bufs); jp = JPlan()
    w, h = area.w * S, area.h * S
    col = Color(); L.ps_color_init(C.byref(col), CM, gains[0], gains[1], BLACK, BLACK + 10000)
    j = Jpeg(); buf = C.create_string_buffer(w * h * 3 + 65536); j.out = C.addressof(buf)
    L.ps_jpeg_begin(C.byref(j), w, h, quality); assert j.out - C.addressof(buf) < 1024
    yp = (C.c_int8 * (w * 16))(); cb = (C.c_int8 * (w * 4))(); cr = (C.c_int8 * (w * 4))()
    oy = (C.c_int16 * 256)(); ob = (C.c_int16 * 64)(); oc = (C.c_int16 * 64)()
    band = -1
    for y in range(0, h, 16):
        for i in range(0, 16, 2):
            if (y + i) // (BAND * S) != band:
                band = (y + i) // (BAND * S)
                s = shifts_at(g, mot, n, area.y0 + band * BAND + BAND // 2)
                assert L.ps_make_jplan(g.cfa, s, n, sharpen, C.byref(jp))
            g0 = L.ps_render_green(C.byref(r), C.byref(jp), y + i, 0); g1 = L.ps_render_green(C.byref(r), C.byref(jp), y + i + 1, 1)
            R = L.ps_render_rb(C.byref(r), C.byref(jp), 0, (y + i) // 2); B = L.ps_render_rb(C.byref(r), C.byref(jp), 1, (y + i) // 2)
            L.ps_color_rows(C.byref(col), g0, g1, R, B, w, C.byref(yp, i * w), C.byref(yp, (i + 1) * w), C.byref(cb, i // 2 * w // 2), C.byref(cr, i // 2 * w // 2))
        for x in range(0, w, 16):
            L.ps_jpeg_get_mcu(yp, cb, cr, w, x, oy, ob, oc)
            before = j.out; L.ps_jpeg_mcu(C.byref(j), oy, ob, oc); assert j.out - before < 4096
    L.ps_jpeg_end(C.byref(j))
    return buf.raw[:j.out - C.addressof(buf)]

def psnr(a, b): return 10 * np.log10(10000 ** 2 / np.mean((a - b) ** 2))

def cells_of(g, buf, win):
    px = (C.c_uint16 * (512 * 384))()
    c = Cells(0, 0, C.addressof(px)); c.keep = px
    L.ps_extract_cells(C.byref(g), buf, win, C.byref(c))
    return c

def frames(scene, cfa, n, noise, dither, seed, skew=0):
    """returns geometry, packed frames, estimated motion, worst error, frames tried"""
    global rng
    rng = np.random.default_rng(7 + seed)
    g = Geom(FW, FH, FW // 8 * 14, 0, 0, FW, FH, cfa)
    tried = n
    if dither == "none":
        sh = [(0, 0)] * n
    elif dither == "random":
        sh = [(0, 0)] + [tuple(rng.integers(-20 * OS, 20 * OS, 2)) for _ in range(n - 1)]
    else:
        # slow random walk, like a stabilizer that wanders; optionally pick frames like the camera does
        walk = np.cumsum(rng.normal(0, 0.35 * OS, (600, 2)), 0)
        walk = [(0, 0)] + [tuple(int(v) for v in np.round(w)) for w in np.clip(walk, -20 * OS, 20 * OS)]
        if dither == "drift":
            sh = walk[:n]
        else:
            kept, sh, rej = (Shift * n)(), [], 0
            for tried, w in enumerate(walk, 1):
                s = Shift(w[0] * 256 // OS, w[1] * 256 // OS)
                if not sh or L.ps_wanted(kept, len(sh), C.byref(s), n, rej):
                    kept[len(sh)] = s; sh.append(w); rej = 0
                    if len(sh) == n: break
                else: rej += 1
            assert len(sh) == n
    sk = [(0, 0)] + [tuple(rng.uniform(-skew, skew, 2) * OS) for _ in range(n - 1)]
    bufs = []
    for s, k in zip(sh, sk):
        b = pack(sensor(scene, int(s[0]), int(s[1]), cfa, noise, k)); bufs.append(C.create_string_buffer(b, len(b)))
    ref = [cells_of(g, bufs[0], w) for w in range(3)]
    mot, worst = (Motion * n)(), 0
    for k in range(1, n):
        for w in range(3):
            cur = cells_of(g, bufs[k], w); e = mot[k].s[w]
            assert L.ps_register(C.byref(ref[w]), C.byref(cur), C.byref(e)), "registration failed %r" % (sh[k],)
            t = L.ps_window_row(C.byref(g), w) / FH - 0.5
            worst = max(worst, abs(e.dx / 256 - (sh[k][0] + sk[k][0] * t) / OS), abs(e.dy / 256 - (sh[k][1] + sk[k][1] * t) / OS))
        assert L.ps_motion_ok(C.byref(mot[k])), "good frame rejected"
    return g, bufs, mot, worst, tried

def job(name, args, seed):
    cfa, n, noise, dither, skew = (args + (0,))[:5]
    g, bufs, mot, err, tried = frames(SCENE, cfa, n, noise, dither, seed, skew)
    if name == "drift inside frames, uncorrected":
        for k in range(n):
            for w in (0, 2): mot[k].s[w] = mot[k].s[1]
    area = Area(); assert L.ps_find_area(C.byref(g), mot, n, C.byref(area))
    out, gap, npct = render(g, area, mot, bufs)
    ref = truth(SCENE, area, cfa)
    return psnr(out, ref), err, gap / 256, npct, tried

def main():
    global rng
    # pack/unpack
    img = rng.integers(0, 16384, (4, 64)).astype(np.uint16)
    b = C.create_string_buffer(pack(img[:1])); d = (C.c_int16 * 64)()
    L.ps_unpack_line(b, 64, d); assert list(d) == list(img[0])
    o = C.create_string_buffer(112); L.ps_pack_line_dng(img[0].ctypes.data, 64, o)
    assert o.raw == np.packbits(((img[0][:, None] >> np.arange(13, -1, -1)) & 1).astype(np.uint8)).tobytes()

    global SCENE
    SCENE = [c.astype(np.float32) for c in make_scene()]
    cases = {
        "2x, 1 frame":                 (RGGB, 1, .5, "none"),
        "2x, 16 frames, no motion":    (RGGB, 16, .5, "none"),
        "2x, 8 frames, selected":      (RGGB, 8, .5, "selected"),
        "2x, 16 frames, first come":   (RGGB, 16, .5, "drift"),
        "2x, 16 frames, selected":     (RGGB, 16, .5, "selected"),
        "2x, 32 frames, selected":     (RGGB, 32, .5, "selected"),
        "2x, 16 frames, GRBG, noisy":  (GRBG, 16, 5, "selected"),
        "drift inside frames":              (RGGB, 16, .5, "random", 2),
        "drift inside frames, uncorrected": (RGGB, 16, .5, "random", 2),
    }
    print("%-34s %s" % ("case", "PSNR (mean of 2)  shift err  worst gap  noise  frames tried"))
    res = {}
    with multiprocessing.get_context("fork").Pool(min(4, os.cpu_count())) as pool:
        done = pool.starmap(job, [(k, c, s) for k, c in cases.items() for s in range(2)], chunksize=1)
    for i, name in enumerate(cases):
        r = np.mean(done[2*i:2*i+2], 0); res[name] = r[0]
        print("%-34s %8.1f dB %13.3f px %7.2f px %5d%% %8d" % (name, r[0], r[1], r[2], r[3], r[4]))
    assert max(d[1] for d in done) < 0.12, "poor registration"
    assert res["2x, 16 frames, selected"] > res["2x, 1 frame"] + 8
    assert abs(res["2x, 16 frames, no motion"] - res["2x, 1 frame"]) < 1.5, "gain must come from motion"
    assert res["2x, 16 frames, selected"] > res["2x, 16 frames, first come"]
    assert res["drift inside frames"] > res["drift inside frames, uncorrected"] + 1

    g, bufs, mot, _, _ = frames(SCENE, GRBG, 16, 0.5, "selected", 0)
    area = Area(); L.ps_find_area(C.byref(g), mot, 16, C.byref(area))
    out, _, _ = render(g, area, mot, bufs)

    # featureless scene must be refused, not fused with garbage
    fg = Geom(FW, FH, FW // 8 * 14, 0, 0, FW, FH, RGGB)
    flat = [np.clip(rng.normal(6000, 10, (FH, FW)), 0, 16383).astype(np.uint16) for _ in range(2)]
    c = [cells_of(fg, C.create_string_buffer(pack(f)), 1) for f in flat]
    assert not L.ps_register(C.byref(c[0]), C.byref(c[1]), C.byref(Shift())), "flat scene accepted"

    # DNG
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(tmp, "t.dng")
    gr, gb = C.c_int(), C.c_int(); L.ps_wb_from_kelvin(CM, 5200, C.byref(gr), C.byref(gb))
    H3, W3 = out.shape
    info = DngInfo(W3, H3, BLACK, 15000, GRBG, C.addressof(CM), gr.value, gb.value, b"Canon EOS M2", 100, 10000, 56, 22)
    hdr = C.create_string_buffer(1024); L.ps_dng_header(C.byref(info), hdr)
    with open(path, "wb") as f:
        f.write(hdr.raw)
        line = C.create_string_buffer(W3 // 8 * 14)
        for row in out:
            row = np.ascontiguousarray(row); L.ps_pack_line_dng(row.ctypes.data, len(row), line); f.write(line.raw)

    # JPEG
    from PIL import Image
    data = make_jpeg(g, area, mot, bufs, 50, (gr.value, gb.value))
    jpath = os.path.splitext(path)[0] + ".jpg"
    open(jpath, "wb").write(data)
    im = Image.open(jpath); im.load(); a = np.asarray(im)
    assert im.size == (area.w * S, area.h * S)
    # reference: same colour processing, floating point, from the true scene
    rgb = np.stack([truth([c] * 3, area, RGGB) for c in SCENE], -1) - BLACK
    rgb = np.minimum(rgb * np.array([gr.value, 4096, gb.value]) / 4096 / 10000, 1)
    m = np.array([[float(CM[(i * 3 + j) * 2]) / 10000 for j in range(3)] for i in range(3)])
    srgb = np.array([[.4124564, .3575761, .1804375], [.2126729, .7151522, .0721750], [.0193339, .1191920, .9503041]])
    a_ = m @ srgb; a_ /= a_.sum(1, keepdims=True)
    x = np.clip(rgb @ np.linalg.inv(a_).T, 0, 1); x = x * 2 * (1 + x / 2) / (1 + 2 * x)
    want = 255 * np.where(x < 0.0031308, 12.92 * x, 1.055 * np.maximum(x, 1e-9) ** (1 / 2.4) - 0.055)
    lum = np.array([.299, .587, .114]); d = 8
    e = ((a - want) @ lum)[d:-d, d:-d]
    flat = lambda q: q[:q.shape[0] // 16 * 16, :q.shape[1] // 16 * 16].reshape(q.shape[0] // 16, 16, q.shape[1] // 16, 16, 3).mean((1, 3))
    ce = np.abs(flat(a.astype(float)) - flat(want))
    p = 10 * np.log10(255 ** 2 / np.mean(e ** 2))
    print("JPEG: %dx%d, %.2f bytes/px, brightness %.1f dB against reference, colour error: median %.1f, 99%% %.1f of 255" % (
        *im.size, len(data) / a[..., 0].size, p, np.median(ce), np.percentile(ce, 99)))
    Image.fromarray(np.concatenate([a[700:1300], np.clip(want, 0, 255).astype(np.uint8)[700:1300]], 1)).save(os.path.splitext(path)[0] + "_cmp.png")
    assert p > 25 and np.median(ce) < 3
    try:
        import rawpy
        with rawpy.imread(path) as r:
            assert np.array_equal(r.raw_image, out), "DNG pixel mismatch"
            assert r.postprocess(half_size=True).std() > 5
            print("DNG ok in LibRaw:", r.sizes.raw_width, "x", r.sizes.raw_height, r.color_desc, r.black_level_per_channel)
    except ImportError:
        print("rawpy not installed, DNG not verified")
    print("ALL OK")

if __name__ == "__main__":
    main()
