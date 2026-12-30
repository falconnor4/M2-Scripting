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
                       "-o", so, os.path.join(here, "../pixshift/ps_core.c")])
L = C.CDLL(so)

class Geom(C.Structure):
    _fields_ = [(n, C.c_int) for n in "width height pitch x1 y1 x2 y2 cfa".split()]
class Cells(C.Structure):
    _fields_ = [("w", C.c_int), ("h", C.c_int), ("px", C.c_void_p)]
class Shift(C.Structure):
    _fields_ = [("dx", C.c_int), ("dy", C.c_int), ("err", C.c_int)]
class Tap(C.Structure):
    _fields_ = [(n, C.c_int16) for n in "frame di dj w".split()]
class Plan(C.Structure):
    _fields_ = [(n, C.c_int) for n in "taps x0 y0 w h worst noise_pct".split()] + [("tap", Tap * 8 * 4 * 4)]
class DngInfo(C.Structure):
    _fields_ = [(n, C.c_int) for n in "width height black white cfa".split()] + \
               [("cm", C.c_void_p), ("model", C.c_char_p)] + [(n, C.c_int) for n in "iso shutter ap focal".split()]
L.ps_render_row.restype = C.POINTER(C.c_uint16)

W, H, OS = 640, 480, 8          # sensor size; scene oversampling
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
    s = np.where(d < 1100, star, s)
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

def sensor(scene, sx, sy, cfa, noise):
    """sx, sy in 1/OS px: scene content moves by +(sx, sy)"""
    img = np.zeros((FH, FW))
    for py in (0, 1):
        for px in (0, 1):
            c = scene[color(cfa, py, px)]
            img[py::2, px::2] = c[(MARGIN + py) * OS - sy::2 * OS, (MARGIN + px) * OS - sx::2 * OS][:FH // 2, :FW // 2]
    img = BLACK + img * 10000
    if noise: img = img + rng.normal(0, 1, img.shape) * np.sqrt(8 ** 2 + (img - BLACK) * noise)
    return np.clip(np.round(img), 0, 16383).astype(np.uint16)

def pack(img):
    """14-bit, as written by the raw EDMAC"""
    bits = ((img[..., None] >> np.arange(13, -1, -1)) & 1).astype(np.uint8)
    b = np.packbits(bits.reshape(img.shape[0], -1), axis=1)
    return b.reshape(-1, 2)[:, ::-1].tobytes()

def truth(scene, p, cfa):
    out = np.zeros((p.h * 2, p.w * 2))
    for y in range(2):
        for x in range(2):
            # centre of output pixel = X/2 - 1/4 sensor pixels
            c = scene[color(cfa, y, x)]
            out[y::2, x::2] = c[(MARGIN + p.y0) * OS + y * OS // 2 - OS // 4::OS, (MARGIN + p.x0) * OS + x * OS // 2 - OS // 4::OS][:p.h, :p.w]
    return BLACK + out * 10000

def render(g, plan, bufs):
    mem = C.create_string_buffer(L.ps_render_mem(C.byref(g), len(bufs)) + 64)
    r = C.create_string_buffer(4096)
    ptrs = (C.c_void_p * len(bufs))(*[C.addressof(b) for b in bufs])
    L.ps_render_init(r, C.byref(g), C.byref(plan), ptrs, len(bufs), mem)
    rows = []
    for y in range(plan.h * 2):
        rows.append(np.ctypeslib.as_array(L.ps_render_row(r, y), (plan.w * 2,)).copy())
    return np.array(rows)

def psnr(a, b): return 10 * np.log10(10000 ** 2 / np.mean((a - b) ** 2))

def cells_of(g, buf):
    px = (C.c_uint16 * (512 * 384))()
    c = Cells(0, 0, C.addressof(px)); c.keep = px
    L.ps_extract_cells(C.byref(g), buf, C.byref(c))
    return c

def run(scene, cfa, n, noise, taps, dither="random", known=False, seed=0):
    g = Geom(FW, FH, FW // 8 * 14, 0, 0, FW, FH, cfa)
    global rng
    rng = np.random.default_rng(7 + seed)
    tried = n
    if dither == "random":
        sh = [(0, 0)] + [tuple(rng.integers(-20 * OS, 20 * OS, 2)) for _ in range(n - 1)]
    elif dither in ("drift", "selected"):
        # slow random walk, like a stabilizer that wanders; optionally pick frames like the camera does
        walk = np.cumsum(rng.normal(0, 0.35 * OS, (400, 2)), 0)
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
    else:
        sh = [(0, 0)] * n
    raws = [sensor(scene, int(x), int(y), cfa, noise) for x, y in sh]
    bufs = [C.create_string_buffer(pack(r), len(pack(r))) for r in raws]
    ref = cells_of(g, bufs[0])
    est, worst = (Shift * n)(), 0
    for k in range(1, n):
        cur = cells_of(g, bufs[k])
        assert L.ps_register(C.byref(ref), C.byref(cur), C.byref(est[k])), "registration failed %r" % (sh[k],)
        worst = max(worst, abs(est[k].dx / 256 - sh[k][0] / OS), abs(est[k].dy / 256 - sh[k][1] / OS))
    if known:
        for k in range(n): est[k].dx, est[k].dy = int(sh[k][0] * 256 / OS), int(sh[k][1] * 256 / OS)
    plan = Plan()
    assert L.ps_make_plan(C.byref(g), est, n, taps, C.byref(plan))
    for Y in range(4):
        for X in range(4):
            t = [plan.tap[Y][X][i] for i in range(taps)]
            assert sum(i.w for i in t) == 8192
            for i in t: assert color(cfa, i.dj, i.di) == color(cfa, Y, X), "colour mixup"
    out = render(g, plan, bufs)
    return psnr(out, truth(scene, plan, cfa)), worst, plan, out, tried

def job(args, seed):
    q, e, p, _, tried = run(SCENE, *args, seed=seed)
    return q, e, p.worst / 256, p.noise_pct, tried

def main():
    # pack/unpack
    img = rng.integers(0, 16384, (4, 64)).astype(np.uint16)
    b = C.create_string_buffer(pack(img[:1])); d = (C.c_int16 * 64)()
    L.ps_unpack_line(b, 64, d); assert list(d) == list(img[0])
    o = C.create_string_buffer(112); L.ps_pack_line_dng(img[0].ctypes.data, 64, o)
    assert o.raw == np.packbits(((img[0][:, None] >> np.arange(13, -1, -1)) & 1).astype(np.uint8)).tobytes()

    global SCENE
    SCENE = make_scene()
    cases = {"1 frame": (RGGB, 1, .5, 6), "16 frames, no motion": (RGGB, 16, .5, 6, "none")}
    for noise in (.5, 5):
        for t in (4, 6, 8): cases["16 frames, %d taps, noise %g" % (t, noise)] = (RGGB, 16, noise, t)
    cases["16 frames, 6 taps, true shifts"] = (RGGB, 16, .5, 6, "random", True)
    for n in (4, 8, 16):
        cases["%d frames, drift, first come" % n] = (RGGB, n, .5, 6, "drift")
        cases["%d frames, drift, selected" % n] = (RGGB, n, .5, 6, "selected")
    cases["GRBG"] = (GRBG, 16, .5, 6)
    print("%-32s %s" % ("case", "PSNR (mean of 3)  shift err  worst gap  noise  frames tried"))
    res = {}
    with multiprocessing.get_context("fork").Pool(min(4, os.cpu_count())) as pool:
        jobs = [(c, s) for c in cases.values() for s in range(3)]
        done = pool.starmap(job, jobs, chunksize=1)
    for i, name in enumerate(cases):
        r = np.mean(done[3*i:3*i+3], 0); res[name] = r[0]
        print("%-32s %8.1f dB %13.3f px %7.2f px %5d%% %8d" % (name, r[0], r[1], r[2], r[3], r[4]))
    assert max(d[1] for d in done) < 0.12, "poor registration"
    assert res["16 frames, 6 taps, noise 0.5"] > res["1 frame"] + 8
    assert abs(res["16 frames, no motion"] - res["1 frame"]) < 1.5, "gain must come from motion"
    for n in (4, 8, 16):
        assert res["%d frames, drift, selected" % n] > res["%d frames, drift, first come" % n]
    _, _, p, out, _ = run(SCENE, GRBG, 16, 0.5, 6)

    # featureless scene must be refused, not fused with garbage
    g = Geom(FW, FH, FW // 8 * 14, 0, 0, FW, FH, RGGB)
    flat = [np.clip(rng.normal(6000, 10, (FH, FW)), 0, 16383).astype(np.uint16) for _ in range(2)]
    c = [cells_of(g, C.create_string_buffer(pack(f))) for f in flat]
    assert not L.ps_register(C.byref(c[0]), C.byref(c[1]), C.byref(Shift())), "flat scene accepted"

    # DNG
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(tmp, "t.dng")
    cm = (C.c_int32 * 18)(6602, 10000, -841, 10000, -939, 10000, -4472, 10000, 12458, 10000, 2247, 10000, -975, 10000, 2039, 10000, 6148, 10000)
    info = DngInfo(p.w * 2, p.h * 2, BLACK, 15000, GRBG, C.addressof(cm), b"Canon EOS M2", 100, 10000, 56, 22)
    hdr = C.create_string_buffer(1024); L.ps_dng_header(C.byref(info), hdr)
    with open(path, "wb") as f:
        f.write(hdr.raw)
        line = C.create_string_buffer(p.w * 2 // 8 * 14)
        for row in out:
            row = np.ascontiguousarray(row); L.ps_pack_line_dng(row.ctypes.data, len(row), line); f.write(line.raw)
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
