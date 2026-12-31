#!/usr/bin/env python3
"""Handheld fusion (ps_tiles.c) on simulated photos: rotation, perspective, distortion, moving object."""
import ctypes as C, numpy as np, os, sys, subprocess, tempfile, multiprocessing
from PIL import Image
here = os.path.dirname(os.path.abspath(__file__)); tmp = tempfile.mkdtemp()
so = os.path.join(tmp, "t.so")
subprocess.check_call(["gcc", "-O2", "-fno-strict-aliasing", "-shared", "-fPIC", "-o", so] + os.environ.get("DEFS", "").split() + [os.path.join(here, "../pixshift", f) for f in ("ps_core.c", "ps_tiles.c", "ps_jpeg.c")])
L = C.CDLL(so)
OS, W, H, B = 4, 1200, 880, 2048
RGGB = 0x02010100
class Geom(C.Structure): _fields_ = [(n, C.c_int) for n in "width height pitch x1 y1 x2 y2 cfa".split()]
class Map(C.Structure): _fields_ = [("w", C.c_int), ("h", C.c_int), ("px", C.c_void_p)]
class Warp(C.Structure): _fields_ = [("c", C.c_float * 6 * 2), ("windows", C.c_int), ("err", C.c_int)]
I16 = C.c_int * 16
class Set(C.Structure): _fields_ = [("g", Geom), ("black", C.c_int), ("white", C.c_int), ("out_white", C.c_int), ("n", C.c_int), ("ref", C.c_int), ("data", C.c_void_p * 16),
    ("first", I16), ("lines", I16), ("map", Map * 16), ("warp", Warp * 16), ("usable", I16), ("sharp", I16), ("gain", I16), ("offset", C.c_int)]
class Out(C.Structure): _fields_ = [(n, C.c_int) for n in "scale x0 y0 w h sharpen tile_w total rejected".split()] + [("raw", C.c_void_p), ("green", C.c_void_p), ("rb", C.c_void_p * 2)]

def make_scene(rng, h, w):
    f = np.fft.rfft2(rng.standard_normal((h, w)).astype(np.float32))
    r = np.hypot(np.fft.fftfreq(h)[:, None], np.fft.rfftfreq(w)[None]); r[0, 0] = 1
    t = np.fft.irfft2(f / r ** 1.2, s=(h, w)); s = 0.4 + 0.1 * t / t.std()
    y, x = np.mgrid[0:h, 0:w].astype(np.float32)
    for k in range(12):
        cx, cy = rng.uniform(0, w), rng.uniform(0, h); d = np.hypot(x - cx, y - cy)
        s = np.where(d < 500, 0.4 + 0.3 * np.sign(np.sin(40 * np.arctan2(y - cy, x - cx))), s)
    s = np.clip(s, .02, .95)
    out = []
    for g in (0.6 + .1 * np.sin(x / 700), 1.0, 0.7 + .1 * np.cos(y / 500)):
        c = np.cumsum(np.cumsum(np.pad(s * g, ((1, 0), (1, 0))), 0, dtype=np.float64), 1)
        out.append(((c[OS:, OS:] - c[:-OS, OS:] - c[OS:, :-OS] + c[:-OS, :-OS]) / OS ** 2).astype(np.float32))
    return out

def sample(c, y, x):        # positions in sensor px -> bilinear in the oversampled scene
    y = (y + 40) * OS; x = (x + 40) * OS
    iy, ix = np.floor(y).astype(int), np.floor(x).astype(int); fy, fx = (y - iy).astype(np.float32), (x - ix).astype(np.float32)
    iy = np.clip(iy, 0, c.shape[0] - 2); ix = np.clip(ix, 0, c.shape[1] - 2)
    return (c[iy, ix] * (1 - fx) + c[iy, ix + 1] * fx) * (1 - fy) + (c[iy + 1, ix] * (1 - fx) + c[iy + 1, ix + 1] * fx) * fy

def scene_pos(m, y, x):
    """where in the scene is sensor pixel (y,x) of a frame with camera motion m = (sx, sy, roll, yaw, pitch)"""
    u, v = (x - W / 2) / W, (y - H / 2) / W
    # lens distortion, then small rotation
    k = -0.04 * (u * u + v * v); u, v = u * (1 + k), v * (1 + k)
    r = m[2]; q = 1 + m[3] * u + m[4] * v
    a, b = (u * np.cos(r) - v * np.sin(r)) / q, (u * np.sin(r) + v * np.cos(r)) / q
    return b * W + H / 2 - m[1], a * W + W / 2 - m[0]

def shoot(scene, m, rng, noise, blur, thing, level):
    y, x = np.mgrid[0:H, 0:W].astype(np.float64); f = np.zeros((H, W), np.float32)
    for t in (np.linspace(-.5, .5, 7) * blur if blur else [0]):
        sy, sx = scene_pos(m, y, x)
        for c, py, px in ((0, 0, 0), (1, 0, 1), (1, 1, 0), (2, 1, 1)):
            f[py::2, px::2] += sample(scene[c], sy[py::2, px::2], sx[py::2, px::2] + t) / (7 if blur else 1)
    if thing is not None: f[300:380, 300 + thing:400 + thing] = 0.9
    f = f * 10000 * level; f = f + rng.normal(0, 1, f.shape) * np.sqrt(64 + f * noise)
    return np.clip(np.round(f + B), 0, 15000).astype(np.uint16)

def pack(img):
    p = img.reshape(H, -1, 8); bits = ((p[..., None] >> np.arange(13, -1, -1)) & 1).astype(np.uint8).reshape(H, -1)
    return np.packbits(bits, 1).reshape(H, -1, 2)[:, :, ::-1].tobytes()

def fuse(frames, scale, raw=True, jpg=False, noise0=8):
    s = Set(); s.g = Geom(W, H, W // 8 * 14, 0, 0, W, H, RGGB); s.black = B; s.white = 15000; s.n = len(frames)
    keep = [C.create_string_buffer(pack(f)) for f in frames]; size = L.pt_map_size(C.byref(s.g))
    line = (C.c_int16 * (2 * W))(); mem = C.create_string_buffer(21 * 192 * 160 * 2)
    for k, b in enumerate(list(keep)):
        s.data[k] = C.addressof(b); s.lines[k] = H
        m = C.create_string_buffer(size); keep += [m]; s.map[k].px = C.addressof(m)
        L.pt_make_map(C.byref(s.g), b, B, C.byref(s.map[k]), line); L.pt_align(C.byref(s), k, b, mem)
    L.pt_set_levels(C.byref(s), B, 15000, int(noise0 + .5)); lut = C.create_string_buffer(4096); L.pt_make_codes(C.byref(s), lut)
    for b in keep[:len(frames)]: L.pt_encode(C.byref(s.g), b, b, lut)
    n = L.pt_prepare(C.byref(s))
    o = Out(); L.pt_out_init(C.byref(s), C.byref(o), scale); w, h = o.w * scale, 16 * scale
    bufs = [np.zeros((h, w), np.uint16), np.zeros((h, w), np.uint16), np.zeros((h // 2, w // 2), np.uint16), np.zeros((h // 2, w // 2), np.uint16)]
    if raw: o.raw = bufs[0].ctypes.data
    if jpg: o.green = bufs[1].ctypes.data; o.rb[0] = bufs[2].ctypes.data; o.rb[1] = bufs[3].ctypes.data
    tm = C.create_string_buffer(10240); L.pt_init_mem(C.byref(o), tm); res = [[], [], [], []]
    for y in range(0, o.h, 16):
        L.pt_render_band(C.byref(s), C.byref(o), y, tm)
        for i, q in enumerate(bufs): L.pt_decode_row(C.byref(s), C.c_void_p(q.ctypes.data), q.size); res[i].append(q.copy())
    s.keep = keep
    return s, o, n, [np.concatenate(r) for r in res]

def truth(scene, m, o, S, plane=None, half=False):
    d = 2 if half else 1; n = S / d
    y = (np.arange(int(o.h * n)) + .5) / n - .5 + o.y0; x = (np.arange(int(o.w * n)) + .5) / n - .5 + o.x0
    sy, sx = scene_pos(m, y[:, None] + 0 * x[None], x[None] + 0 * y[:, None])
    if plane is not None: return B + 10000 * sample(scene[plane], sy, sx)
    out = np.zeros(sy.shape)
    for c, py, px in ((0, 0, 0), (1, 0, 1), (1, 1, 0), (2, 1, 1)): out[py::2, px::2] = sample(scene[c], sy[py::2, px::2], sx[py::2, px::2])
    return B + 10000 * out

def psnr(a, b, d=24): e = (a.astype(float) - b)[d:-d, d:-d]; return 10 * np.log10(10000 ** 2 / np.mean(e ** 2))

def job(a):
    name, n, scale, noise, roll, tilt, opt = a
    rng = np.random.default_rng(5); scene = make_scene(rng, (H + 80) * OS, (W + 80) * OS); rng = np.random.default_rng(11 + n)
    mot = [np.array([rng.uniform(-25, 25), rng.uniform(-25, 25), np.radians(rng.uniform(-roll, roll)), rng.uniform(-tilt, tilt), rng.uniform(-tilt, tilt)]) for _ in range(n)]
    lev = [1 + (rng.uniform(-.03, .03) if "level" in opt else 0) for _ in range(n)]
    fr = [shoot(scene, mot[k], rng, noise, 6 if "blur" in opt and k == 0 else 0, (0, 60, 130, 210, 300, 350)[k % 6] if "move" in opt else None, lev[k]) for k in range(n)]
    s, o, used, (raw, g, r, b) = fuse(fr, scale, True, "jpg" in opt)
    m = mot[s.ref]; ref = truth(scene, m, o, scale); ref = B + (ref - B) * lev[s.ref]
    # alignment error over the image, against the true motion
    err = 0
    for y in range(40, H - 40, 200):
        for x in range(40, W - 40, 200):
            d = (C.c_int * 2 * 16)(); L.pt_displacement(C.byref(s), x, y, d)
            a0 = scene_pos(m, y, x)
            for k in range(n):
                if not s.usable[k] or k == s.ref: continue
                a1 = scene_pos(mot[k], y + d[k][1] / 256, x + d[k][0] / 256); err = max(err, np.hypot(a1[0] - a0[0], a1[1] - a0[1]))
    if "move" in opt:           # the object must be where it was in the reference, without ghosts
        t = (0, 60, 130, 210, 300, 350)[s.ref % 6]; y0, x0 = (np.array([300, 300 + t]) - [o.y0, o.x0]) * scale
        ref[y0:y0 + 80 * scale, x0:x0 + 100 * scale] = B + 9000
        extra = "%d%% rejected, object area %.1f dB" % (o.rejected * 100 / max(o.total, 1), psnr(raw[y0 - 40:y0 + 200, x0 - 700:x0 + 900] if x0 > 700 else raw[y0 - 40:y0 + 200, :x0 + 900], ref[y0 - 40:y0 + 200, x0 - 700:x0 + 900] if x0 > 700 else ref[y0 - 40:y0 + 200, :x0 + 900], 1))
    else: extra = "%d%% rejected" % (o.rejected * 100 / max(o.total, 1))
    if "jpg" in opt: extra += " G %.1f R %.1f B %.1f dB" % (psnr(g, truth(scene, m, o, scale, 1)), psnr(r, truth(scene, m, o, scale, 0, True)), psnr(b, truth(scene, m, o, scale, 2, True)))
    if name.startswith("handheld, 6"): Image.fromarray(np.clip((raw - 2048) / 40, 0, 255).astype(np.uint8)).save(os.path.join(tmp if len(sys.argv) < 2 else sys.argv[1], "hand.png"))
    return name, psnr(raw, ref), err, used, n, o.tile_w, s.ref, extra

if __name__ == "__main__":
    cases = [("1 frame", 1, 2, .5, 0, 0, ""), ("handheld, 4 frames", 4, 2, .5, .4, .004, ""), ("handheld, 6 frames", 6, 2, .5, .4, .004, "jpg"),
             ("handheld, 8 frames", 8, 2, .5, .4, .004, ""), ("handheld, 6 frames, noisy, 1% flicker", 6, 2, 5, .4, .004, "level"),
             ("handheld, 6 frames, 1.5 deg roll", 6, 2, .5, 1.5, .01, ""), ("moving object", 6, 2, .5, .4, .004, "move"), ("first frame blurred", 6, 2, .5, .4, .004, "blur"),
             ("same size, 1 frame", 1, 1, .5, 0, 0, "jpg"), ("same size, 6 frames", 6, 1, .5, .4, .004, "jpg")]
    with multiprocessing.get_context("fork").Pool(4) as p:
        for r in p.imap(job, cases, chunksize=1): print("%-40s %5.1f dB  worst alignment %.3f px  used %d/%d  tile %d  ref %d  %s" % r, flush=True)
