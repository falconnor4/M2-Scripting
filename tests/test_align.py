#!/usr/bin/env python3
"""Alignment of scenes that are difficult: where there's hardly anything to see, frames must still be aligned,
and wrong results must not be accepted. Error in px (mean/worst) where the scene has detail."""
import multiprocessing, sys
from test_hand import *

KINDS = {"normal": (.1, 4), "sky": (.6, 4), "corner": (.3, 4), "dark": (.12, 4), "lowcontrast": (.15, 2), "flat": (9, 0), "pattern": (.6, 0)}  # largest mean error, frames needed

def scene_of(kind, rng):
    h, w = (H + 80) * OS, (W + 80) * OS; t = make_scene(rng, h, w); y, x = np.mgrid[0:h, 0:w].astype(np.float32); s = t[0].shape; y, x = y[:s[0], :s[1]], x[:s[0], :s[1]]
    return {"normal": lambda c: c, "sky": lambda c: np.where(y < h * .75, .6, c), "corner": lambda c: np.where(y + x < (h + w) * .72, .5, c),
            "dark": lambda c: c * .02, "lowcontrast": lambda c: .3 + .04 * (c - .3), "flat": lambda c: np.full_like(c, .35),
            "pattern": lambda c: .35 + .25 * ((np.sin(x * 2 * np.pi / (90 * OS)) > 0) ^ (np.sin(y * 2 * np.pi / (70 * OS)) > 0))}[kind], t

def job(a):
    kind, seed = a; rng = np.random.default_rng(seed); f, sc = scene_of(kind, rng); sc = [f(c).astype(np.float32) for c in sc]; n = 5
    mot = [np.array([rng.uniform(-15, 15), rng.uniform(-15, 15), np.radians(rng.uniform(-.2, .2)), rng.uniform(-.002, .002), rng.uniform(-.002, .002)]) for _ in range(n)]
    s = Set(); s.g = Geom(W, H, W // 8 * 14, 0, 0, W, H, RGGB); s.black = B; s.white = 15000; s.n = n
    line = (C.c_int16 * (2 * W))(); mem = C.create_string_buffer(20 * 96 * 80 * 4); keep = []; res = []
    for k in range(n):
        b = C.create_string_buffer(pack(shoot(sc, mot[k], rng, .5, 0, None, 1 + rng.uniform(-.02, .02)))); m = C.create_string_buffer(L.pt_map_size(C.byref(s.g))); keep += [b, m]
        s.data[k] = C.addressof(b); s.lines[k] = H; s.map[k].px = C.addressof(m)
        L.pt_make_map(C.byref(s.g), b, B, C.byref(s.map[k]), line); L.pt_align(C.byref(s), k, b, mem)
        if not k or not s.usable[k]: continue
        gy, gx = np.mgrid[20:H - 20:42, 20:W - 20:58].astype(float); u = (2 * gx - W) / W; v = (2 * gy - H) / H; A = np.stack([u * 0 + 1, u, v, u * u, u * v, v * v], -1)
        ty, tx = scene_pos(mot[0], gy, gx); dx, dy = [(A @ np.array(s.warp[k].c[i])).reshape(gx.shape) / 256 for i in (0, 1)]; py, px = scene_pos(mot[k], gy + dy, gx + dx)
        ey, ex = py - ty, px - tx
        if kind == "pattern":       # a whole period away is the same picture; print it, but judge the rest
            print("  pattern %d, frame %d: moved by %.0f, %.0f px too much" % (seed, k, ex.mean(), ey.mean()), flush=True)
            i, j = np.round(ex / 45), np.round(ey / 35); ex = ex - i * 45; ey = ey - j * 35; ex = ex + 99 * ((i + j) % 2)
        e = np.hypot(ey, ex); e = e[{"sky": (ty + 40) > (H + 80) * .75, "corner": ty + tx + 80 > (H + W + 160) * .72}.get(kind, e >= 0)]; res.append((np.sqrt((e ** 2).mean()), e.max()))
    limit, need = KINDS[kind]
    return kind, seed, res, len(res) >= need and all(r[0] < limit for r in res)

if __name__ == "__main__":
    bad = 0
    with multiprocessing.get_context("fork").Pool(4) as p:
        for kind, seed, res, ok in p.imap(job, [(k, s) for k in KINDS for s in ((1, 2) if k != "pattern" else (1, 2, 4, 5, 6))], chunksize=1):
            print("%-12s %d: %d/4 aligned  %s  %s" % (kind, seed, len(res), " ".join("%.2f/%.2f" % r for r in res), "" if ok else "BAD"), flush=True); bad += not ok
    print("alignment OK" if not bad else "alignment FAILED"); sys.exit(bad > 0)
