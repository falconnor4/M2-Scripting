#!/usr/bin/env python3
"""The whole thing: simulated handheld photos -> CR2 files -> simulated camera running the real module -> DNG and JPEG."""
import os, struct, subprocess, sys, tempfile
from test_hand import *
import test_cr2
BX, BY = 72, 52

def make(a):
    k, m, d = a
    rng = np.random.default_rng(5); scene = make_scene(rng, (H + 80) * OS, (W + 80) * OS); rng = np.random.default_rng(100 + k)
    img = np.clip(rng.normal(B, 8, (H + BY, W + BX)), 0, 16383).astype(np.uint16)
    img[BY:, BX:] = shoot(scene, m, rng, .5, 0, None, 1)
    open("%s/%d.cr2" % (d, k), "wb").write(test_cr2.cr2(img, (1, 640, 632), 2, (BX, BY, W + BX, H + BY), date=b"2024:05:31 23:59:%02d\0" % (50 + k // 4), orient=6))

if __name__ == "__main__":
    d = sys.argv[2] if len(sys.argv) > 2 else tempfile.mkdtemp()
    rng = np.random.default_rng(42)
    mot = [np.array([rng.uniform(-25, 25), rng.uniform(-25, 25), np.radians(rng.uniform(-.4, .4)), rng.uniform(-.004, .004), rng.uniform(-.004, .004)]) for _ in range(8)]
    with multiprocessing.get_context("fork").Pool(4) as p: p.map(make, [(k, m, d) for k, m in enumerate(mot)], chunksize=1)
    subprocess.check_call(["qemu-arm", "-cpu", "arm946", sys.argv[1], d, d])
    import rawpy
    raw = rawpy.imread(d + "/PSH_0001.DNG"); img = raw.raw_image.copy()
    scene = make_scene(np.random.default_rng(5), (H + 80) * OS, (W + 80) * OS)
    class O: x0, y0, w, h = 8 + 0, 4, img.shape[1] // 2, img.shape[0] // 2
    O.x0 = ((BX + 4 + 7) & ~7) - BX; O.y0 = ((BY + 4 + 1) & ~1) - BY
    best = max((psnr(img, truth(scene, m, O, 2)), k) for k, m in enumerate(mot))
    print("DNG %dx%d, black %s, white %s, flip %d: %.1f dB, reference is photo %d" % (img.shape[1], img.shape[0], raw.black_level_per_channel[0], raw.white_level, raw.sizes.flip, *best))
    assert best[0] > 34.5 and raw.sizes.flip == 6
    j = Image.open(d + "/PSH_0001.JPG"); j.load(); print("JPEG", j.size, "orientation", j.getexif().get(0x112)); assert j.size == img.shape[::-1] and j.getexif().get(0x112) == 6
    a, b = (np.asarray(Image.open(d + "/PSH_000%d.JPG" % k)).astype(float) for k in (1, 8)); p = 10 * np.log10(65025 / np.mean((a - b) ** 2))
    print("JPEG made of bands by the camera's hardware: %.1f dB from our own" % p); assert a.shape == b.shape and p > 34 and Image.open(d + "/PSH_0008.JPG").getexif().get(0x112) == 6
    print("burst test OK")
