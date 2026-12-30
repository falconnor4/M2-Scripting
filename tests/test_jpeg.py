#!/usr/bin/env python3
"""JPEG encoder (ps_jpeg.c) compared with libjpeg, including the largest possible coefficients."""
import io, os, subprocess, tempfile
import numpy as np
from PIL import Image
here = os.path.dirname(os.path.abspath(__file__)); tmp = tempfile.mkdtemp(); exe = os.path.join(tmp, "j")
SRC = r"""
#include "ps_jpeg.h"
#include <stdio.h>
#include <stdlib.h>
int main(int c, char ** v)
{
    (void) c; int w = atoi(v[1]), h = atoi(v[2]), q = atoi(v[3]);
    uint8_t * p = malloc(w * h * 3 / 2); if (fread(p, 1, w * h * 3 / 2, stdin) != (size_t)(w * h * 3 / 2)) return 1;
    static struct ps_jpeg j; static uint8_t b[8192]; j.out = b; ps_jpeg_begin(&j, w, h, q);
    for (int y = 0; y < h; y += 16) for (int x = 0; x < w; x += 16)
    {
        ps_jpeg_mcu(&j, p + y * w + x, p + w * h + y / 2 * w / 2 + x / 2, p + w * h * 5 / 4 + y / 2 * w / 2 + x / 2, w);
        fwrite(b, 1, j.out - b, stdout); j.out = b;
    }
    ps_jpeg_end(&j); fwrite(b, 1, j.out - b, stdout); free(p); return 0;
}"""
open(tmp + "/j.c", "w").write(SRC)
subprocess.check_call(["gcc", "-O2", "-fno-strict-aliasing", "-fsanitize=address,undefined", "-fno-sanitize-recover", "-I" + here + "/../pixshift", "-o", exe, tmp + "/j.c", here + "/../pixshift/ps_jpeg.c", here + "/../pixshift/ps_core.c"])

rng = np.random.default_rng(1); w = h = 512; y, x = np.mgrid[0:h, 0:w]
extreme = np.zeros((h, w))              # sign patterns of the DCT basis
for by in range(0, h, 8):
    for bx in range(0, w, 8):
        a = np.cos((2 * np.arange(8)[:, None] + 1) * (by // 8 % 8) * np.pi / 16) * np.cos((2 * np.arange(8)[None] + 1) * (bx // 8 % 8) * np.pi / 16)
        extreme[by:by+8, bx:bx+8] = np.where((a >= 0) ^ ((bx // 64 + by // 64) % 2), 255, 0)
images = {"natural": 128 + 60 * np.sin(x / 9 + y / 31) + 40 * np.cos(y / 5) + rng.normal(0, 6, (h, w)),
          "noise": np.where((x // rng.integers(1, 8, (h, w))) % 2, 255, 0), "extreme": extreme, "white": np.full((h, w), 255.)}

def luma(d):
    im = Image.open(io.BytesIO(d)); im.draft("YCbCr", im.size); im = im if im.mode == "YCbCr" else im.convert("YCbCr") if im.mode != "L" else im
    a = np.asarray(im).astype(float); return a if a.ndim == 2 else a[:, :, 0]

for name, L in images.items():
    L = np.clip(np.round(L), 0, 255).astype(np.uint8); planes = L.tobytes() + L[::2, ::2].tobytes() + (255 - L[::2, ::2]).tobytes()
    for q in (50, 95):
        ours = subprocess.run([exe, str(w), str(h), str(q)], input=planes, stdout=subprocess.PIPE, check=True).stdout
        b = io.BytesIO(); Image.fromarray(L).save(b, "JPEG", quality=q)
        a, r = (10 * np.log10(65025 / max(np.mean((luma(d) - L) ** 2), .01)) for d in (ours, b.getvalue()))
        print("%-8s quality %d: %.2f dB, libjpeg %.2f dB" % (name, q, a, r)); assert a > r - .5
print("JPEG OK")
