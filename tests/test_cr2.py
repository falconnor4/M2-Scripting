#!/usr/bin/env python3
"""CR2 reader (ps_cr2.c) on synthetic files; another decoder (imagecodecs) confirms that the files are what we think."""
import ctypes as C, numpy as np, os, struct, subprocess, sys, tempfile
here = os.path.dirname(os.path.abspath(__file__)); tmp = tempfile.mkdtemp(); so = os.path.join(tmp, "c.so")
subprocess.check_call(["gcc", "-O2", "-fno-strict-aliasing", "-shared", "-fPIC", "-fsanitize=undefined", "-fno-sanitize-recover", "-o", so] + [os.path.join(here, "../pixshift", f) for f in ("ps_core.c", "ps_cr2.c")])
L = C.CDLL(so)

def huff():     # category codes: short for small ones, all 15 lengths valid
    lens = {5: 3, 4: 3, 6: 3, 3: 3, 7: 3, 2: 4, 8: 4, 1: 5, 9: 5, 0: 6, 10: 6, 11: 7, 12: 8, 13: 12, 14: 13}
    order = sorted(lens, key=lambda c: (lens[c], c)); counts = [sum(l == i for l in lens.values()) for i in range(1, 17)]
    code, prev, codes = 0, 0, {}
    for c in order: code <<= lens[c] - prev; prev = lens[c]; codes[c] = (code, lens[c]); code += 1
    return counts, order, codes

def encode(img, slices, comps):
    H, W = img.shape; n, w1, w2 = slices; cols = [img[:, i * w1:(i + 1) * w1].ravel() for i in range(n)] + [img[:, n * w1:].ravel()]
    # JPEG has half of the lines when there are 4 components, as in some Canon cameras
    s = np.concatenate(cols).astype(int); jh = H; jwide = W; s = s.reshape(jh, jwide // comps, comps)
    pred = np.empty_like(s); pred[:, 1:] = s[:, :-1]; pred[1:, 0] = s[:-1, 0]; pred[0, 0] = 1 << 13
    d = (s - pred).ravel(); cat = np.where(d == 0, 0, np.floor(np.log2(np.maximum(abs(d), 1))).astype(int) + 1)
    counts, order, codes = huff(); acc = 0; nb = 0; out = bytearray()
    for v, c in zip(d.tolist(), cat.tolist()):
        code, l = codes[c]; acc = (acc << (l + c)) | (code << c) | ((v if v >= 0 else v + (1 << c) - 1) if c else 0); nb += l + c
        while nb >= 8:
            nb -= 8; b = acc >> nb & 255; out.append(b)
            if b == 255: out.append(0)
        acc &= (1 << nb) - 1
    if nb: b = (acc << (8 - nb) | ((1 << (8 - nb)) - 1)) & 255; out.append(b); out += b"\0" if b == 255 else b""
    tab = b"".join(bytes([i]) + bytes(counts) + bytes(order) for i in (0, 1))
    head = b"\xff\xd8\xff\xc4" + struct.pack(">H", 2 + len(tab)) + tab
    head += b"\xff\xc3" + struct.pack(">HBHHB", 8 + 3 * comps, 14, jh, jwide // comps, comps) + b"".join(bytes([i + 1, 0x11, 0]) for i in range(comps))
    head += b"\xff\xda" + struct.pack(">HB", 6 + 2 * comps, comps) + b"".join(bytes([i + 1, (i & 1) << 4]) for i in range(comps)) + b"\1\0\0"
    return head + bytes(out) + b"\xff\xd9"

def cr2(img, slices, comps, border, model=b"Canon EOS M2\0", wb=(2170, 1024, 1024, 1610), date=b"2024:05:31 23:59:58\0", orient=1):
    H, W = img.shape; jpg = encode(img, slices, comps); buf = bytearray(b"II*\0\x10\0\0\0CR\2\0\0\0\0\0")
    def ifd(tags, next_=0):
        pos = len(buf) + 2 + 12 * len(tags) + 4; ent = b""; ext = b""
        for t, ty, v in sorted(tags, key=lambda x: x[0]):
            raw = v if isinstance(v, bytes) else struct.pack("<%d%s" % (len(v), {3: "H", 4: "I", 5: "I"}[ty]), *v); cnt = len(raw) // {1: 1, 2: 1, 3: 2, 4: 4, 5: 8, 7: 1}[ty]
            if len(raw) <= 4: ent += struct.pack("<HHI", t, ty, cnt) + raw.ljust(4, b"\0")
            else: ent += struct.pack("<HHII", t, ty, cnt, pos + len(ext)); ext += raw + b"\0" * (len(raw) & 1)
        at = len(buf); buf.extend(struct.pack("<H", len(tags)) + ent + struct.pack("<I", next_) + ext); return at
    # order: IFD0 must be at 16
    cd = [0] * 1313; cd[0] = 10; cd[63:67] = wb
    def build(p):
        del buf[16:]
        ifd([(0x100, 3, [W]), (0x101, 3, [H]), (0x10F, 2, b"Canon\0"), (0x110, 2, model), (0x112, 3, [orient]), (0x8769, 4, [p[0]])], 0)
        r = [0] * 4
        mn = ifd([(0x10, 4, [0x80000355]), (0xE0, 3, [34, W, H, 1, 1, border[0], border[1], border[2] - 1, border[3] - 1, 0, 0, 0, 0, 0, 0, 0, 0]), (0x4001, 3, cd)])
        size = len(buf) - mn
        r[0] = len(buf); ifd([(0x829A, 5, [1, 200]), (0x829D, 5, [56, 10]), (0x8827, 3, [400]), (0x9003, 2, date), (0x920A, 5, [22, 1]), (0x927C, 7, b"")])
        # patch the maker note entry to point at the IFD
        n = struct.unpack_from("<H", buf, r[0])[0]
        for i in range(n):
            e = r[0] + 2 + i * 12
            if struct.unpack_from("<H", buf, e)[0] == 0x927C: struct.pack_into("<II", buf, e + 4, size, mn)
        r[1] = len(buf); ifd([(0x103, 3, [6]), (0x111, 4, [p[2]]), (0x117, 4, [len(jpg)]), (0xC5D8, 4, [1]), (0xC5E0, 4, [1]), (0xC640, 3, list(slices))])
        r[2] = len(buf); struct.pack_into("<I", buf, 12, p[1]); return r
    build(build([0, 0, 0])); buf.extend(jpg); return bytes(buf)

class Cr2(C.Structure): _fields_ = [(n, C.c_int) for n in "width height x1 y1 x2 y2 slices slice_w last_w".split()] + [("offset", C.c_uint32), ("size", C.c_uint32)] + \
    [(n, C.c_int) for n in "time iso shutter ap focal orient gr gb".split()]
RD = C.CFUNCTYPE(C.c_int, C.c_void_p, C.POINTER(C.c_uint8), C.c_int)
class In(C.Structure): _fields_ = [("read", RD), ("ctx", C.c_void_p), ("buf", C.c_void_p), ("size", C.c_int)]

def decode(data, chunk):
    c = Cr2()
    if not L.ps_cr2_parse(data, min(len(data), 262144), C.byref(c)): return None, c
    pos = [c.offset]
    def rd(ctx, p, n): b = data[pos[0]:pos[0] + n]; C.memmove(p, b, len(b)); pos[0] += len(b); return len(b)
    cb = RD(rd); buf = C.create_string_buffer(chunk); inp = In(cb, None, C.addressof(buf), chunk)
    fr = np.zeros((c.height, c.width // 8 * 14 + 0), np.uint8); work = C.create_string_buffer(32768)
    if not L.ps_cr2_decode(C.byref(c), C.byref(inp), fr.ctypes.data_as(C.c_void_p), work, None): return None, c
    out = np.zeros((c.height, c.width), np.int16)
    for y in range(c.height): L.ps_unpack_line(fr[y].ctypes.data_as(C.c_void_p), c.width, out[y].ctypes.data_as(C.c_void_p))
    return out, c

if __name__ == "__main__":
  rng = np.random.default_rng(1)
  for comps, slices in ((2, (2, 176, 192)), (4, (1, 256, 288)), (2, (0, 0, 544))):
      H, W = 360, 544; y, x = np.mgrid[0:H, 0:W]
      img = np.clip(4000 + 2000 * np.sin(x / 31) + 1500 * np.cos(y / 17) + rng.normal(0, 60, (H, W)), 0, 16383).astype(np.uint16); img[50:60, 100:300] = 16383; img[60:70, 100:300] = 0; img[200] = 2048
      data = cr2(img, slices, comps, (72, 52, W, H), orient=6)
      for chunk in (512 * 1024, 977):
          out, c = decode(data, chunk); assert out is not None and (out == img).all(), "decoder"
      assert (c.x1, c.y1, c.x2, c.y2, c.iso, c.shutter, c.ap, c.focal, c.orient, c.gr, c.gb) == (72, 52, W, H, 400, 5000, 56, 22, 6, 8680, 6440), "metadata"
      for cut in (len(data) // 2, c.offset + 30): assert decode(data[:cut], 4096)[0] is None, "truncated file accepted"
      for i in range(200):        # damaged files must be survived
          d = bytearray(data[:c.offset + 3000] if i % 2 else data[:]); k = rng.integers(0, c.offset + 600) if i % 4 else rng.integers(0, len(d)); d[k] ^= 1 << rng.integers(0, 8)
          if i < 100 or i % 2: decode(bytes(d), 4096)
      try:                    # is our encoder right? ask an independent decoder
          import imagecodecs
          q = imagecodecs.ljpeg_decode(encode(img, slices, comps)).ravel(); n, w1, w2 = slices; o = 0
          for k in range(n + 1):
              w = w2 if k == n else w1
              assert (q[o:o + w * H].reshape(H, w) == img[:, k * w1:k * w1 + w]).all(), "encoder"
              o += w * H
          print("independent decoder agrees")
      except ImportError: pass
  print("CR2 OK")
