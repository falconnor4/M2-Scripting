# M2-Scripting
My magic lantern scripts for my EOS M2

## pixshift: pixel shift using lens IS

Takes 16 to 32 raw LiveView frames, fuses them in camera, and saves one photo
with twice the width and height, as DNG, JPEG or both. With full-resolution
LiveView (5208x3478) that is about 10,400 x 6,900, or **72 MP**.

**Status: not yet run on a camera.** The image processing is tested on a
computer and under ARM emulation. The camera-side code runs against a simulated
camera (vsync, memory, card, menus), which is only as good as its assumptions.

### How it works

Real pixel shift moves the image by exact steps. Magic Lantern has no known way
to position the lens stabilizer: it can only be started and stopped with
half-shutter. So this module works the other way around:

1. Hold half-shutter so IS runs and drifts; restart it if the image parks.
2. Measure each frame's shift against the first one, at the top, centre and
   bottom, as the image also moves while a frame is being read out.
3. Keep only frames that land between the samples already collected. If they
   don't fit in memory, they go to a temporary file on the card.
4. Fuse in strips. Within a strip, frames differ by a plain shift, so the filter
   weights repeat every 4x4 output pixels: 16 small integer filters, solved once.

### Use

1. Crop mood: *Crop mode* 1:1, preset *Full-Res LV*, for 72 MP. Any other 1:1
   preset works too, with fewer megapixels and much faster; try one first.
2. LiveView, M mode, **manual focus**, Dual ISO off, fast shutter if possible.
3. **Tripod**, or the camera resting on something solid, and a still subject.
   Lens with IS switched on. Handheld does not work: hands also rotate the
   camera, and only shifts are corrected.
4. For 16 frames, leave 700 MB free on the card (1.3 GB for 32).
5. *Shoot > Pixel shift > Take picture*. SET, MENU or PLAY cancels. The first
   beep means that capture is done and the camera may be moved; keep it switched
   on until the second one.

RAW video, half-shutter zoom and Silent Picture get in the way. They are
switched off while the module runs, and restored at the end.

The message at the end shows the largest gap between an output pixel and a real
sample. Under 0.5 px is good; near 1 px means the lens hardly moved. If the lens
detects the tripod and holds still, compare *IS dither: Hold* and *Pulse*.

JPEG uses the white balance set in Canon menus; with auto (or custom) white
balance, the module picks a colour temperature itself. It has its own colours
and tone curve, so it will not look the same as Canon's JPEG.

### Limits

- Moving subjects ghost.
- Why not 3x: tried in simulation. It was 1 dB better than an enlarged 2x photo
  with clean frames, and no better with noisy ones. The size of the pixels blurs
  away anything finer.
- It cannot recover detail the lens does not resolve.
- **Focus pixels are not removed** and may show up as faint dots. The usual maps
  do not fit the 2x photo. "Save source frames" is the way around it for now.
- Canon's JPEG hardware is not used. Its functions have not been located in the
  M2 firmware, and calling a wrong address can crash the camera.

### Build and test

    ./build.sh /path/to/magic-lantern-source   # needs gcc-arm-none-eabi, docutils
    tests/run_tests.sh                         # needs numpy, Pillow; rawpy and qemu-arm optional

Build against the source of the Magic Lantern version on your card: the module
API is version 7 in the older `crop_rec_4k` tree and 8 in
`magiclantern_simplified`, and the module compiles with both. Older trees also
need Python 2 and Mercurial. Copy
`out/pixshift.mo` to `ML/MODULES`, then enable it in the Modules menu.

`tests/run_tests.sh quick` skips the image quality simulation. Its results (PSNR
against the true 2x image, mean of 2 runs):

| Case | PSNR |
|---|---|
| 1 frame | 28.0 dB |
| 16 frames, no motion | 27.7 dB |
| 16 frames, drifting, first 16 taken | 40.3 dB |
| 16 frames, drifting, picked by the module | 45.8 dB |
| 32 frames, drifting, picked by the module | 48.2 dB |

The simulated lens is perfectly sharp, so expect a smaller gain in practice.
