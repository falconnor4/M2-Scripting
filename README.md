# M2-Scripting
My magic lantern scripts for my EOS M2

## pixshift: pixel shift using lens IS

Takes up to 16 raw LiveView frames, fuses them in camera, and saves one DNG
with twice the width and height.

**Status: not yet run on a camera.** The image processing is tested on a
computer and under ARM emulation; the camera-side code has only been compiled.

### How it works

Real pixel shift moves the image by exact steps. Magic Lantern has no known way
to position the lens stabilizer: it can only be started and stopped with
half-shutter. So this module works the other way around:

1. Hold half-shutter so IS runs and drifts; restart it if the image parks.
2. Measure each frame's shift against the first one.
3. Keep only frames that land between the samples already collected.
4. Fuse. Every frame differs by a plain shift, so the filter weights repeat
   every 4x4 output pixels: 16 small integer filters, solved once.

### Use

1. 1:1 crop preset, LiveView, M mode, **manual focus**, fast shutter (1/200 or
   faster is a good start), fixed white balance.
2. Lens with IS switched on. Tripod; still subject. Lenses that detect a tripod
   may hold the image too still: try *IS dither: Pulse*, or go handheld.
3. **Turn off Silent Picture**, which also reacts to half-shutter.
4. *Shoot > Pixel shift > Take picture*. SET, MENU or PLAY cancels.

The message at the end shows the largest gap between an output pixel and a real
sample. Under 0.5 px is good; near 1 px means the lens hardly moved.
"Save source frames" keeps the originals for fusing on a computer.

### Limits

- Moving subjects ghost. Rotation (handheld) is not corrected.
- It fuses LiveView frames, so a 1:1 crop covers only part of the sensor.
- It cannot recover detail the lens does not resolve.
- Focus pixels are not removed, and the usual focus pixel maps do not fit the
  2x DNG. "Save source frames" is the way around it.
- White balance in the DNG is a fixed daylight value; set it in your editor.

### Build and test

    ./build.sh /path/to/magic-lantern-source   # needs gcc-arm-none-eabi, docutils
    tests/run_tests.sh                         # needs numpy; rawpy and qemu-arm optional

Build against the source of the Magic Lantern version on your card: the module
API is version 7 in the older `crop_rec_4k` tree and 8 in
`magiclantern_simplified`, and the module compiles with both. Older trees also
need Python 2 and Mercurial. Copy
`out/pixshift.mo` to `ML/MODULES`, then enable it in the Modules menu.

Simulated results (PSNR against the true 2x image, mean of 3 runs):

| Case | PSNR |
|---|---|
| 1 frame | 26.3 dB |
| 16 frames, no motion | 25.9 dB |
| 16 frames, drifting, first 16 taken | 37.5 dB |
| 16 frames, drifting, picked by the module | 42.4 dB |

The simulated lens is perfectly sharp, so expect a smaller gain in practice.
