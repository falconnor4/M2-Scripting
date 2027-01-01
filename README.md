# M2-Scripting
My magic lantern scripts for my EOS M2

## pixshift: higher resolution from several photos

Switch it on, take a photo as usual, and hold still for a moment. The module
takes a few more photos by itself, then fuses them in the background into one
with less noise, cleaner colour and up to twice the width and height
(**72 MP** instead of 18). Hands never hold still, and that is what makes it
work: each photo samples the scene at slightly different points.

**Status: experimental, never completed on a camera yet.** The first two versions
tried on one locked it up while the burst was being taken or saved; the battery had to
be removed and shots were lost. They held the shutter button by software and changed
drive mode and the AF button during the first photo. The next one did neither: it took
and saved all shots without a problem, but could not align them, and got so little memory
that Canon's decoder wasn't used. While this is being solved, details go to
`ML/SETTINGS/PSHIFT.LOG` and `PSHIFT.DBG` (this one has small grey versions of the photos). The image processing is tested on a computer
and under ARM emulation, the rest against a simulated camera. Try it on unimportant
photos, with a card that holds nothing else you need.

### Use

1. Copy `pixshift.mo` to `ML/MODULES`, enable it in the Modules menu, restart.
2. Canon menu: image quality **RAW** or **RAW+JPEG**. Only raw photos can be
   fused; the module makes the JPEG itself.
3. *Shoot > Pixel shift*: ON. This is remembered.
4. Take photos, in any photo mode, in one of two ways:
   - **Faster:** set Canon's drive mode to continuous, and hold the button for about 6
     shots. All shots of the burst are used, up to 16.
   - Or take a single photo and hold still. The module takes the others one by one, and
     waits for each to be saved, so this takes about 4 seconds per shot. Hands move a lot in that time. Manual focus helps, as
     the camera may focus again for each one.
5. The top of the screen shows how many shots are still being saved. Two seconds
   after the last one it starts fusing. The result is `PSH_0001.JPG` (and/or `.DNG`), next to your
   photos. **Half-press the shutter to interrupt it** at any time and shoot; it
   starts again later. MENU cancels.

| Setting | |
|---|---|
| Pixel shift | ON or OFF |
| Size | 18 MP (fast), or 72 MP (slow) |
| Save as | JPEG, RAW (a DNG file) or both |

*More options* has what normally needs no change:

| Setting | |
|---|---|
| Keep all shots | OFF: only the finished photo is kept. ON: also the shots it is made of |
| Shots per photo | For single photos. 4 is fast, 6 is good, 8 is slightly better |
| Sharpening | For JPEG |
| Combine later | ON: only takes the bursts; use *Combine last burst* when it suits you |
| Combine last burst | Do it now, or try again |
| Use Canon hardware | Canon's own hardware decodes the raw photos and encodes the JPEG. The screen is blank meanwhile, as LiveView needs the same hardware |
| Tripod mode | See below |

**One press gives one photo.** The shots of a burst (CR2, and JPG if there are
any) are deleted once the result is safely written. The first three times they are kept,
so that you can look at the results before anything is deleted. With *Save as* on JPEG,
that means no raw file is left: choose RAW or both if you want one. The shots stay
if fusing fails or is cancelled, and *Combine last burst* never deletes photos it
found by itself.

Bursts not yet fused are forgotten when the camera is switched off, but *Combine
last burst* finds the last one on the card.

**Speed.** Fusing 6 photos should take roughly 20 seconds for 18 MP and 40 seconds
for 72 MP, after they are saved.
These are estimates from counted instructions, not measured on a camera; the
message at the end shows the real times, with a + where Canon's hardware was used, and
`ML/SETTINGS/PSHIFT.LOG` how long each step took.

**If it doesn't work**, `ML/SETTINGS/PSHIFT.LOG` on the card says what happened. After
three interruptions by something other than you, it gives up and keeps the photos. If
the camera doesn't finish saving a burst, the module leaves it alone and says so. If the
camera hangs while using Canon's hardware for the first time, the module does without
it after the restart.

Not used in movie mode, bulb, Handheld Night Scene, HDR Backlight Control, with
exposures longer than 1 second, or together with ML's intervalometer or HDR
bracketing. The module doesn't change any camera settings.

### How it works

1. Each CR2 is decompressed (by the camera's lossless JPEG hardware) and compared to the first one in 20 windows. A smooth
   function fitted through these shifts covers movement, rotation, perspective
   and lens distortion. If there's something to see in a few windows only (blank sky),
   shift, rotation and scale are used instead. Windows that contradict the others are
   left out.
2. The sharpest photo becomes the reference; blurred ones are left out.
3. The picture is fused in small tiles, 16 lines high. Within a tile, photos
   differ by a plain shift, so a few integer filters are enough.
4. Tiles where something has moved are taken from the reference only.

### Tripod mode

Uses 16 to 32 silent raw LiveView frames, moved by the lens stabilizer, instead
of photos.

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

To use it:

1. Crop mood: *Crop mode* 1:1, preset *Full-Res LV*, for 72 MP. Any other 1:1
   preset works too, with fewer megapixels and much faster; try one first.
2. LiveView, M mode, **manual focus**, Dual ISO off, fast shutter if possible.
3. **Tripod**, or the camera resting on something solid, and a still subject.
   Lens with IS switched on. Not handheld: this mode only corrects shifts.
4. For 16 frames, leave 700 MB free on the card (1.3 GB for 32).
5. *Shoot > Pixel shift > More options > Tripod mode > Take picture*. SET, MENU or PLAY cancels. Don't move
   the camera until it says *rendering*.

RAW video, half-shutter zoom and Silent Picture get in the way. They are
switched off while the module runs, and restored at the end.

The message at the end shows the largest gap between an output pixel and a real
sample. Under 0.5 px is good; near 1 px means the lens hardly moved. If the lens
detects the tripod and holds still, compare *IS dither: Hold* and *Pulse*.

JPEG uses the white balance set in Canon menus; with auto (or custom) white
balance, the module picks a colour temperature itself. It has its own colours
and tone curve, so it will not look the same as Canon's JPEG.

Focus pixels are not removed in this mode and may show up as faint dots.

### Limits

- Moving subjects are not improved, and may leave traces when they are small or
  have little contrast.
- It cannot recover detail the lens does not resolve, or that is lost to motion
  blur. A fast shutter helps.
- Why not 3x: tried in simulation. It was 1 dB better than an enlarged 2x photo
  with clean frames, and no better with noisy ones. The size of the pixels blurs
  away anything finer.
- Lens IS can be switched on and off, but no way to *position* it was found in
  the firmware, so real pixel shift by exact steps is not possible.
- Canon's hardware is used through addresses found in firmware 1.0.3 for the EOS
  M2. The module checks the code there first, and does without if it's different.
- JPEGs have the module's own colours and tone curve, not Canon's picture styles.

### Build and test

    ./build.sh /path/to/magic-lantern-source   # needs gcc-arm-none-eabi, docutils
    tests/run_tests.sh                         # needs numpy, Pillow, rawpy; qemu-arm, imagecodecs optional

Build against the source of the Magic Lantern version on your card: the module
API is version 7 in the older `crop_rec_4k` tree and 8 in
`magiclantern_simplified`, and the module compiles with both. Older trees also
need Python 2 and Mercurial.

`tests/run_tests.sh quick` skips the image quality simulations. Results, compared
to the true 2x image:

| Handheld photos | PSNR |
|---|---|
| 1 photo, enlarged | 28.6 dB |
| 4 photos | 32.0 dB |
| 6 photos | 34.9 dB |
| 8 photos | 35.2 dB |
| 6 photos, noisy | 33.7 dB |
| 6 photos, one of them blurred | 34.3 dB |

| Tripod, LiveView | PSNR |
|---|---|
| 1 frame | 28.0 dB |
| 16 frames, no motion | 27.7 dB |
| 16 frames, drifting, first 16 taken | 40.3 dB |
| 16 frames, drifting, picked by the module | 45.8 dB |
| 32 frames, drifting, picked by the module | 48.2 dB |

The simulated lens is perfectly sharp, so expect a smaller gain in practice.
