# AS-DT1 viewers

Simple viewers for the Sony AS-DT1 LiDAR depth sensor, built on the bundled SDK
(`SDK_for_AS-DT1_Ver1.01/application/src`).

## Quick start

View, record and replay the full waveform. The commands are the same on Linux
and macOS; do the [Setup](#setup) first, then plug the sensor in over USB.

```bash
# 1. Put the sensor in full-waveform mode (does nothing if it already is)
uv run python viewer/asdt1_mode.py hist

# 2. Live view. Press r to start and stop recording, q to quit
uv run python viewer/asdt1_waveform_viewer.py --record-dir ~/captures

# 3. Play a recording back
uv run python viewer/asdt1_replay.py ~/captures/asdt1_YYYYMMDD_HHMMSS.rec
```

What to add to step 2:

| Option | Result |
|---|---|
| (none) | `.rec`: raw data, can be played back, ~730 MB/min |
| `--convert` | `.b2`: Blosc2 arrays for analysis, ~4x smaller. **The `.rec` is deleted** once verified, and a `.b2` cannot be played back |
| `--convert --keep-rec` | both |
| `--record --record-seconds 10` | starts recording at once, then stops and exits after 10 s |

To convert a `.rec` later (the `.rec` is kept):

```bash
uv run python viewer/asdt1_replay.py rec.rec --b2nd out.b2
```

To read a `.b2`, with `viewer/` on the Python path:

```python
from asdt1_replay import open_b2nd
meta, a = open_b2nd("out.b2")
wave = a["bins"][150, 300, :]   # frame 150, point 300: 144 bins
```

More in [Recording](#recording) and [Replaying](#replaying). For the point cloud
instead of the waveform, see [the two modes](#the-two-modes-are-exclusive).

## Setup

The Sony AS-DT1 SDK is **not** included in this repository — it is Sony's to
distribute, and the bundle is ~77 MB unpacked. Get it from Sony Image Sensing
Solutions' download page:

<https://www.image-sensing-solutions.eu/general-software-downloads.html>

Under **LiDAR** there are two archives. Only the first is needed here:

| Archive | Size | What it is |
|---|---|---|
| `SDK_for_AS-DT1_Ver1-01.zip` | 73 MB | SDK V1.01 (includes firmware update V1.01) — **required** |
| `ASDT1_viewer_2-0-0.zip` | 50 MB | Sony's own prebuilt viewer, Windows / Linux / ARM64 — not needed |

The links look like plain ZIP URLs but are gated: requesting one without being
signed in silently redirects to the site's "My Account" page rather than
returning the file. If you end up with a ~25 KB HTML file instead of a 73 MB
archive, that is why — register or sign in first. Sony does not appear to host
this SDK on `sony.net` itself.

Unpack it at the **root of this repository**, so that `SDK_for_AS-DT1_Ver1.01/`
and `viewer/` sit side by side:

```
asdt1-viewer/                    # this repo
├── viewer/
└── SDK_for_AS-DT1_Ver1.01/      # from Sony, unpacked here
    └── application/src/API/
```

Note the ZIP is named `...Ver1-01` but unpacks to a `...Ver1.01` directory;
rename it if your archive differs. The waveform viewer, replay and mode switch
also find the SDK next to this repository, or wherever `ASDT1_SDK` points. The
point cloud viewer only looks at the repository root, and fails at startup with
`ModuleNotFoundError: No module named 'API'` if the SDK is not there.

Dependencies are managed with [uv](https://docs.astral.sh/uv/):

```bash
uv sync
```

The waveform viewer, recording and replay run on Linux and macOS. On Linux they
open `/dev/ttyACM*` and `/dev/video*` directly and use `udevadm` to tell the
AS-DT1 apart from other cameras on the bus; see [macOS](#macos) for the
differences there.

## macOS

The commands are the same as on Linux, and no driver is needed:

```bash
uv run python viewer/asdt1_mode.py --show
uv run python viewer/asdt1_waveform_viewer.py --record-dir ~/captures
```

macOS treats the AS-DT1 as a camera, so the first run asks for camera access for
the terminal app. If it was refused, allow it under System Settings > Privacy &
Security > Camera and restart the terminal.

What differs from Linux (`viewer/asdt1_capture.py`):

- **Capture** goes through AVFoundation in the camera's native YUY2 format, which
  hands over the 403200 bytes per frame unchanged. OpenCV is not used, because
  its macOS backend converts to BGR and that destroys the histogram data.
- **`--interval`** is sent as the CDC command `fsync`, since macOS does not expose
  the UVC exposure control. The intervals are the same, and it sticks until the
  device reboots.
- **Recording** runs off the capture thread, so dragging or resizing the window
  does not lose frames.
- **Frame timestamps** are the capture times macOS assigns, not the times Python
  received the frame. They are far steadier (0.03 ms against several ms) but
  about 29 ms earlier relative to the IMU blocks than on Linux. To align IMU and
  histogram, use the `0x6C` trigger samples rather than these timestamps.

Measured on an Apple silicon MacBook Air over USB High Speed: 30.0 fps with no
dropped frames, checked against the sensor's own clock in the frame metadata.

The point cloud viewer (CDC mode) has not been tried on macOS; it needs at least
`--port /dev/cu.usbmodem...`.

## The two modes are exclusive

The AS-DT1 runs one firmware personality at a time, and each viewer needs a
different one:

| Firmware | Transport | Data | Viewer |
|---|---|---|---|
| `CDC`  | serial (`/dev/ttyACM*`) | 1st/2nd peak point cloud | `asdt1_simple_viewer.py` |
| `HIST` | UVC video (`/dev/video*`) | 144-bin raw waveform + 3 peaks | `asdt1_waveform_viewer.py` |

In HIST mode a CDC port still appears, but it does **not** serve point-cloud
captures — `com_capture_pcd()` blocks forever. Switch modes rather than
expecting both to work at once.

```bash
uv run python viewer/asdt1_mode.py --show   # report current mode
uv run python viewer/asdt1_mode.py hist     # -> full waveform
uv run python viewer/asdt1_mode.py cdc      # -> point cloud
```

Switching sends `flstart <mode>` + `reboot` and waits ~8 s for USB
re-enumeration. It is fully reversible.

> The SDK's own `com_change_flstart()` is not used: it enumerates UVC devices
> through `v4l2-ctl`, which is not installed here. The same applies to opening a
> device by serial number, so the viewers take a port/node instead.

## Point cloud viewer (CDC mode)

```bash
uv run python viewer/asdt1_simple_viewer.py
```

576 points (24x24) coloured by depth. The `near`/`far` sliders set the distance
window the colour map is stretched over; points outside saturate at the ends.
Cells with no return are drawn as hollow outlines.

The measurement points are staggered, not on a square grid: odd rows sit half a
column to the right of even rows, and all the viewers draw them that way. This
only affects the display; recorded data and point indices (`row * 24 + col`) are
unchanged.

Keys: `a` auto-range, `q` quit. Options: `--port`, `--cycle`, `--max-range`.

## Waveform viewer (HIST mode)

```bash
uv run python viewer/asdt1_mode.py hist
uv run python viewer/asdt1_waveform_viewer.py
```

Left is the depth map (click a cell to select it), right is that point's full
144-bin ToF histogram. Vertical markers show the 1st/2nd/3rd peaks the sensor
itself reported, placed by their radial distance; a grey line marks the ambient
light level. Use `l` for a log vertical scale — the return pulse otherwise
dwarfs the noise floor.

The window is resizable — the depth map, plot, and sliders all rescale with it.

Three sliders: `near`/`far` set the depth-colour window, and `range` sets how
many of the 144 bins the plot spans. Narrowing `range` zooms into the near bins,
which is how you see the shape of a return pulse; its label shows the distance
the window covers.

Keys: click select, `l` log scale, `a` auto-range, `q` quit.
Options: `--node`, `--flmode`, `--max-range`, `--interval`.

### Frame rate

A freshly booted HIST device free-runs at **500 ms per frame (2 fps)** until the
UVC `fsync` control is written. The viewer sets it on startup, so it runs at
30 fps; `--interval` changes it:

| `--interval` | Measurement interval | fps |
|---|---|---|
| `0` | 1000 ms | 1 |
| `-1` | 500 ms | 2 |
| `-3` | 125 ms | 8 |
| `-5` (default) | 31.25 ms | 30 |

The setting sticks in the device until the next mode switch, so a slow rate can
outlive the process that set it. If capture seems stuck at an odd rate, pass
`--interval` explicitly rather than assuming the device is idle.

## Recording

Press `r` in the waveform viewer to start and stop recording; the status line
shows elapsed time, frame count, size, and any dropped frames.

```bash
uv run python viewer/asdt1_waveform_viewer.py --record-dir ~/captures
uv run python viewer/asdt1_waveform_viewer.py --record --record-seconds 10   # headless
uv run python viewer/asdt1_waveform_viewer.py --record-dir ~/captures --convert
```

With `--convert`, each finished recording is decoded to a `.b2` (see
[Replaying](#replaying)) in a child process and the `.rec` is deleted, which
keeps the ~4x larger raw file from piling up at 12 MB/s. Conversion runs off
the capture thread, so the viewer keeps rendering and you can record again
immediately; quitting waits for any still running.

The `.rec` is removed **only** after every frame of the export has been
re-decoded and compared against it (bins, peaks, z, timestamps and IMU). If
anything differs, the export is left in place and the `.rec` is kept. Add
`--keep-rec` to keep both regardless.

Converting discards the raw bytes, so the current decode — the bin offset, the
row order, the peak fields — is baked into the result. Keep the `.rec` if you
expect the decoding to change.

Recordings store the **raw UVC frames**, so the complete 144-bin histogram of
all 576 measurement points is kept for every frame, along with all three peaks,
the noise level and the EBD timestamps. Nothing is reduced to a point cloud on
the way in, and a recording decodes exactly as the live stream did — including
if the decoding here changes later.

**IMU is captured too.** In HIST mode the histogram arrives over UVC but the
IMU is emitted on the *CDC* interface (manual p.31), so the recorder reads both
and interleaves them in one file. The IMU only streams while the measurement
cycle is running, so it is started after the UVC stream is live, and the recorder
switches the output to `format binary imu` for as long as it records. Samples
arrive at ~100 Hz, one block per histogram frame; those with header `0x6C`
coincide with a measurement trigger and are what you align IMU to histogram
frames with. Measured from a recording:
`|a| = 9.78 ± 0.01 m/s²` at rest with gyro ≈ 0. Disable with `--no-imu`, or
point it elsewhere with `--cdc-port`.

That costs about **12 MB/s** (403200 B per frame at 30 fps, ~730 MB/min), so
check the free space before a long capture. The write runs on a background
thread with a bounded queue: if the disk cannot keep up it drops frames and
counts them rather than stalling the viewer. Measured on this machine, a 5 s
capture wrote 136 frames at a true 30.0 fps with zero drops, and the container
adds 0.004% over the raw payload.

### Replaying

```bash
uv run python viewer/asdt1_replay.py rec.rec              # play in the viewer
uv run python viewer/asdt1_replay.py rec.rec --info       # header and duration
uv run python viewer/asdt1_replay.py rec.rec --b2nd out.b2
```

Playback has the same controls as the live viewer, plus `space` to pause and
the arrow keys to step frame by frame.

`--b2nd` decodes to a [Blosc2](https://www.blosc.org/) directory for analysis:
`bins.b2nd` is `(frames, 576, 144)` uint32 photon counts, `peaks.b2nd` is
`(frames, 576, 3, 3)` holding `[radial_mm, height, err]` per peak, with
`z.b2nd`, `t.b2nd`, `imu.b2nd` and a `meta.json` carrying `mm_per_bin`,
`bin_offset` and the frame count.

```python
from asdt1_replay import open_b2nd
meta, a = open_b2nd("out.b2")
wave = a["bins"][150, 300, :]   # one point's histogram, no full decompress
```

Arrays are chunked one frame per chunk, so reading a single frame touches only
that frame. Frames are written as they decode, so memory stays flat and there
is no need to cap the export length.

Measured against `np.savez_compressed`, which this replaced, on 300 real
frames (99.5 MB raw):

| | size | write | read | one frame |
|---|---|---|---|---|
| `np.savez_compressed` | 41.0 MB (2.43x) | 8.74 s | 0.42 s | 0.427 s |
| Blosc2 zstd-5 + shuffle | 27.9 MB (3.56x) | 0.18 s | 0.04 s | 0.0014 s |

The counts are 17-bit inside a uint32, so the top 15 bits are always zero and
the shuffle filter collapses those byte planes; `savez` is single-threaded
zlib, which is why the write is ~49x slower. Two things that look like they
should help do not: splitting into uint16+uint8 gains nothing (shuffle already
does it), and frame-to-frame delta coding makes compression *worse* (2.84x),
because photon counts are Poisson noise and differencing adds entropy.

### File format

A 16-byte header (`ASDT1REC`, version, metadata length) then the metadata as a
text line, followed per frame by `FRM\0`, a `uint32` length and a `float64`
monotonic timestamp, then the frame bytes. A truncated file (interrupted
capture) still reads back every complete frame.

### Row order

Banks are interleaved across the image rather than laid out in scanline order:
bank 0's measurement points 0-23 form one row, but its points 24-47 land 12
rows away. `_MPDATATBL[linear mp index]` gives the presentation position and is
the mapping to use. Its inverse, `_xyDataTbl`, produces an image where every
other row repeats the one two above it.

### Waveform data layout

Each measurement point is a 672-byte record (API manual p.28): 144 bins of
`unsigned 18.0` counts, then noise level and three peaks
(radial / X / Y / Z / height / err, `19.2` fixed point in mm). A frame is
`banks x 33600` bytes and starts with the EBD magic `0xA500AA0A`.

Bin width depends on the range mode, and the viewer converts it to distance with
`c/2`:

| Range mode | Bin interval | Distance per bin |
|---|---|---|
| 30MSTD / 30M15F / 30M30F | 1.67 ns | 250.3 mm |
| 40M | 2.22 ns | 332.8 mm |
| 20M | 1.11 ns | 166.4 mm |

Pass `--flmode` if the device is not in the default `30mstd`, otherwise the
distance axis will be mislabelled.

### Where the peak markers come from, and the bin-zero offset

The P1/P2/P3 markers are **not** derived from the bins. They are the sensor's
own ranging result, read straight out of the "nth Peak radial" field at word
offsets 150 / 156 / 162 of each record. The bins are the raw evidence; the peak
fields are the on-chip estimate computed from it.

Bin 0 is **not** distance zero. The histogram starts before the ranging origin,
so placing a marker at `radial / mm_per_bin` lands it ~5 bins (~1.27 m) short of
the pulse it describes. Measured on this unit against the sensor's own radial
field, over 1830 strong near-field returns:

```
offset = 5.067 bins, std 0.085      (documented slope held fixed)
free fit: 243.1 mm/bin, zero crossing at bin 4.98
```

Two independent methods agree on ~5.0 bins, and the fitted slope is within 3% of
the documented 250.33 mm/bin, so the interval in the manual is right and the
discrepancy is purely this start offset. The viewer applies

```
distance_mm = (bin - 5.07) * mm_per_bin
```

to both the x-axis and the marker positions, which is why the axis starts
slightly negative. The manual does not document the constant — it was measured
here, so treat it as calibrated for this unit and adjust with `--bin-offset` if
your device or range mode differs.

## Permissions

On Linux, the CDC port needs the `dialout` group. The UVC node is normally
granted to the logged-in user by a udev ACL; if not, add yourself to `video`.
