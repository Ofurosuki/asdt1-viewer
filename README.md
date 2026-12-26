# AS-DT1 viewers

View, record and replay the Sony AS-DT1 LiDAR depth sensor, including its full
waveform: a 144-bin time-of-flight histogram for each of 576 points, at 30 fps.
Runs on Linux and macOS, on top of Sony's SDK.

[Quick start](#quick-start) · [Setup](#setup) · [Scan pattern](#scan-pattern) ·
[Specifications](#specifications) · [Range](#range) · [IMU](#imu) ·
[More documentation](#more-documentation)

## Quick start

Do the [Setup](#setup) first, then plug the sensor in over USB.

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

Everything else, including the point cloud viewer and reading a `.b2` from
Python, is in [docs/usage.md](docs/usage.md).

## Setup

1. **Get the SDK.** It is Sony's to distribute, so it is not in this repository.
   Sign in at Sony's
   [download page](https://www.image-sensing-solutions.eu/general-software-downloads.html)
   and take `SDK_for_AS-DT1_Ver1-01.zip` (73 MB) under **LiDAR**. Without signing
   in, the link quietly returns a ~25 KB HTML page instead of the ZIP.

2. **Unpack it at the root of this repository.** The directory must be named
   `SDK_for_AS-DT1_Ver1.01`, with a dot:

   ```
   asdt1-viewer/
   ├── viewer/
   └── SDK_for_AS-DT1_Ver1.01/
       └── application/src/API/
   ```

   To keep it elsewhere, see [SDK location](docs/usage.md#sdk-location).

3. **Install the dependencies** with [uv](https://docs.astral.sh/uv/):

   ```bash
   uv sync
   ```

4. **Allow access to the sensor.**
   - Linux: add yourself to the `dialout` group for the serial port. The video
     device is normally granted to the logged-in user; if not, add `video` too.
   - macOS: accept the camera prompt on the first run. If it was refused, see
     [docs/macos.md](docs/macos.md).

## Scan pattern

![Beam layout and firing order of the AS-DT1](docs/images/scan-pattern.svg)

- **Layout.** 24 rows of 24 beams. Odd rows sit half a beam spacing to the right
  of even rows, so the points are staggered, not on a square grid.
- **Order.** A frame is 12 banks fired one after another. A bank measures 48
  points at once: two rows, with one row skipped between them. The even rows come
  first, then the odd rows.
- **Motion.** The points of a frame are not simultaneous. Neighbouring rows are
  typically 6 banks, or about 15 ms, apart, which matters when the sensor moves.

Points are numbered `row * 24 + col` from the top left, as seen from the sensor.

## Specifications

| | |
|---|---|
| Method | Direct time of flight, SPAD receiver, 940 nm laser, Class 1 |
| Points | 576 (24 × 24) |
| Field of view | 35.5° × 28.2° (H × V), each ±2° |
| Beam spacing | 1.56° × 1.21° (H × V), measured |
| Frame rate | up to 30 fps |
| **Time resolution** | **1.67 ns per histogram bin**, which is 250 mm of distance |
| Histogram | 144 bins per point, 18-bit photon counts |
| Reported distance | 0.25 mm steps, up to 3 peaks per point |
| Accuracy (indoor, 5–10 m) | +20 / −30 mm |
| Precision (indoor, 1σ) | 2.5 mm at 5 m, 5 mm at 10 m, 15 mm at 30 m |
| Size, weight, power | 29 × 29 × 31 mm, 46 g, 2.5 W max |

Time resolution, accuracy and precision are for the default range mode, 30MSTD.

## Range

**Maximum distance: 40 m indoors, 30 m outdoors**, for a target of 50 %
reflectivity at the centre of the view. It depends on the range mode:

| Range mode | Distance | Points | Max fps | Bin width | Histogram length |
|---|---|---|---|---|---|
| `20M` | 0.3–20 m | 576 | 30 | 1.11 ns (166 mm) | 24.0 m |
| `30MSTD` (default) | 0.3–30 m | 576 | 30 | 1.67 ns (250 mm) | 36.0 m |
| `30M15F` | 0.3–30 m | 576 | 15 | 1.67 ns (250 mm) | 36.0 m |
| `30M30F` | 0.3–30 m | 288, even rows only | 30 | 1.67 ns (250 mm) | 36.0 m |
| `40M` | 0.3–40 m | 576 | 15 | 2.22 ns (333 mm) | 47.9 m |

The indoor figure is for `40M` at up to 1,000 lx, the outdoor one for `30M15F` at
up to 40,000 lx. The histogram starts about 1 m before distance zero in `30MSTD`, so
it reaches that much less far than its length.

This repository has only been used in `30MSTD`. The waveform viewer cannot decode
`20M`, which sends 24 banks per frame. See
[range modes](docs/usage.md#range-modes) for how to switch.

## IMU

The sensor has a built-in 6-axis IMU. Recordings include it, with no option
needed.

| | Accelerometer | Gyroscope |
|---|---|---|
| Full scale | ±4 g | ±500 dps |
| Scale (16-bit) | 8192 per g | 65.536 per dps |
| Noise | 70 µg/√Hz | 3.8 mdps/√Hz |
| Zero offset | not specified | ±0.51 dps, ±20 mdps per °C |

- **Rate:** 100 Hz, on the IMU's own 1 µs clock. The data is raw, so calibrate it
  yourself.
- **Position:** (+3.56, +8.1, −7.85) mm from the LiDAR origin, in LiDAR axes.
- **Axes:** parallel to the LiDAR axes, but with different signs:

  | | +X | +Y | +Z |
  |---|---|---|---|
  | LiDAR | down | left | forward |
  | IMU | down | right | forward |

  Held upright and still, the accelerometer reads about +1 g on X. That is the
  only sign checked here; the others are as drawn in the manual, and as drawn the
  IMU axes are left-handed. Check the signs against a known motion before using
  them for SLAM.
- **Sync with the LiDAR:** each frame's trigger is marked in the IMU stream, which
  gives its time on the IMU clock. See
  [aligning IMU and frames](docs/data-format.md#aligning-imu-and-frames).

## More documentation

| Page | Contents |
|---|---|
| [docs/usage.md](docs/usage.md) | Sensor modes, both viewers, frame rate, recording, replay and export |
| [docs/data-format.md](docs/data-format.md) | `.b2` and `.rec` files, raw frame layout, bank and row order, bin-to-distance conversion |
| [docs/macos.md](docs/macos.md) | Camera permission and what differs from Linux |

Specifications are from Sony's
[AS-DT1 catalogue, June 2026](https://www.sony.jp/lidar-depth-sensor/download/pdf/AS-DT1_catalog_202606.pdf)
(Japanese) and the API manual in the SDK, unless marked as measured. Measured
values are from one unit in `30MSTD`.
