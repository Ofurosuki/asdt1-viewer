# Data formats

- [`.b2` export](#b2-export)
- [Aligning IMU and frames](#aligning-imu-and-frames)
- [Bin to distance](#bin-to-distance)
- [`.rec` file](#rec-file)
- [Raw frame layout](#raw-frame-layout)
- [Bank and row order](#bank-and-row-order)

Page numbers refer to Sony's *AS-DT1 API Manual*, version 1.01, in the
[SDK download](https://www.image-sensing-solutions.eu/general-software-downloads.html)
(sign-in required).

## `.b2` export

A directory of [Blosc2](https://www.blosc.org/) arrays, written by `--convert` or
`--b2nd` and opened with `asdt1_replay.open_b2nd()`:

| File | Shape | Contents |
|---|---|---|
| `bins.b2nd` | `(frames, 576, 144)` | photon counts, uint32, for the manual's bins 0–143 ([older files differ](#older-files)) |
| `peaks.b2nd` | `(frames, 576, 3, 3)` | `[radial_mm, height, err]` per peak, strongest first; `err` 0 is valid |
| `z.b2nd` | `(frames, 576)` | Z of the 1st peak in mm, 0 if invalid |
| `t.b2nd` | `(frames,)` | host time of the frame, in s from the start of the recording |
| `imu.b2nd` | `(samples, 9)` | `[header, ax, ay, az, gx, gy, gz, temp, ts]`, raw values |
| `meta.json` | | `mm_per_bin`, `bin_offset`, the frame count and the capture settings |

Points are ordered `row * 24 + col` from the top left, as seen from the sensor.

### 20M exports

In 20M every point is measured twice, at low and at high laser power. `bins`,
`peaks` and `z` hold the one chosen for each point (see
[usage](usage.md#20m)), and the export has four more arrays:

| File | Shape | Contents |
|---|---|---|
| `power.b2nd` | `(frames, 576)` | which one was chosen: 0 low, 1 high |
| `bins_other.b2nd`, `peaks_other.b2nd`, `z_other.b2nd` | as `bins`, `peaks`, `z` | the one not chosen |

So the low-power histograms are `np.where(power[..., None] == 0, bins, bins_other)`.
The two powers have different [bin offsets](#bin-to-distance).

### Older files

Exports made before 27 December 2026 are shifted by one bin: `bins[..., 0]` is
always 0, `bins[..., i]` is the manual's bin `i - 1`, and bin 143 is missing. Their
`bin_offset` is shifted too, so `meta["bin_offset"]` gives the right distance for
old and new files alike. New files have `bins_start_word` in `meta.json`, old ones
do not.

Older `.rec` files are complete. Converting one again gives a new, unshifted `.b2`.

### Storage

Arrays are chunked one frame per chunk, so reading a single frame touches only
that frame. Frames are written as they decode, so memory stays flat and there is
no need to cap the export length.

### Compression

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

## Aligning IMU and frames

Host timestamps are too coarse for this; use the trigger marks in the IMU stream. The header of each IMU sample says what its `ts` means (p.31):

| Header | `ts` |
|---|---|
| `0x68` | time of this sample on the IMU clock, in µs |
| `0x6C` | a frame was triggered shortly before this sample; `ts` is the delay from the trigger to the sample, in µs |

Samples are 10000 µs apart, so for a `0x6C` sample:

```
sample time  = ts of the previous 0x68 sample + 10000
trigger time = sample time - ts
```

The clock is 16 bits and wraps every 65.536 ms, so take differences modulo 65536.
On our recordings this gives a steady 33.29 ms between triggers at 30 fps.

There is one trigger per frame, but do not pair them by counting from the start:
IMU output begins a little after the first frame, and our recordings hold 7 or 8
fewer triggers than frames. The `.rec` keeps the host time of every IMU block,
which is enough to match a block to its frame; the `.b2` does not.

The trigger is the start of the frame. For the time of a single point, add its
[bank number](#bank-and-row-order) times 2.44 ms (in 30MSTD). Any fixed delay
between the trigger and bank 0 has not been measured.

Scales: 8192 per g, 65.536 per dps, and `temp / 2.07 + 25` for °C (p.32). The IMU
only sends data while the sensor is measuring, one block per frame.

## Bin to distance

```
distance_mm = (bin - bin_offset) * mm_per_bin
```

Both values are in `meta.json`. The result is distance along the beam, not Z.
`bin_offset` is 4.07. In 20M it is 3.78 for points measured at low power, and
points at high power (`power` 1) use `bin_offset_high`, 3.16. `mm_per_bin` is the bin interval times
`c/2` and depends on the range mode (p.29):

| Range mode | Bin interval | Distance per bin |
|---|---|---|
| 30MSTD / 30M15F / 30M30F | 1.67 ns | 250.3 mm |
| 40M | 2.22 ns | 332.8 mm |
| 20M | 1.11 ns | 166.4 mm |

### The bin-zero offset

Bin 0 is **not** distance zero. The histogram starts before the ranging origin,
so placing a marker at `radial / mm_per_bin` lands it ~4 bins (~1.02 m) short of
the pulse it describes. Measured on this unit against the sensor's own radial
field, over 1830 strong near-field returns:

```
offset = 4.067 bins, std 0.085      (documented slope held fixed)
free fit: 243.1 mm/bin, zero crossing at bin 3.98
```

Two independent methods agree on ~4.0 bins, and the fitted slope is within 3% of
the documented 250.33 mm/bin, so the interval in the manual is right and the
discrepancy is purely this start offset. The viewer applies it to both the x-axis
and the marker positions, which is why the axis starts slightly negative.

The offset grows slightly with distance: in a later recording it was 4.08 below
2 m and 4.24 at 3 m, a difference of 4 cm.

In 20M the same comparison gives 3.78 at low power (returns within 2 m) and 3.16
at high power (returns from 2 to 4.6 m), each with a std of about 0.1. Using one
for the other would be off by 10 cm.

The manual does not document these constants, so treat them as calibrated for this
unit and adjust with `--bin-offset` if your device or range mode differs.

### Where the peak markers come from

The P1/P2/P3 markers in the viewer are **not** derived from the bins. They are the
sensor's own ranging result, read straight out of the "nth Peak radial" fields.
The bins are the raw evidence; the peak fields are the on-chip estimate computed
from it.

## `.rec` file

All integers are little-endian.

| Part | Contents |
|---|---|
| File header | `ASDT1REC`, `uint32` version, `uint32` metadata length |
| Metadata | one text line |
| Each record | 4-byte tag, `uint32` length, `float64` time in s from the start of the recording, then that many bytes |

The tag is `FRM\0` for a raw UVC frame and `IMU\0` for a block of 16-byte IMU
samples, which are big-endian. A truncated file (interrupted capture) still reads
back every complete record. The container adds 0.004% over the raw data.

## Raw frame layout

A frame is `banks x 33600` bytes. Each bank is 50 lines of 672 bytes (p.25):

| Line | Contents |
|---|---|
| 0 | EBD metadata: magic `0xA500AA0A`, bank number, sensor temperature, timestamps |
| 1 | unused |
| 2–49 | one measurement point each |

The bank's EBD line carries its own timestamp from the ranging clock, in 0.5 µs
steps. It is in the `.rec` but not in the `.b2`. This clock stops between frames:
it advances 30.04 ms per frame whether frames are 33 ms or 125 ms apart. Use it
within a frame only.

A measurement point is 168 32-bit words (p.28):

| Word | Contents | Format |
|---|---|---|
| 0 | unused | |
| 1–144 | histogram bins 0–143 | `unsigned 18.0` |
| 145–148 | unused | |
| 149 | noise level (ambient light) | `unsigned 22.2` |
| 150–155 | 1st peak: radial, X, Y, Z, height, err | see below |
| 156–161 | 2nd peak | |
| 162–167 | 3rd peak | |

Radial and Z are `unsigned 19.2`, X and Y are `signed 19.2`, all in mm. Height is
`unsigned 22.2`.

## Bank and row order

A bank is 48 points measured by one laser emission. Its first 24 points are one
row of the image and the next 24 are the row two below. Banks are not in image
order (p.11):

| Bank | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Rows | 0, 2 | 12, 14 | 4, 6 | 16, 18 | 8, 10 | 20, 22 | 1, 3 | 13, 15 | 5, 7 | 17, 19 | 9, 11 | 21, 23 |

In 30MSTD the banks start 2.44 ms apart, measured from the bank timestamps, so a
frame takes about 30 ms. 30M30F measures only banks 0 to 5. 20M sends 24 banks,
each of these 12 at low and then at high power, 1.15 ms apart.

In code, `POINT_ORDER[bank * 48 + i]` in `viewer/asdt1_waveform_viewer.py` gives
the position in the 24x24 image. It is the same table as `_MPDATATBL` in Sony's
SDK.

Odd rows sit half a column to the right of even rows, and all the viewers draw
them that way. The beam spacing in the README was fitted to the Z / radial ratio
of 12 recordings (0.1° rms). Recorded data and point indices do not depend on it.
