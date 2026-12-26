# Usage

- [Sensor modes](#sensor-modes)
- [Range modes](#range-modes)
- [Waveform viewer](#waveform-viewer-hist-mode)
- [Recording](#recording)
- [Replay and export](#replay-and-export)
- [Point cloud viewer](#point-cloud-viewer-cdc-mode)
- [SDK location](#sdk-location)

## Sensor modes

The AS-DT1 runs one firmware mode at a time, and each viewer needs a different
one:

| Mode | Transport | Data | Viewer |
|---|---|---|---|
| `HIST` | UVC video (`/dev/video*`) | 144-bin raw waveform + 3 peaks | `asdt1_waveform_viewer.py` |
| `CDC` | serial (`/dev/ttyACM*`) | 1st/2nd peak point cloud | `asdt1_simple_viewer.py` |

```bash
uv run python viewer/asdt1_mode.py --show   # report current mode
uv run python viewer/asdt1_mode.py hist     # -> full waveform
uv run python viewer/asdt1_mode.py cdc      # -> point cloud
```

Switching sends `flstart <mode>` + `reboot` and waits ~8 s for USB
re-enumeration. It is fully reversible.

In HIST mode a CDC port still appears, but it does **not** serve point-cloud
captures: `com_capture_pcd()` blocks forever. Switch modes rather than expecting
both to work at once.

> The SDK's own `com_change_flstart()` is not used: it enumerates UVC devices
> through `v4l2-ctl`, which is not always installed. The same applies to opening
> a device by serial number, so the viewers take a port or node instead.

## Range modes

The range modes are listed in the [README](../README.md#range). To change it, send
`flmode <mode>` and then `reboot` over the serial port; `asdt1_mode.py --show`
reports the current one.

Then pass the same mode to the waveform viewer as `--flmode`, or the distance axis
will be wrong. The viewer does not read the mode from the device.

Only `30mstd` has been used here. `20m` does not work in the waveform viewer: that
mode measures every point twice, at low and high laser power, and the decoder has
no place for the 24 banks it sends.

## Waveform viewer (HIST mode)

```bash
uv run python viewer/asdt1_mode.py hist
uv run python viewer/asdt1_waveform_viewer.py
```

Left is the depth map (click a cell to select it), right is that point's full
144-bin ToF histogram. Vertical markers show the 1st/2nd/3rd peaks the sensor
itself reported, placed by their radial distance; a grey line marks the ambient
light level. Use `l` for a log vertical scale, since the return pulse otherwise
dwarfs the noise floor.

Three sliders: `near`/`far` set the depth-colour window, and `range` sets how
many of the 144 bins the plot spans. Narrowing `range` zooms into the near bins,
which is how you see the shape of a return pulse; its label shows the distance
the window covers.

Keys: click select, `l` log scale, `a` auto-range, `r` record, `q` quit.

| Option | Meaning |
|---|---|
| `--node` | video device, if auto-detection picks the wrong one |
| `--flmode` | range mode the device is in (default `30mstd`) |
| `--max-range` | upper limit of the depth sliders, in m |
| `--interval` | measurement interval, below |
| `--bin-offset` | bin that corresponds to distance zero; see [bin to distance](data-format.md#bin-to-distance) |

### Frame rate

A freshly booted HIST device free-runs at **500 ms per frame (2 fps)** until the
UVC `fsync` control is written. The viewer sets it on startup, so it runs at
30 fps; `--interval` changes it:

| `--interval` | Measurement interval | fps |
|---|---|---|
| `0` | 1000 ms | 1 |
| `-1` | 500 ms | 2 |
| `-2` | 250 ms | 4 |
| `-3` | 125 ms | 8 |
| `-4` | 62.5 ms | 16 |
| `-5` (default) | 31.25 ms | 30 |

The sensor does not go below the minimum interval of its range mode, 33.33 ms in
`30mstd`, which is why the last row is 30 fps and not 32.

The setting sticks in the device until the next mode switch, so a slow rate can
outlive the process that set it. If capture seems stuck at an odd rate, pass
`--interval` explicitly rather than assuming the device is idle.

## Recording

Press `r` in the waveform viewer to start and stop recording; the status line
shows elapsed time, frame count, size, and any dropped frames.

```bash
uv run python viewer/asdt1_waveform_viewer.py --record-dir ~/captures
uv run python viewer/asdt1_waveform_viewer.py --record --record-seconds 10   # start at once, exit after 10 s
uv run python viewer/asdt1_waveform_viewer.py --record-dir ~/captures --convert
```

A `.rec` holds the **raw UVC frames**, so the complete histogram of all 576 points
is kept for every frame, along with all three peaks, the noise level and the
sensor's timestamps. It decodes exactly as the live stream did, and can be decoded
again if the decoding here changes.

That costs about **12 MB/s** (403200 B per frame at 30 fps, ~730 MB/min), so
check the free space before a long capture. The write runs on a background
thread with a bounded queue: if the disk cannot keep up it drops frames and
counts them rather than stalling the viewer.

### IMU

In HIST mode the histogram arrives over UVC but the IMU is sent on the *CDC*
interface, so the recorder reads both and interleaves them in one file. While it
records, it switches the sensor's output format to `binary imu`, and restores the
previous format afterwards. Disable with `--no-imu`, or name the port with
`--cdc-port`.

### Converting while recording

With `--convert`, each finished recording is decoded to a `.b2` in a child
process and the `.rec` is deleted. Conversion runs off the capture thread, so the
viewer keeps rendering and you can record again immediately; quitting waits for
any still running.

The `.rec` is removed **only** after every frame of the export has been
re-decoded and compared against it (bins, peaks, z, timestamps and IMU). If
anything differs, the export is left in place and the `.rec` is kept. Add
`--keep-rec` to keep both regardless.

Converting discards the raw bytes, so the current decoding (bin offset, row order,
peak fields) is baked into the result. Keep the `.rec` if you expect it to change.

## Replay and export

```bash
uv run python viewer/asdt1_replay.py rec.rec              # play in the viewer
uv run python viewer/asdt1_replay.py rec.rec --info       # header and duration
uv run python viewer/asdt1_replay.py rec.rec --b2nd out.b2
```

Playback has the same controls as the live viewer, plus `space` to pause and
the arrow keys to step frame by frame. `--loop` repeats, `--fps` sets the rate.

`--b2nd` decodes to a [Blosc2](https://www.blosc.org/) directory for analysis and
keeps the `.rec`. To read it, with `viewer/` on the Python path:

```python
from asdt1_replay import open_b2nd
meta, a = open_b2nd("out.b2")
wave = a["bins"][150, 300, :]   # frame 150, point 300: 144 bins
```

The arrays are described in [data-format.md](data-format.md#b2-export).

## Point cloud viewer (CDC mode)

```bash
uv run python viewer/asdt1_mode.py cdc
uv run python viewer/asdt1_simple_viewer.py
```

576 points (24x24) coloured by depth. The `near`/`far` sliders set the distance
window the colour map is stretched over; points outside saturate at the ends.
Cells with no return are drawn as hollow outlines.

Keys: `a` auto-range, `q` quit. Options: `--port`, `--cycle`, `--max-range`.

## SDK location

The waveform viewer, replay and mode switch look for the SDK in this order: the
directory `ASDT1_SDK` points to, the root of this repository, then next to the
repository. The point cloud viewer only looks at the repository root, and fails
at startup with `ModuleNotFoundError: No module named 'API'` if the SDK is not
there.

Sony's download page also has `ASDT1_viewer_2-0-0.zip`, its own prebuilt viewer.
It is not needed here.
