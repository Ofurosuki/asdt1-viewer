"""Check a .rec: is the data intact, complete and decoded right?

  uv run python tests/check_rec.py REC
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "viewer"))
import numpy as np  # noqa: E402
import asdt1_replay as R  # noqa: E402
import asdt1_waveform_viewer as V  # noqa: E402

failed = 0


def report(name, ok, detail):
    global failed
    failed += ok is False
    print("{0:<5} {1:<22} {2}".format({True: "OK", False: "NG", None: "-"}[ok], name, detail))


def hist_minus_sensor(frame, info):
    """Distance of the strongest return in the bins, minus the sensor's own, in mm."""
    radial, _, err = frame.peaks[:, 0].T
    b = frame.bins.astype(float)
    k = b.argmax(1)
    base = np.median(b, 1)
    use = (err == 0) & (radial > 300) & (k > 3) & (k < V.N_BINS - 3) & (b.max(1) > 4 * base)
    ix = k[use, None] + np.arange(-3, 4)
    w = np.clip(np.take_along_axis(b[use], ix, 1) - base[use, None], 0, None)
    off = np.array([V.bin_zero(frame, i, info) for i in np.where(use)[0]])
    return ((w * ix).sum(1) / w.sum(1) - off) * info["mm_per_bin"] - radial[use]


def main(path):
    _, info, gen = R.load_meta(path)
    banks = info["banks"]
    frame = V.HistFrame()
    times, clock, imu, diffs = [], [], [], []
    broken = first_bin = 0
    for ts, buf, tag in gen:
        if tag == b"IMU\x00":
            imu += V.decode_imu(buf)
            continue
        d = np.frombuffer(buf, np.uint8)
        lines = d.reshape(banks, 50, V.REC_STRIDE)
        magic = lines[:, 0, :4].copy().view("<u4").ravel()
        order = np.arange(banks) // (2 if banks == V.BANKS_20M else 1)
        if (magic != V.EBD_MAGIC).any() or (lines[:, 0, 138] != order).any():
            broken += 1
            continue
        times.append(ts)
        clock.append(int(lines[0, 0, 654:658].copy().view("<u4")[0]))
        if len(times) % 10 == 1:
            frame.update(d, banks)
            first_bin += (frame.bins[:, 0] > 0).mean() > 0.2
            diffs.append(hist_minus_sensor(frame, info))

    n = len(times)
    print("{0}: {1}, {2} banks".format(os.path.basename(path), info.get("flmode"), banks))
    report("raw data", broken == 0 and n > 1, "{0} good frames, {1} broken".format(n, broken))
    if n < 2:
        return
    step = np.diff(clock)                       # the sensor's own clock, ms
    lost = int(np.round(step / np.median(step) - 1).clip(0).sum())
    report("frames", lost == 0, "{0:.1f} fps, {1} missing by the sensor clock".format(
        (n - 1) / (times[-1] - times[0]), lost))
    report("first bin", first_bin > 0,
           "has counts" if first_bin else "always empty: the decoder reads one word early")
    diffs = np.concatenate(diffs)
    if len(diffs) < 100:
        report("histogram distance", None, "too few strong returns; point it at a wall")
    else:
        med = np.median(diffs)
        report("histogram distance", abs(med) < 80,
               "{0:+.0f} mm from the sensor's own (a one-bin shift is {1:.0f})".format(
                   med, info["mm_per_bin"]))
    if not imu:
        report("IMU", None if not info.get("imu", True) else False, "no samples")
        return
    a = np.array(imu, float)
    g = np.median(np.linalg.norm(a[:, 1:4], axis=1)) / 8192
    i = np.where(a[1:, 0] == V.IMU_HDR_FSYNC)[0] + 1
    trig = a[i - 1, 8] + 10000 - a[i, 8]
    ms = np.median(np.diff(trig) % 65536) / 1000 if len(i) > 1 else 0
    report("IMU", 0.9 < g < 1.1, "{0} samples, |a| = {1:.2f} g".format(len(a), g))
    report("IMU triggers", n - 15 <= len(i) <= n + 1,
           "{0} for {1} frames, {2:.2f} ms apart".format(len(i), n, ms))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
    print("\nNG: {0}".format(failed) if failed else "\nall OK")
    sys.exit(bool(failed))
