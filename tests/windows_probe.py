"""Can OpenCV on Windows hand over raw AS-DT1 frames? Decides how to add support.

  uv run python tests/windows_probe.py

Tries every camera with each backend, checks that the bytes arrive unconverted,
and saves what it got as probe_<backend>.rec for tests/check_rec.py.
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "viewer"))
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import asdt1_waveform_viewer as V  # noqa: E402

BANKS = {(800, 252): 12, (800, 504): V.BANKS_20M, (800, 126): 6}
SECONDS = 5.0


def is_raw(d, banks):
    if d.size != banks * V.BANK_STRIDE:
        return False
    return bool((d.reshape(banks, -1)[:, :4].copy().view("<u4") == V.EBD_MAGIC).all())


def probe(index, name, api):
    """True if this camera is an AS-DT1, whether or not its data is raw."""
    cap = cv2.VideoCapture(index, api)
    try:
        if not cap.isOpened():
            print("  camera {0}: cannot open".format(index))
            return False
        time.sleep(1.0)
        size = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        if size not in BANKS:
            print("  camera {0}: {1}x{2}, not an AS-DT1".format(index, *size))
            return False
        banks = BANKS[size]
        # same calls, in the same order, as Sony's com_open_uvc / uvc_set_fsync
        sets = [cap.set(cv2.CAP_PROP_FORMAT, -1), cap.set(cv2.CAP_PROP_CONVERT_RGB, 0),
                cap.set(cv2.CAP_PROP_EXPOSURE, -5)]
        print("  camera {0}: AS-DT1, {1}x{2}; set format/convert/exposure -> {3}".format(
            index, *size, sets))
        path = "probe_{0}.rec".format(name)
        is_20m = banks == V.BANKS_20M
        flmode = "20m" if is_20m else "30mstd"
        offsets = V.BIN_ZERO_OFFSET_20M if is_20m else (V.BIN_ZERO_OFFSET,)
        rec = V.Recorder(path, {
            "banks": banks, "flmode": flmode, "imu": False, "bins_start_word": V.OFF_BINS,
            "mm_per_bin": round(V.BIN_NS[flmode] * V.C_MM_PER_NS / 2, 3),
            **dict(zip(("bin_offset", "bin_offset_high"), offsets))})
        good, bad, shapes, times = 0, 0, set(), []
        end = time.perf_counter() + SECONDS
        while time.perf_counter() < end:
            ok, raw = cap.read()
            if not ok:
                bad += 1
                time.sleep(0.01)
                continue
            shapes.add((raw.shape, str(raw.dtype)))
            d = np.ascontiguousarray(raw).view(np.uint8).ravel()
            times.append(time.perf_counter())
            if is_raw(d, banks):
                good += 1
                rec.add(d.tobytes(), ts=time.perf_counter() - T0 + rec._t0)
            else:
                bad += 1
        rec.close()
        fps = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
        print("    buffer {0}, {1:.1f} fps, {2} raw frames, {3} bad".format(
            sorted(shapes, key=str), fps, good, bad))
        if good:
            print("    => RAW. Now run: uv run python tests/check_rec.py {0}".format(path))
        else:
            os.remove(path)
            print("    => NOT RAW with this backend")
        return True
    finally:
        cap.release()


T0 = time.perf_counter()


def main():
    print("Python {0}, OpenCV {1}, {2}".format(sys.version.split()[0], cv2.__version__, sys.platform))
    print("time.monotonic resolution: {0} s".format(time.get_clock_info("monotonic").resolution))
    print("serial port: {0}".format(V.find_cdc_port()))
    for name, api in (("default", cv2.CAP_ANY), ("msmf", cv2.CAP_MSMF), ("dshow", cv2.CAP_DSHOW)):
        print(name)
        if not any([probe(i, name, api) for i in range(4)]):
            print("  no AS-DT1 found")


if __name__ == "__main__":
    main()
