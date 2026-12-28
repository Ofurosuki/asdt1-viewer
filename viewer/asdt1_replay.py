#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Replay an AS-DT1 recording in the waveform viewer, or export it.

  uv run python viewer/asdt1_replay.py rec.rec                 # play back
  uv run python viewer/asdt1_replay.py rec.rec --info          # header only
  uv run python viewer/asdt1_replay.py rec.rec --b2nd out.b2   # decode to blosc2

Recordings hold the raw UVC frames, so the full 144-bin histogram of all 576
measurement points is present for every frame and decodes exactly as it did
live.
"""
import argparse
import ast
import json
import os
import shutil
import sys

import blosc2
import numpy as np
import pygame

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import asdt1_waveform_viewer as V  # noqa: E402


def load_meta(path):
    meta, gen = V.read_recording(path)
    try:
        info = ast.literal_eval(meta["meta"])
    except Exception:
        info = {}
    if "bin_offset" in info and "bins_start_word" not in info:
        # Recorded when the decoder counted bins from the unused word 0, which
        # made every index, and so the offset, one higher.
        info["bin_offset"] = round(info["bin_offset"] - V.OFF_BINS, 3)
        info["bins_start_word"] = V.OFF_BINS
    return meta, info, gen


def cmd_info(path):
    meta, info, gen = load_meta(path)
    n = 0
    imu_blocks = imu_samples = 0
    first = last = None
    for ts, buf, tag in gen:
        if tag == b"IMU\x00":
            imu_blocks += 1
            imu_samples += len(V.decode_imu(buf))
            continue
        if first is None:
            first = ts
        last = ts
        n += 1
    print("file     : {0} ({1:.1f} MB)".format(path, os.path.getsize(path) / 1e6))
    print("version  : {0}".format(meta["version"]))
    for k in sorted(info):
        print("  {0:<12}: {1}".format(k, info[k]))
    print("frames   : {0}".format(n))
    if imu_blocks:
        print("imu      : {0} blocks, {1} samples".format(imu_blocks, imu_samples))
    if n > 1:
        print("duration : {0:.2f} s  ({1:.1f} fps)".format(last - first, (n - 1) / (last - first)))


def _cparams():
    """zstd-5 + shuffle.

    Measured on 300 real frames: 3.56x against 2.43x for np.savez_compressed,
    and the write is ~49x faster because blosc2 threads and SIMD-shuffles while
    savez is single-threaded zlib. Counts are 17-bit in a uint32, so the top
    15 bits are always zero and SHUFFLE collapses those byte planes.

    clevel 9 buys 2.5% more at 1/16 the speed, and clevel 1 is within 2.5% of
    this; 5 is the knee. Frame-to-frame delta coding was tried and makes it
    *worse* (2.84x) -- photon counts are Poisson, so differencing adds entropy.
    """
    return dict(codec=blosc2.Codec.ZSTD, clevel=5,
                filters=[blosc2.Filter.SHUFFLE])


def _grow_array(out, name, sample):
    """Create a growable b2nd array holding one frame per chunk.

    Chunking on the frame axis is what makes a single frame cheap to read
    later: blosc2 decompresses only the chunk asked for, so pulling frame
    150 out of a long recording touches one frame's worth of data instead
    of the whole array.
    """
    return blosc2.empty((0,) + sample.shape, dtype=sample.dtype,
                        urlpath=os.path.join(out, name + ".b2nd"),
                        mode="w", cparams=_cparams(),
                        chunks=(1,) + sample.shape)


def cmd_b2nd(path, out, max_frames=0):
    """Decode to a Blosc2 directory holding HistFrame.arrays(), t and imu.

    Frames are appended as they decode, so memory stays flat no matter how
    long the recording is, and any frame can later be read without
    decompressing the rest.
    """
    _, info, gen = load_meta(path)
    banks = info.get("banks", 12)
    frame = V.HistFrame()

    if os.path.isdir(out):
        shutil.rmtree(out)
    os.makedirs(out)

    grown = {}
    times, imu = [], []
    i = 0
    for ts, buf, tag in gen:
        if tag == b"IMU\x00":
            imu.extend(V.decode_imu(buf))
            continue
        if max_frames and i >= max_frames:
            break
        i += 1
        frame.update(np.frombuffer(buf, dtype=np.uint8).ravel(), banks)
        for name, val in frame.arrays().items():
            if name not in grown:
                grown[name] = _grow_array(out, name, val)
            grown[name].resize((i,) + val.shape)
            grown[name][i - 1] = val
        times.append(ts)

    if not grown:
        sys.exit("no frames in {0}".format(path))

    imu_a = np.array(imu, dtype=np.float64) if imu else np.zeros((0, 9))
    blosc2.asarray(np.asarray(times, dtype=np.float64),
                   urlpath=os.path.join(out, "t.b2nd"), mode="w",
                   cparams=_cparams())
    blosc2.asarray(imu_a, urlpath=os.path.join(out, "imu.b2nd"), mode="w",
                   cparams=_cparams())
    meta = dict(info)
    meta.update(frames=i, mm_per_bin=info.get("mm_per_bin", 250.327),
                bin_offset=info.get("bin_offset", V.BIN_ZERO_OFFSET),
                bins_start_word=V.OFF_BINS,
                source=os.path.basename(path))
    with open(os.path.join(out, "meta.json"), "w") as fh:
        json.dump(meta, fh, indent=2, sort_keys=True)

    size = sum(os.path.getsize(os.path.join(dp, f))
               for dp, _, fs in os.walk(out) for f in fs)
    print("{0} frames -> {1} ({2:.1f} MB)".format(i, out, size / 1e6))
    print("  bins  {0}  uint32 photon counts".format(grown["bins"].shape))
    print("  peaks {0}  [frame][point][peak][radial_mm, height, err]".format(grown["peaks"].shape))
    if "power" in grown:
        print("  power {0}  0 low, 1 high; *_other holds the measurement not chosen".format(
            grown["power"].shape))
    if imu:
        print("  imu   {0}  [hdr, ax,ay,az, gx,gy,gz, temp, ts]".format(imu_a.shape))
    return out


def verify_b2nd(rec_path, out):
    """Re-decode the .rec and compare every frame against the export.

    The export is a lossy-by-omission view of the recording: it keeps the
    decoded arrays, not the raw bytes. Deleting the source is therefore only
    safe once the decode has been shown to round-trip, so this checks all of
    the arrays rather than sampling.
    """
    meta, a = open_b2nd(out)
    _, info, gen = load_meta(rec_path)
    banks = info.get("banks", 12)
    frame = V.HistFrame()
    ts_a = a["t"][:]
    i = 0
    imu = []
    for ts, buf, tag in gen:
        if tag == b"IMU\x00":
            imu.extend(V.decode_imu(buf))
            continue
        if i >= len(ts_a):
            break
        frame.update(np.frombuffer(buf, dtype=np.uint8).ravel(), banks)
        if ts_a[i] != ts or not all(
                name in a and np.array_equal(a[name][i], val)
                for name, val in frame.arrays().items()):
            return False, "frame {0} differs".format(i)
        i += 1
    if i != len(ts_a):
        return False, "frame count {0} != {1}".format(i, len(ts_a))
    want = np.array(imu, dtype=np.float64) if imu else np.zeros((0, 9))
    if not np.array_equal(a["imu"][:], want):
        return False, "imu differs"
    return True, "{0} frames, {1} imu samples".format(i, len(want))


def open_b2nd(path):
    """Open an export written by cmd_b2nd: (meta, dict of lazy arrays)."""
    with open(os.path.join(path, "meta.json")) as fh:
        meta = json.load(fh)
    arrs = {}
    for name in ("bins", "peaks", "z", "t", "imu",
                 "power", "bins_other", "peaks_other", "z_other"):    # 20M only
        p = os.path.join(path, name + ".b2nd")
        if os.path.exists(p):
            arrs[name] = blosc2.open(p)
    return meta, arrs


def cmd_play(path, loop, fps):
    _, info, gen = load_meta(path)
    banks = info.get("banks", 12)
    mm_per_bin = info.get("mm_per_bin", 250.327)
    info.setdefault("bin_offset", V.BIN_ZERO_OFFSET)
    frames = [buf for _, buf, tag in gen if tag == b"FRM\x00"]
    if not frames:
        sys.exit("no frames in {0}".format(path))

    pygame.init()
    screen = pygame.display.set_mode((V.WIN_W, V.WIN_H), pygame.RESIZABLE)
    pygame.display.set_caption("AS-DT1 replay - {0}".format(os.path.basename(path)))
    font = pygame.font.SysFont("dejavusans", 13)
    clock = pygame.time.Clock()
    lay = V.Layout(V.WIN_W, V.WIN_H)

    frame = V.HistFrame()
    sel = 12 * V.GRID + 12
    logscale = False
    paused = False
    idx = 0

    near_sl = V.Slider(*lay.sl_near, 0.0, 5.0, 0.0, "near")
    far_sl = V.Slider(*lay.sl_far, 0.0, 5.0, 2.0, "far")
    bin_sl = V.Slider(*lay.sl_bin, 8, V.N_BINS, V.N_BINS, "range",
                      fmt="{0}: {1:.0f} bins")

    def relayout(w, h):
        l2 = V.Layout(w, h)
        near_sl.place(*l2.sl_near)
        far_sl.place(*l2.sl_far)
        bin_sl.place(*l2.sl_bin)
        return l2

    running = True
    while running:
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.VIDEORESIZE:
                # See the viewer: calling set_mode() here fights the
                # compositor under XWayland and pins the window.
                screen = pygame.display.get_surface()
                lay = relayout(*screen.get_size())
            elif ev.type == pygame.KEYDOWN:
                if ev.key in (pygame.K_ESCAPE, pygame.K_q):
                    running = False
                elif ev.key == pygame.K_l:
                    logscale = not logscale
                elif ev.key == pygame.K_SPACE:
                    paused = not paused
                elif ev.key == pygame.K_RIGHT:
                    idx = min(idx + 1, len(frames) - 1); paused = True
                elif ev.key == pygame.K_LEFT:
                    idx = max(idx - 1, 0); paused = True
                elif ev.key == pygame.K_a:
                    v = frame.z[frame.z > 0] / 1000.0
                    if v.size > 8:
                        near_sl.value = max(float(np.percentile(v, 2)), 0.0)
                        far_sl.value = float(np.percentile(v, 98))
            elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                hit = lay.pick(*ev.pos)
                if hit is not None:
                    sel = hit
            near_sl.handle(ev); far_sl.handle(ev); bin_sl.handle(ev)
        if near_sl.value > far_sl.value - 0.05:
            far_sl.value = min(near_sl.value + 0.05, far_sl.hi)

        frame.update(np.frombuffer(frames[idx], dtype=np.uint8).ravel(), banks)
        nbins = int(round(bin_sl.value))
        bin0 = V.bin_zero(frame, sel, info)
        bin_sl.fmt = "{0}: {1:.0f} bins = 0 - %.1f m" % ((nbins - bin0) * mm_per_bin / 1000.0)

        screen.fill(V.BG)
        V.draw_map(screen, lay, frame.z, near_sl.value, far_sl.value, sel)
        V.draw_plot(screen, font, lay, frame, sel, mm_per_bin, logscale, nbins, bin0)
        near_sl.draw(screen, font); far_sl.draw(screen, font); bin_sl.draw(screen, font)
        status = ("frame {0}/{1}  {2}   [space] pause  [<-/->] step  "
                  "[l] log  [a] auto-range  [q] quit").format(
            idx + 1, len(frames), "PAUSED" if paused else "playing")
        screen.blit(font.render(status, True, V.DIM), (V.MARGIN, lay.status_y))
        pygame.display.flip()

        if not paused:
            idx += 1
            if idx >= len(frames):
                idx = 0 if loop else len(frames) - 1
                if not loop:
                    paused = True
        clock.tick(fps)
    pygame.quit()


def main():
    ap = argparse.ArgumentParser(description="Replay an AS-DT1 recording")
    ap.add_argument("path")
    ap.add_argument("--info", action="store_true", help="print the header and exit")
    ap.add_argument("--b2nd", metavar="OUT",
                    help="export decoded bins/peaks to a Blosc2 directory")
    ap.add_argument("--max-frames", type=int, default=0, help="limit frames for --b2nd")
    ap.add_argument("--verify-then-remove", action="store_true",
                    help="with --b2nd: re-check every frame, then delete the .rec")
    ap.add_argument("--loop", action="store_true", help="loop playback")
    ap.add_argument("--fps", type=float, default=30.0, help="playback rate")
    args = ap.parse_args()
    if args.info:
        cmd_info(args.path)
    elif args.b2nd:
        out = cmd_b2nd(args.path, args.b2nd, args.max_frames)
        if args.verify_then_remove:
            if args.max_frames:
                sys.exit("--verify-then-remove needs the whole recording; "
                         "drop --max-frames")
            ok, why = verify_b2nd(args.path, out)
            if not ok:
                sys.exit("verify FAILED ({0}); keeping {1}".format(why, args.path))
            os.remove(args.path)
            print("verified {0}; removed {1}".format(why, args.path))
    else:
        cmd_play(args.path, args.loop, args.fps)


if __name__ == "__main__":
    main()
