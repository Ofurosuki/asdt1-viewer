#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Replay an AS-DT1 recording in the waveform viewer, or export it.

  uv run python viewer/asdt1_replay.py rec.rec                 # play back
  uv run python viewer/asdt1_replay.py rec.rec --info          # header only
  uv run python viewer/asdt1_replay.py rec.rec --npz out.npz   # bins/peaks to numpy

Recordings hold the raw UVC frames, so the full 144-bin histogram of all 576
measurement points is present for every frame and decodes exactly as it did
live.
"""
import argparse
import ast
import os
import sys

import numpy as np
import pygame

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import asdt1_waveform_viewer as V  # noqa: E402
from API.as_dt1_api_hist import as_dt1_api_hist  # noqa: E402


def load_meta(path):
    meta, gen = V.read_recording(path)
    try:
        info = ast.literal_eval(meta["meta"])
    except Exception:
        info = {}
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


def cmd_npz(path, out, max_frames=0):
    _, info, gen = load_meta(path)
    banks = info.get("banks", 12)
    frame = V.HistFrame(as_dt1_api_hist())
    bins, peaks, zs, times = [], [], [], []
    imu = []
    i = 0
    for ts, buf, tag in gen:
        if tag == b"IMU\x00":
            imu.extend(V.decode_imu(buf))
            continue
        if max_frames and i >= max_frames:
            break
        i += 1
        frame.update(np.frombuffer(buf, dtype=np.uint8).ravel(), banks)
        bins.append(frame.bins.astype(np.uint32).copy())
        peaks.append(frame.peaks.copy())
        zs.append(frame.z.copy())
        times.append(ts)
    np.savez_compressed(out, bins=np.array(bins), peaks=np.array(peaks),
                        z=np.array(zs), t=np.array(times),
                        imu=np.array(imu) if imu else np.zeros((0, 9)),
                        mm_per_bin=info.get("mm_per_bin", 250.327),
                        bin_offset=info.get("bin_offset", V.BIN_ZERO_OFFSET))
    print("{0} frames -> {1} ({2:.1f} MB)".format(
        len(bins), out, os.path.getsize(out) / 1e6))
    print("  bins  {0}  uint32 photon counts".format(np.array(bins).shape))
    print("  peaks {0}  [frame][point][peak][radial_mm, height, err]".format(np.array(peaks).shape))
    if imu:
        print("  imu   {0}  [hdr, ax,ay,az, gx,gy,gz, temp, ts]".format(np.array(imu).shape))


def cmd_play(path, loop, fps):
    _, info, gen = load_meta(path)
    banks = info.get("banks", 12)
    mm_per_bin = info.get("mm_per_bin", 250.327)
    bin0 = info.get("bin_offset", V.BIN_ZERO_OFFSET)
    frames = [buf for _, buf, tag in gen if tag == b"FRM\x00"]
    if not frames:
        sys.exit("no frames in {0}".format(path))

    pygame.init()
    screen = pygame.display.set_mode((V.WIN_W, V.WIN_H), pygame.RESIZABLE)
    pygame.display.set_caption("AS-DT1 replay - {0}".format(os.path.basename(path)))
    font = pygame.font.SysFont("dejavusans", 13)
    clock = pygame.time.Clock()
    lay = V.Layout(V.WIN_W, V.WIN_H)

    frame = V.HistFrame(as_dt1_api_hist())
    sel = 12 * V.GRID + 12
    logscale = False
    paused = False
    idx = 0

    near_sl = V.Slider(*lay.sl_near, 0.0, 5.0, 0.0, "near")
    far_sl = V.Slider(*lay.sl_far, 0.0, 5.0, 2.0, "far")
    bin_sl = V.Slider(*lay.sl_bin, 8, V.N_BINS, V.N_BINS, "range",
                      fmt="{0}: {1:.0f} bins")

    def relayout(w, h):
        l2 = V.Layout(max(w, V.MIN_W), max(h, V.MIN_H))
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
                w, h = max(ev.w, V.MIN_W), max(ev.h, V.MIN_H)
                screen = pygame.display.set_mode((w, h), pygame.RESIZABLE)
                lay = relayout(w, h)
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
                mx, my = ev.pos
                if lay.map.collidepoint(mx, my):
                    c = (mx - lay.map.x) // lay.cell
                    r = (my - lay.map.y) // lay.cell
                    if 0 <= r < V.GRID and 0 <= c < V.GRID:
                        sel = int(r * V.GRID + c)
            near_sl.handle(ev); far_sl.handle(ev); bin_sl.handle(ev)
        if near_sl.value > far_sl.value - 0.05:
            far_sl.value = min(near_sl.value + 0.05, far_sl.hi)

        frame.update(np.frombuffer(frames[idx], dtype=np.uint8).ravel(), banks)
        nbins = int(round(bin_sl.value))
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
    ap.add_argument("--npz", metavar="OUT", help="export decoded bins/peaks to a .npz")
    ap.add_argument("--max-frames", type=int, default=0, help="limit frames for --npz")
    ap.add_argument("--loop", action="store_true", help="loop playback")
    ap.add_argument("--fps", type=float, default=30.0, help="playback rate")
    args = ap.parse_args()
    if args.info:
        cmd_info(args.path)
    elif args.npz:
        cmd_npz(args.path, args.npz, args.max_frames)
    else:
        cmd_play(args.path, args.loop, args.fps)


if __name__ == "__main__":
    main()
