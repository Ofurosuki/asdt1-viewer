#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AS-DT1 full-waveform (histogram) viewer.

Requires the device in HIST mode:  uv run python viewer/asdt1_mode.py hist

Left  : 24x24 depth map, coloured by the near/far sliders. Click a cell to select it.
Right : the 144-bin ToF histogram for the selected measurement point, with the
        peaks the sensor itself reported marked on the time axis.

  uv run python viewer/asdt1_waveform_viewer.py
"""
import argparse
import os
import queue
import struct
import subprocess
import sys
import threading
import time

import numpy as np
import pygame

from asdt1_capture import (INTERVAL_MS, find_cdc_port, find_uvc_node,
                           open_capture, read_until_quiet)

GRID = 24
N_POINTS = GRID * GRID
# The measurement points are not on a square grid: odd rows sit half a column to
# the right of even rows. Display only; point indices are still row * GRID + col.
ROW_STAGGER = 0.5
N_BINS = 144
REC_STRIDE = 672          # bytes per measurement point
BANK_STRIDE = 33600       # bytes per bank
MP_PER_BANK = 48
EBD_MAGIC = 0xA500AA0A
# A bank measures two rows of the image, r and r + 2. This is r for each bank in
# the order the sensor sends them (API manual p.11).
BANK_FIRST_ROW = (0, 12, 4, 16, 8, 20, 1, 13, 5, 17, 9, 21)
# POINT_ORDER[bank * MP_PER_BANK + mp] = row * GRID + col
POINT_ORDER = np.array([row * GRID + col for first in BANK_FIRST_ROW
                        for row in (first, first + 2) for col in range(GRID)])

# 20M mode sends every bank twice, at low and at high laser power
BANKS_20M = 24
LOW_POWER_MAX_MM = 2000

# word offsets inside a measurement-point record (see API manual p.28)
OFF_BINS = 1
OFF_NOISE = 149
OFF_P1_RADIAL, OFF_P1_X, OFF_P1_Y, OFF_P1_Z, OFF_P1_H, OFF_P1_ERR = 150, 151, 152, 153, 154, 155
OFF_P2_RADIAL, OFF_P2_H, OFF_P2_ERR = 156, 160, 161
OFF_P3_RADIAL, OFF_P3_H, OFF_P3_ERR = 162, 166, 167

# bin interval depends on the range mode; c/2 converts round-trip time to distance
BIN_NS = {"30mstd": 1.67, "30m15f": 1.67, "30m30f": 1.67, "40m": 2.22, "20m": 1.11}
C_MM_PER_NS = 299.792458
# Bin 0 is not distance zero: the histogram starts before the ranging origin
# (laser emission + internal delay). Measured against the sensor's own "nth Peak
# radial" field over 1830 strong near-field returns: 4.067 bins, std 0.085
# (a free slope+intercept fit independently put the zero crossing at 3.98).
# The manual does not document this value; override with --bin-offset.
BIN_ZERO_OFFSET = 4.07
# In 20M it depends on the laser power: (low, high), each measured over the
# distances it is used for.
BIN_ZERO_OFFSET_20M = (3.78, 3.16)

MARGIN = 16
PANEL_H = 160          # slider strip below the map
STATUS_H = 30
MIN_CELL = 8
WIN_W = 1160           # initial size; the window is resizable
WIN_H = 690
MIN_W, MIN_H = 760, 460

BG = (18, 18, 22)
FG = (228, 228, 232)
DIM = (120, 120, 132)
ACCENT = (90, 170, 255)
INVALID = (60, 60, 68)
PEAK_COLS = [(255, 96, 96), (255, 190, 60), (120, 220, 140)]


def turbo(t):
    t = float(np.clip(t, 0.0, 1.0))
    r = 34.61 + t * (1172.33 + t * (-10793.56 + t * (33300.12 + t * (-38394.49 + t * 14825.05))))
    g = 23.31 + t * (557.33 + t * (1225.33 + t * (-3574.96 + t * (1073.77 + t * 707.56))))
    b = 27.2 + t * (3211.1 + t * (-15327.97 + t * (27814.0 + t * (-22569.18 + t * 6838.66))))
    return (int(np.clip(r, 0, 255)), int(np.clip(g, 0, 255)), int(np.clip(b, 0, 255)))


TURBO_LUT = [turbo(i / 255.0) for i in range(256)]


class HistFrame:
    """Decodes one raw UVC frame into bins / peaks, laid out as the 24x24 image.

    In 20M mode every bank is measured twice, at low and then at high laser
    power. bins/noise/peaks/z hold the one chosen for each point, `power` says
    which (0 low, 1 high), and `other` has the bins/peaks/z that were not chosen.
    In the other modes there is one measurement, and `power` and `other` are None.
    """

    def __init__(self):
        self.bins = np.zeros((N_POINTS, N_BINS), np.int64)
        self.noise = np.zeros(N_POINTS)
        self.peaks = np.zeros((N_POINTS, 3, 3))   # [pt][peak][radial_mm, height, err]
        self.z = np.zeros(N_POINTS)
        self.power = None
        self.other = None
        self.ebd_ok = False

    def update(self, d, numbank):
        words = d[:numbank * BANK_STRIDE].view("<u4").reshape(numbank, -1, REC_STRIDE // 4)
        self.ebd_ok = bool(words[0, 0, 0] == EBD_MAGIC)
        mp = words[:, 2:]                         # line 0 is EBD, line 1 is unused
        if numbank != BANKS_20M:
            self.bins, self.noise, self.peaks, self.z = self._decode(mp)
            self.power = self.other = None
            return
        low, high = self._decode(mp[0::2]), self._decode(mp[1::2])
        use_high = self._prefer_high(low[3], high[3])

        def pick(which, a, b):
            return np.where(which.reshape((-1,) + (1,) * (a.ndim - 1)), a, b)

        self.bins, self.noise, self.peaks, self.z = (
            pick(use_high, h, l) for l, h in zip(low, high))
        self.power = use_high.astype(np.uint8)
        self.other = {name: pick(use_high, low[k], high[k])
                      for name, k in (("bins", 0), ("peaks", 2), ("z", 3))}

    @staticmethod
    def _decode(mp):
        """Words of (banks, 48) measurement points -> bins, noise, peaks, z by image position."""
        order = POINT_ORDER[:mp.shape[0] * MP_PER_BANK]
        mp = mp.reshape(-1, mp.shape[-1])
        bins = np.zeros((N_POINTS, N_BINS), np.int64)
        noise = np.zeros(N_POINTS)
        peaks = np.zeros((N_POINTS, 3, 3))
        z = np.zeros(N_POINTS)
        bins[order] = mp[:, OFF_BINS:OFF_BINS + N_BINS] & 0x3FFFF
        noise[order] = (mp[:, OFF_NOISE] & 0xFFFFFF) / 4.0
        for k, (ro, ho, eo) in enumerate((
                (OFF_P1_RADIAL, OFF_P1_H, OFF_P1_ERR),
                (OFF_P2_RADIAL, OFF_P2_H, OFF_P2_ERR),
                (OFF_P3_RADIAL, OFF_P3_H, OFF_P3_ERR))):
            peaks[order, k, 0] = (mp[:, ro] & 0xFFFFFF) / 4.0
            peaks[order, k, 1] = (mp[:, ho] & 0xFFFFFF) / 4.0
            peaks[order, k, 2] = mp[:, eo] & 0xFF
        z[order] = np.where(mp[:, OFF_P1_ERR] & 0xFF, 0, mp[:, OFF_P1_Z] & 0xFFFFFF) / 4.0
        return bins, noise, peaks, z

    @staticmethod
    def _prefer_high(z_low, z_high):
        """Sony's rule for 20M (make_hist_to_pcd): low power up to 2 m, high beyond.

        High also wins where low saw nothing. If low is beyond 2 m but high is
        not, low is kept. z is in mm, 0 for no return.
        """
        no_low = z_low == 0
        return no_low | ((z_low > LOW_POWER_MAX_MM) & (z_high > LOW_POWER_MAX_MM))

    def arrays(self):
        """Everything a .b2 export keeps of this frame, by array name."""
        out = {"bins": self.bins.astype(np.uint32), "peaks": self.peaks, "z": self.z}
        if self.power is not None:
            out["power"] = self.power
            for name, a in self.other.items():
                out[name + "_other"] = a.astype(np.uint32) if name == "bins" else a
        return out


REC_MAGIC = b"ASDT1REC"
REC_VERSION = 2          # v2 adds interleaved IMU records

IMU_HDR_NORMAL = 0x68
IMU_HDR_FSYNC = 0x6C     # this sample coincides with a measurement trigger


class ImuReader:
    """Reads IMU samples from the CDC port while HIST streams over UVC.

    In HIST mode the histogram comes over UVC but the IMU is emitted on the
    CDC interface (API manual p.31), between BEGIN IMU / END markers, as
    16-byte big-endian records. It only flows while the measurement cycle is
    running, so this must be started after the UVC stream is live.

    The device only sends it when its output format is "binary imu", which is
    not the default, so that is set here and the previous format put back on
    close. The setting is volatile either way: a reboot restores flformat.
    """

    def __init__(self, port, on_block=None):
        self.port = port
        self.on_block = on_block
        self.samples = 0
        self.blocks = 0
        self.error = None
        self._stop = threading.Event()
        self._ser = None
        self._restore = None
        self._skip_first = True
        self._buf = b""
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        try:
            import serial
            self._ser = serial.Serial(self.port, 0, timeout=0.3)
            self._enable_imu()
        except Exception as exc:
            self.error = str(exc)
            return
        while not self._stop.is_set():
            try:
                n = self._ser.in_waiting
                if n:
                    self._buf += self._ser.read(n)
                    self._drain()
                else:
                    time.sleep(0.01)
            except Exception as exc:
                self.error = str(exc)
                return

    def _enable_imu(self):
        read_until_quiet(self._ser)
        self._ser.write(b"format\r")
        now = read_until_quiet(self._ser)              # e.g. "ascii imuoff"
        for fmt in (b"ascii", b"binary", b"binz"):
            if fmt in now:
                self._restore = b"format " + fmt + (b" imu" if b"imuon" in now else b"")
        # Off, then on: the first block after that holds up to 1.25 s of samples
        # (and their triggers) from before the recording, and _drain drops it.
        self._ser.write(b"format ascii\r")
        read_until_quiet(self._ser)
        self._ser.write(b"format binary imu\r")

    def _drain(self):
        # keep whole BEGIN..END blocks, leave any partial tail in the buffer
        while True:
            i = self._buf.find(b"BEGIN IMU\r\n")
            if i < 0:
                if len(self._buf) > 65536:
                    self._buf = self._buf[-4096:]
                return
            start = i + 11
            # The payload is binary, so the END marker is not reliably preceded
            # by CRLF; search for it directly and trim a CRLF only if present.
            j = self._buf.find(b"END", start)
            if j < 0:
                return
            body = self._buf[start:j]
            if body.endswith(b"\r\n"):
                body = body[:-2]
            self._buf = self._buf[j + 3:]
            if self._skip_first:
                self._skip_first = False
                continue
            self.blocks += 1
            self.samples += sum(1 for k in range(len(body) // 16)
                                if body[k * 16] in (IMU_HDR_NORMAL, IMU_HDR_FSYNC))
            if self.on_block:
                self.on_block(body)

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2.0)
        try:
            if self._ser:
                self._ser.write((self._restore or b"format ascii") + b"\r")
                read_until_quiet(self._ser)
                self._ser.close()
        except Exception:
            pass


def decode_imu(body):
    """16-byte records -> (header, ax, ay, az, gx, gy, gz, temp, ts) tuples.

    Records with an unknown header byte are skipped: the CDC stream can be
    picked up mid-record, and a misaligned parse corrupts every field.
    Scaling (manual p.31): accel 4G full scale over 32768, gyro 500 deg/s.
    """
    out = []
    for k in range(len(body) // 16):
        rec = body[k * 16:(k + 1) * 16]
        if rec[0] not in (IMU_HDR_NORMAL, IMU_HDR_FSYNC):
            continue
        out.append(struct.unpack(">BhhhhhhBH", rec))
    return out


class Recorder:
    """Writes raw UVC frames to disk from a background thread.

    Raw frames are stored rather than decoded arrays: it is lossless, keeps
    everything the sensor sent (bins, all three peaks, EBD timestamps), and
    stays replayable if the decoding here ever changes. That costs ~12 MB/s at
    30 fps, so the write happens off the capture thread; if the disk cannot
    keep up the queue drops frames instead of stalling the viewer.

    Layout: a text header line (JSON-ish, newline terminated), then per frame
    a 16-byte record header (magic4 + u32 length + f64 monotonic timestamp)
    followed by the frame bytes.
    """

    def __init__(self, path, meta, maxqueue=16):
        self.path = path
        self.q = queue.Queue(maxsize=maxqueue)
        self.frames = 0
        self.imu_blocks = 0
        self.dropped = 0
        self.bytes = 0
        self._err = None
        self._stop = threading.Event()
        self._fh = open(path, "wb")
        self._fh.write(REC_MAGIC + struct.pack("<I", REC_VERSION))
        hdr = (repr(meta) + "\n").encode("utf-8")
        self._fh.write(struct.pack("<I", len(hdr)) + hdr)
        self._t0 = time.monotonic()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while True:
            item = self.q.get()
            if item is None:
                break
            ts, buf, kind = item
            try:
                self._fh.write(kind + struct.pack("<Id", len(buf), ts))
                self._fh.write(buf)
                if kind == b"FRM\x00":
                    self.frames += 1
                else:
                    self.imu_blocks += 1
                self.bytes += len(buf)
            except Exception as exc:          # disk full, unplugged media, ...
                self._err = str(exc)
                break

    def add(self, buf, kind=b"FRM\x00", ts=None):
        """Queue one record. ts is a time.monotonic() value, default now."""
        if self._err:
            return
        if ts is None:
            ts = time.monotonic()
        try:
            self.q.put_nowait((ts - self._t0, buf, kind))
        except queue.Full:
            self.dropped += 1

    def add_imu(self, body):
        self.add(body, kind=b"IMU\x00")

    @property
    def error(self):
        return self._err

    @property
    def seconds(self):
        return time.monotonic() - self._t0

    def close(self):
        try:
            self.q.put_nowait(None)
        except queue.Full:
            pass
        self._thread.join(timeout=5.0)
        try:
            self._fh.close()
        except Exception:
            pass
        return self.frames, self.dropped, self.bytes


def read_recording(path):
    """Yield (timestamp, frame_bytes) from a recording, with its metadata.

    Returns (meta, generator). Kept here so a recording can be replayed or
    analysed with the same decoder the viewer uses.
    """
    fh = open(path, "rb")
    if fh.read(8) != REC_MAGIC:
        fh.close()
        raise ValueError("{0}: not an AS-DT1 recording".format(path))
    ver = struct.unpack("<I", fh.read(4))[0]
    hlen = struct.unpack("<I", fh.read(4))[0]
    meta = fh.read(hlen).decode("utf-8").strip()

    def gen():
        try:
            while True:
                head = fh.read(16)
                if len(head) < 16:
                    return
                tag, ln, ts = head[:4], *struct.unpack("<Id", head[4:])
                if tag not in (b"FRM\x00", b"IMU\x00"):
                    return
                buf = fh.read(ln)
                if len(buf) < ln:
                    return
                yield ts, buf, tag
        finally:
            fh.close()

    return {"version": ver, "meta": meta}, gen()


class Layout:
    """Geometry derived from the current window size."""

    def __init__(self, w, h):
        self.w, self.h = w, h
        # the map is sized to whatever vertical room is left
        avail_h = h - 2 * MARGIN - PANEL_H - STATUS_H
        avail_w = (w - 3 * MARGIN) * 0.42
        self.cell = max(int(min(avail_h / GRID, avail_w / (GRID + ROW_STAGGER))), MIN_CELL)
        self.stagger = int(ROW_STAGGER * self.cell)     # x shift of odd rows, px
        self.map_w = GRID * self.cell + self.stagger
        self.map = pygame.Rect(MARGIN, MARGIN, self.map_w, GRID * self.cell)

        plot_x = MARGIN * 2 + self.map_w + 54
        plot_w = max(w - plot_x - MARGIN - 14, 160)
        plot_h = max(h - MARGIN - 22 - STATUS_H - 108, 110)
        self.plot = pygame.Rect(plot_x, MARGIN + 22, plot_w, plot_h)

        sl_x = MARGIN
        sl_w = max(self.map_w + 60, 200)
        sl_y = self.map.bottom + 34
        self.sl_near = (sl_x, sl_y, sl_w)
        self.sl_far = (sl_x, sl_y + 40, sl_w)
        self.sl_bin = (self.plot.x, self.plot.bottom + 86, max(self.plot.w - 40, 160))
        self.status_y = h - 22

    def cell_pos(self, r, c):
        """Top-left pixel of the cell for row r, column c."""
        return self.map.x + c * self.cell + (r % 2) * self.stagger, self.map.y + r * self.cell

    def pick(self, mx, my):
        """Measurement-point index under a pixel, or None outside the cells."""
        r = (my - self.map.y) // self.cell
        c = (mx - self.map.x - (r % 2) * self.stagger) // self.cell
        if 0 <= r < GRID and 0 <= c < GRID:
            return int(r * GRID + c)
        return None


class Slider:
    def __init__(self, x, y, w, lo, hi, value, label, fmt="{0}: {1:.2f} m"):
        self.rect = pygame.Rect(x, y, w, 14)
        self.lo, self.hi, self.value, self.label = lo, hi, value, label
        self.fmt = fmt
        self.dragging = False

    def place(self, x, y, w):
        self.rect = pygame.Rect(x, y, w, 14)

    def _px(self):
        return self.rect.x + int((self.value - self.lo) / (self.hi - self.lo) * self.rect.w)

    def handle(self, ev):
        if ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1 and \
                self.rect.inflate(14, 16).collidepoint(ev.pos):
            self.dragging = True
            self._set(ev.pos[0]); return True
        if ev.type == pygame.MOUSEBUTTONUP and ev.button == 1:
            self.dragging = False
        if ev.type == pygame.MOUSEMOTION and self.dragging:
            self._set(ev.pos[0]); return True
        return False

    def _set(self, x):
        f = float(np.clip((x - self.rect.x) / self.rect.w, 0, 1))
        self.value = self.lo + f * (self.hi - self.lo)

    def draw(self, s, font):
        pygame.draw.rect(s, (52, 52, 60), self.rect, border_radius=7)
        pygame.draw.rect(s, ACCENT, pygame.Rect(self.rect.x, self.rect.y,
                                                self._px() - self.rect.x, self.rect.h),
                         border_radius=7)
        pygame.draw.circle(s, FG, (self._px(), self.rect.centery), 8)
        s.blit(font.render(self.fmt.format(self.label, self.value), True, FG),
               (self.rect.x, self.rect.y - 18))


def draw_map(surf, lay, z_mm, near_m, far_m, sel):
    span = max(far_m - near_m, 1e-3)
    cell = lay.cell
    gap = 2 if cell >= 12 else 1
    for r in range(GRID):
        for c in range(GRID):
            z = z_mm[r * GRID + c] / 1000.0
            rect = pygame.Rect(*lay.cell_pos(r, c), cell - gap, cell - gap)
            if z <= 0:
                pygame.draw.rect(surf, INVALID, rect, width=1, border_radius=3)
            else:
                pygame.draw.rect(surf, TURBO_LUT[int(np.clip((z - near_m) / span, 0, 1) * 255)],
                                 rect, border_radius=3)
            if sel == r * GRID + c:
                pygame.draw.rect(surf, FG, rect.inflate(4, 4), width=2, border_radius=4)


def bin_zero(frame, sel, offsets):
    """Bin at distance zero for a point; high-power points in 20M have their own."""
    if frame.power is not None and frame.power[sel]:
        return offsets.get("bin_offset_high", offsets["bin_offset"])
    return offsets["bin_offset"]


def draw_plot(surf, font, lay, frame, sel, mm_per_bin, logscale, nbins, bin0=BIN_ZERO_OFFSET):
    plot = lay.plot
    pygame.draw.rect(surf, (26, 26, 32), plot, border_radius=4)

    nbins = int(np.clip(nbins, 1, N_BINS))
    b = frame.bins[sel][:nbins].astype(float)
    shown = np.log10(b + 1.0) if logscale else b
    top = max(shown.max(), 1e-9)
    bw = plot.w / nbins

    # horizontal gridlines
    for f in (0.25, 0.5, 0.75):
        y = plot.bottom - f * plot.h
        pygame.draw.line(surf, (44, 44, 52), (plot.x, y), (plot.right, y))

    for i, v in enumerate(shown):
        h = int(v / top * (plot.h - 4))
        if h > 0:
            pygame.draw.rect(surf, ACCENT,
                             pygame.Rect(plot.x + int(i * bw), plot.bottom - h,
                                         max(int(bw) - 1, 1), h))
    # ambient light floor
    if frame.noise[sel] > 0 and not logscale and top > 0:
        ny = plot.bottom - frame.noise[sel] / top * (plot.h - 4)
        if plot.y <= ny <= plot.bottom:
            pygame.draw.line(surf, (150, 150, 160), (plot.x, ny), (plot.right, ny), 1)
            surf.blit(font.render("noise", True, (150, 150, 160)), (plot.right - 44, ny - 16))

    # peaks the sensor reported, placed by their radial distance
    for k in range(3):
        radial, height, err = frame.peaks[sel, k]
        if err != 0 or radial <= 0:
            continue
        bin_pos = radial / mm_per_bin + bin0
        if not (0 <= bin_pos <= nbins):
            continue
        px = plot.x + bin_pos * bw
        pygame.draw.line(surf, PEAK_COLS[k], (px, plot.y), (px, plot.bottom), 1)
        surf.blit(font.render("P{0} {1:.0f}mm".format(k + 1, radial), True, PEAK_COLS[k]),
                  (min(px + 3, plot.right - 70), plot.y + 2 + k * 15))

    pygame.draw.rect(surf, (70, 70, 80), plot, width=1, border_radius=4)

    # x axis in metres
    for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
        bidx = frac * nbins
        dist_m = (bidx - bin0) * mm_per_bin / 1000.0
        x = plot.x + frac * plot.w
        pygame.draw.line(surf, (70, 70, 80), (x, plot.bottom), (x, plot.bottom + 4))
        lbl = font.render("{0:.1f}m".format(dist_m), True, DIM)
        surf.blit(lbl, (x - lbl.get_width() / 2, plot.bottom + 6))
    surf.blit(font.render("bin (0-{0})  ->  distance".format(nbins - 1), True, DIM),
              (plot.x, plot.bottom + 24))
    surf.blit(font.render("{0} counts{1}".format("log10 " if logscale else "", ""), True, DIM),
              (plot.x, plot.y - 18))

    r, c = divmod(sel, GRID)
    info = "point ({0},{1})  idx {2}   peak counts {3:.0f}   noise {4:.0f}".format(
        r, c, sel, b.max(), frame.noise[sel])
    if frame.power is not None:
        info += "   {0} power".format("high" if frame.power[sel] else "low")
    surf.blit(font.render(info, True, FG), (plot.x, plot.bottom + 44))


def main():
    ap = argparse.ArgumentParser(description="AS-DT1 full-waveform viewer")
    ap.add_argument("--node", default=None,
                    help="UVC node; on macOS the camera's unique ID (default: auto-detect)")
    ap.add_argument("--flmode", default=None, choices=sorted(BIN_NS),
                    help="range mode the device is in (sets the bin interval; "
                         "default: 20m if the frames are 20M frames, else 30mstd)")
    ap.add_argument("--max-range", type=float, default=5.0)
    ap.add_argument("--no-imu", action="store_true",
                    help="do not capture IMU from the CDC port while recording")
    ap.add_argument("--cdc-port", default=None,
                    help="CDC port the IMU is read from during HIST capture "
                         "(default: auto-detect)")
    ap.add_argument("--record-dir", default=".",
                    help="where [r] writes recordings (default: current dir)")
    ap.add_argument("--record", action="store_true",
                    help="start recording immediately on launch")
    ap.add_argument("--record-seconds", type=float, default=0.0,
                    help="with --record, stop and exit after this many seconds")
    ap.add_argument("--convert", action="store_true",
                    help="after each recording, decode it to Blosc2 (.b2) in "
                         "the background and delete the .rec once verified")
    ap.add_argument("--keep-rec", action="store_true",
                    help="with --convert, keep the raw .rec as well")
    ap.add_argument("--bin-offset", type=float, default=None,
                    help="bin index that corresponds to distance 0 (default: {0}; in 20M "
                         "{1} at low and {2} at high power; measured on this unit)".format(
                             BIN_ZERO_OFFSET, *BIN_ZERO_OFFSET_20M))
    ap.add_argument("--interval", type=int, default=-5, choices=[0, -1, -2, -3, -4, -5],
                    help="UVC fsync exposure: 0=1000ms, -1=500, -2=250, -3=125, "
                         "-4=62.5, -5=31.25ms (default -5, i.e. the fastest)")
    args = ap.parse_args()

    node = args.node or find_uvc_node()
    if node is None:
        sys.exit("No AS-DT1 UVC node. Switch to HIST mode first:\n"
                 "  uv run python viewer/asdt1_mode.py hist")

    args.cdc_port = args.cdc_port or find_cdc_port() or "/dev/ttyACM0"
    # A fresh HIST boot free-runs at 500 ms/frame; opening the stream sets the
    # measurement interval (see "Setting the Frame Rate using the UVC Protocol").
    cap = open_capture(node, args.interval, args.cdc_port)
    height = cap.height
    numbank = BANKS_20M if height == 504 else (6 if height == 126 else 12)
    if cap.width * height * 2 != numbank * BANK_STRIDE:
        cap.release()
        sys.exit("{0}x{1} frames do not hold a whole measurement; the device needs "
                 "flbank 1".format(cap.width, height))
    is_20m = numbank == BANKS_20M
    if args.flmode is None:
        args.flmode = "20m" if is_20m else "30mstd"
    elif (args.flmode == "20m") != is_20m:
        cap.release()
        sys.exit("--flmode {0} does not match the device: it is {1}in 20M mode".format(
            args.flmode, "" if is_20m else "not "))
    offsets = {"bin_offset": BIN_ZERO_OFFSET}
    if is_20m:
        offsets = dict(zip(("bin_offset", "bin_offset_high"), BIN_ZERO_OFFSET_20M))
    if args.bin_offset is not None:
        offsets = dict.fromkeys(offsets, args.bin_offset)
    mm_per_bin = BIN_NS[args.flmode] * C_MM_PER_NS / 2.0
    print("node {0}  {1}x{2}  banks={3}  {4:.1f} mm/bin  bin0={5}  interval {6}ms".format(
        node, cap.width, height, numbank, mm_per_bin,
        "/".join(str(v) for v in offsets.values()), INTERVAL_MS[args.interval]))

    pygame.init()
    screen = pygame.display.set_mode((WIN_W, WIN_H), pygame.RESIZABLE)
    pygame.display.set_caption("AS-DT1 waveform viewer")
    lay = Layout(WIN_W, WIN_H)
    font = pygame.font.SysFont("dejavusans", 13)
    clock = pygame.time.Clock()

    frame = HistFrame()
    sel = 12 * GRID + 12
    logscale = False
    rec = None
    imu = None
    converters = []

    def start_rec():
        name = time.strftime("asdt1_%Y%m%d_%H%M%S.rec")
        path = os.path.join(args.record_dir, name)
        meta = {"node": node, "banks": numbank, "mm_per_bin": round(mm_per_bin, 3),
                "bins_start_word": OFF_BINS, "flmode": args.flmode, **offsets,
                "interval_ms": INTERVAL_MS[args.interval], "frame_bytes": numbank * BANK_STRIDE,
                "imu": not args.no_imu, "cdc_port": args.cdc_port,
                "created": time.strftime("%Y-%m-%dT%H:%M:%S")}
        try:
            os.makedirs(args.record_dir, exist_ok=True)
            r = Recorder(path, meta)
        except Exception as exc:
            print("cannot record: {0}".format(exc))
            return None
        cap.recorder = r
        print("recording -> {0}".format(path))
        return r

    def start_imu(r):
        if args.no_imu:
            return None
        rd = ImuReader(args.cdc_port, on_block=r.add_imu)
        time.sleep(0.2)
        if rd.error:
            print("IMU unavailable ({0}); recording histograms only".format(rd.error))
            rd.close()
            return None
        return rd

    def stop_rec(r, rd):
        cap.recorder = None
        if rd is not None:
            rd.close()
        n, drop, nbytes = r.close()
        print("stopped: {0} frames, {1} IMU blocks ({2} samples), {3} dropped, "
              "{4:.1f} MB -> {5}".format(
                  n, r.imu_blocks, rd.samples if rd else 0, drop, nbytes / 1e6, r.path))
        if r.error:
            print("  write error: {0}".format(r.error))
            return
        if args.convert and n:
            convert_async(r.path, args.keep_rec)

    def convert_async(path, keep):
        """Decode a finished .rec to Blosc2 in the background.

        Runs off the capture thread so a long recording does not freeze the
        viewer, and the .rec is only removed once every frame of the export
        has been checked against it. Decoding in a child process keeps it off
        the GIL, so the viewer keeps rendering at full rate meanwhile.

        The thread is tracked in `converters` and joined before exit: it is a
        daemon, so leaving it unjoined would truncate the export whenever the
        viewer quits first (every --record-seconds run, for instance).
        """
        def work():
            out = os.path.splitext(path)[0] + ".b2"
            here = os.path.dirname(os.path.abspath(__file__))
            cmd = [sys.executable, os.path.join(here, "asdt1_replay.py"),
                   path, "--b2nd", out]
            if not keep:
                cmd.append("--verify-then-remove")
            try:
                subprocess.run(cmd, check=True)
            except Exception as exc:
                print("convert failed for {0}: {1} (the .rec is kept)".format(
                    path, exc))

        t = threading.Thread(target=work, daemon=True)
        converters.append(t)
        t.start()

    if args.record:
        rec = start_rec()
        if rec is not None:
            imu = start_imu(rec)
    near_sl = Slider(*lay.sl_near, 0.0, args.max_range, 0.0, "near")
    far_sl = Slider(*lay.sl_far, 0.0, args.max_range, 2.0, "far")
    # how many of the 144 bins to show; label doubles as the distance it spans
    bin_sl = Slider(*lay.sl_bin, 8, N_BINS, N_BINS, "range", fmt="{0}: {1:.0f} bins")

    def relayout(w, h):
        # Clamp to the window we actually have. MIN_W/MIN_H used to be forced
        # on the window itself; now that the compositor owns the size, a
        # smaller window has to render smaller rather than overflow it.
        lay2 = Layout(w, h)
        near_sl.place(*lay2.sl_near)
        far_sl.place(*lay2.sl_far)
        bin_sl.place(*lay2.sl_bin)
        return lay2

    running = True
    try:
        while running:
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    running = False
                elif ev.type == pygame.VIDEORESIZE:
                    # Lay out to the size the window actually took, and do not
                    # call set_mode() to impose one. Under XWayland that fights
                    # the compositor: set_mode() re-asserts a size while the
                    # drag is still going, which cancels it out and pins the
                    # window near its old size. Layout clamps its own geometry,
                    # so a window below MIN_W/MIN_H degrades rather than breaks.
                    screen = pygame.display.get_surface()
                    lay = relayout(*screen.get_size())
                elif ev.type == pygame.KEYDOWN:
                    if ev.key in (pygame.K_ESCAPE, pygame.K_q):
                        running = False
                    elif ev.key == pygame.K_l:
                        logscale = not logscale
                    elif ev.key == pygame.K_r:
                        if rec is None:
                            rec = start_rec()
                            if rec is not None:
                                imu = start_imu(rec)
                        else:
                            stop_rec(rec, imu)
                            rec = None
                            imu = None
                    elif ev.key == pygame.K_a:
                        valid = frame.z[frame.z > 0] / 1000.0
                        if valid.size > 8:
                            near_sl.value = max(float(np.percentile(valid, 2)), 0.0)
                            far_sl.value = float(np.percentile(valid, 98))
                elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                    hit = lay.pick(*ev.pos)
                    if hit is not None:
                        sel = hit
                near_sl.handle(ev)
                far_sl.handle(ev)
                bin_sl.handle(ev)
            if near_sl.value > far_sl.value - 0.05:
                if near_sl.dragging:
                    near_sl.value = max(far_sl.value - 0.05, near_sl.lo)
                else:
                    far_sl.value = min(near_sl.value + 0.05, far_sl.hi)

            ret, d = cap.read()      # also hands the frame to the recorder
            if ret:
                frame.update(d, numbank)

            if rec is not None and args.record_seconds > 0 and \
                    rec.seconds >= args.record_seconds:
                stop_rec(rec, imu)
                rec = None
                imu = None
                running = False

            nbins = int(round(bin_sl.value))
            # label shows both the bin count and the distance that window spans
            bin_sl.fmt = "{0}: {1:.0f} bins = 0 - %.1f m" % (
                (nbins - bin_zero(frame, sel, offsets)) * mm_per_bin / 1000.0)
            screen.fill(BG)
            draw_map(screen, lay, frame.z, near_sl.value, far_sl.value, sel)
            draw_plot(screen, font, lay, frame, sel, mm_per_bin, logscale, nbins,
                      bin_zero(frame, sel, offsets))
            near_sl.draw(screen, font)
            far_sl.draw(screen, font)
            bin_sl.draw(screen, font)
            nvalid = int((frame.z > 0).sum())
            status = ("{0}  points {1}/{2}   {3:.0f} fps   "
                      "[click] select  [l] log  [a] auto-range  [r] record  [q] quit").format(
                "EBD ok" if frame.ebd_ok else "EBD NG", nvalid, N_POINTS, clock.get_fps())
            screen.blit(font.render(status, True, DIM), (MARGIN, lay.status_y))
            if rec is not None:
                txt = "REC {0:.0f}s  {1} frames  {2:.0f} MB".format(
                    rec.seconds, rec.frames, rec.bytes / 1e6)
                if imu is not None:
                    txt += "  imu {0}".format(imu.samples)
                elif not args.no_imu:
                    txt += "  (no imu)"
                if rec.dropped:
                    txt += "  ({0} dropped)".format(rec.dropped)
                if rec.error:
                    txt = "REC FAILED: {0}".format(rec.error)
                lbl = font.render(txt, True, (255, 110, 110))
                lx = lay.w - lbl.get_width() - MARGIN
                pygame.draw.circle(screen, (255, 70, 70), (lx - 12, lay.status_y + 7), 5)
                screen.blit(lbl, (lx, lay.status_y))
            pygame.display.flip()
            clock.tick(60)
    finally:
        if rec is not None:
            stop_rec(rec, imu)
        cap.release()
        pygame.quit()
        live = [t for t in converters if t.is_alive()]
        if live:
            print("waiting for {0} conversion(s) to finish...".format(len(live)))
            for t in live:
                t.join()


if __name__ == "__main__":
    main()
