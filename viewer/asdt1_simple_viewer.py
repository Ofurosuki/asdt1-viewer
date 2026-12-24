#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Simple AS-DT1 depth viewer built on the Sony AS-DT1 SDK.

Shows the 24x24 point cloud as a depth-coloured image. Two sliders set the
near/far distance that the colour map is stretched over.

  python3 asdt1_simple_viewer.py [--port /dev/ttyACM0] [--cycle 100]
"""
import argparse
import os
import sys

import numpy as np
import pygame

SDK_SRC = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "SDK_for_AS-DT1_Ver1.01", "application", "src",
)
sys.path.insert(0, os.path.normpath(SDK_SRC))
from API.as_dt1_api_pcd import as_dt1_api_pcd  # noqa: E402

GRID = 24                      # sensor is a 24x24 measurement-point array
N_POINTS = GRID * GRID
CELL = 22                      # pixels per measurement point
ROW_SHIFT = CELL // 2          # odd rows sit half a column right of even rows
MARGIN = 20
PANEL_H = 118                  # slider panel height
VIEW_W = GRID * CELL + ROW_SHIFT
WIN_W = VIEW_W + 2 * MARGIN + 90   # +90 for the colour bar
WIN_H = GRID * CELL + 2 * MARGIN + PANEL_H

BG = (18, 18, 22)
FG = (228, 228, 232)
DIM = (120, 120, 132)
ACCENT = (90, 170, 255)
INVALID = (38, 38, 44)


def turbo(t):
    """Approximate the Turbo colour map. t in [0,1] -> (r,g,b) 0-255."""
    t = float(np.clip(t, 0.0, 1.0))
    r = 34.61 + t * (1172.33 + t * (-10793.56 + t * (33300.12 + t * (-38394.49 + t * 14825.05))))
    g = 23.31 + t * (557.33 + t * (1225.33 + t * (-3574.96 + t * (1073.77 + t * 707.56))))
    b = 27.2 + t * (3211.1 + t * (-15327.97 + t * (27814.0 + t * (-22569.18 + t * 6838.66))))
    return (int(np.clip(r, 0, 255)), int(np.clip(g, 0, 255)), int(np.clip(b, 0, 255)))


TURBO_LUT = [turbo(i / 255.0) for i in range(256)]


class Slider:
    """Horizontal drag slider over a float range."""

    def __init__(self, x, y, w, lo, hi, value, label):
        self.rect = pygame.Rect(x, y, w, 16)
        self.lo, self.hi = lo, hi
        self.value = value
        self.label = label
        self.dragging = False

    def _pos(self):
        f = (self.value - self.lo) / (self.hi - self.lo)
        return self.rect.x + int(f * self.rect.w)

    def handle(self, event):
        """Return True if the value changed."""
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            hit = self.rect.inflate(16, 18)
            if hit.collidepoint(event.pos):
                self.dragging = True
                self._set_from_x(event.pos[0])
                return True
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            self.dragging = False
        elif event.type == pygame.MOUSEMOTION and self.dragging:
            self._set_from_x(event.pos[0])
            return True
        return False

    def _set_from_x(self, x):
        f = (x - self.rect.x) / self.rect.w
        self.value = self.lo + float(np.clip(f, 0.0, 1.0)) * (self.hi - self.lo)

    def draw(self, surf, font):
        pygame.draw.rect(surf, (52, 52, 60), self.rect, border_radius=8)
        fill = pygame.Rect(self.rect.x, self.rect.y, self._pos() - self.rect.x, self.rect.h)
        pygame.draw.rect(surf, ACCENT, fill, border_radius=8)
        pygame.draw.circle(surf, FG, (self._pos(), self.rect.centery), 10)
        txt = font.render("{0}: {1:.2f} m".format(self.label, self.value), True, FG)
        surf.blit(txt, (self.rect.x, self.rect.y - 20))


def draw_cloud(surf, z_grid, near, far):
    """Draw the depth image. z_grid is (24,24) in metres, <=0 means no return."""
    span = max(far - near, 1e-3)
    for row in range(GRID):
        for col in range(GRID):
            z = z_grid[row, col]
            x = MARGIN + col * CELL + (row % 2) * ROW_SHIFT
            y = MARGIN + row * CELL
            rect = pygame.Rect(x, y, CELL - 2, CELL - 2)
            if not np.isfinite(z) or z <= 0:
                # outline, not a fill, so "no return" never reads as "very near"
                pygame.draw.rect(surf, INVALID, rect, width=1, border_radius=3)
                continue
            idx = int(np.clip((z - near) / span, 0.0, 1.0) * 255)
            pygame.draw.rect(surf, TURBO_LUT[idx], rect, border_radius=3)


def draw_colorbar(surf, font, near, far):
    bar = pygame.Rect(MARGIN + VIEW_W + 22, MARGIN, 18, GRID * CELL - 2)
    for i in range(bar.h):
        # top of the bar is the far end so it reads like the scene
        c = TURBO_LUT[int((1.0 - i / max(bar.h - 1, 1)) * 255)]
        pygame.draw.line(surf, c, (bar.x, bar.y + i), (bar.right, bar.y + i))
    pygame.draw.rect(surf, DIM, bar, width=1)
    surf.blit(font.render("{0:.2f}".format(far), True, DIM), (bar.x - 2, bar.y - 18))
    surf.blit(font.render("{0:.2f}".format(near), True, DIM), (bar.x - 2, bar.bottom + 4))


def autorange(z_grid):
    """Percentile fit of the colour window to the current frame."""
    valid = z_grid[(z_grid > 0) & np.isfinite(z_grid)]
    if valid.size < 8:
        return None
    lo = float(np.percentile(valid, 2))
    hi = float(np.percentile(valid, 98))
    if hi - lo < 0.05:
        lo, hi = lo - 0.025, hi + 0.025
    return max(lo, 0.0), hi


def main():
    ap = argparse.ArgumentParser(description="Simple AS-DT1 depth viewer")
    ap.add_argument("--port", default="/dev/ttyACM0", help="CDC serial port")
    ap.add_argument("--serial-number", default="", help="AS-DT1 serial number (instead of --port)")
    ap.add_argument("--cycle", type=float, default=100.0, help="fsync capture cycle in ms")
    ap.add_argument("--max-range", type=float, default=5.0, help="slider upper limit in m")
    args = ap.parse_args()

    api = as_dt1_api_pcd()
    if args.serial_number:
        ser = api.com_open_com(serial_number=args.serial_number)
    else:
        ser = api.com_open_com(serial_port=args.port)
    if ser is None:
        sys.exit("AS-DT1 not found ({0})".format(api.return_status))
    print("connected: fw={0} sn={1}".format(api.firmware_version, api.serial_number))

    api.com_set_format(ser, format="binary", imu=False)
    api.com_fsync_cap(ser, cycle=args.cycle)

    pygame.init()
    screen = pygame.display.set_mode((WIN_W, WIN_H))
    pygame.display.set_caption("AS-DT1 simple viewer")
    font = pygame.font.SysFont("dejavusans", 14)
    clock = pygame.time.Clock()

    panel_y = MARGIN + GRID * CELL + 28
    sl_w = WIN_W - 2 * MARGIN - 20
    near_sl = Slider(MARGIN, panel_y, sl_w, 0.0, args.max_range, 0.0, "near")
    far_sl = Slider(MARGIN, panel_y + 46, sl_w, 0.0, args.max_range, 2.0, "far")

    z_grid = np.zeros((GRID, GRID))
    did_autofit = False
    running = True
    try:
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key in (pygame.K_ESCAPE, pygame.K_q):
                        running = False
                    elif event.key == pygame.K_a:
                        fit = autorange(z_grid)
                        if fit:
                            near_sl.value, far_sl.value = fit
                near_sl.handle(event)
                far_sl.handle(event)
            # keep near strictly below far
            if near_sl.value > far_sl.value - 0.05:
                if near_sl.dragging:
                    near_sl.value = max(far_sl.value - 0.05, near_sl.lo)
                else:
                    far_sl.value = min(near_sl.value + 0.05, far_sl.hi)

            try:
                pcd = api.com_capture_pcd(serial_fh=ser)
                # pcd[0] is the 1st-peak cloud, (576,3) in metres
                z = np.asarray(pcd[0], dtype=float)[:, 2]
                if z.size == N_POINTS:
                    z_grid = z.reshape(GRID, GRID)
                    if not did_autofit:
                        fit = autorange(z_grid)
                        if fit:
                            near_sl.value, far_sl.value = fit
                            did_autofit = True
            except Exception as exc:  # a dropped frame should not kill the viewer
                print("capture failed: {0}".format(exc))

            screen.fill(BG)
            draw_cloud(screen, z_grid, near_sl.value, far_sl.value)
            draw_colorbar(screen, font, near_sl.value, far_sl.value)
            near_sl.draw(screen, font)
            far_sl.draw(screen, font)

            valid = z_grid[(z_grid > 0) & np.isfinite(z_grid)]
            info = "points {0}/{1}   {2}   {3:.0f} fps   [a] auto-range  [q] quit".format(
                valid.size, N_POINTS,
                "z {0:.2f}-{1:.2f} m".format(valid.min(), valid.max()) if valid.size else "no return",
                clock.get_fps(),
            )
            screen.blit(font.render(info, True, DIM), (MARGIN, WIN_H - 24))
            pygame.display.flip()
            clock.tick(60)
    finally:
        api.com_fsync_cap(ser, cycle=0)
        api.com_close_com(ser)
        pygame.quit()
        print("closed")


if __name__ == "__main__":
    main()
