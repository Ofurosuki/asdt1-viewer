#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Switch the AS-DT1 between CDC (point cloud) and HIST (full waveform) firmware.

The SDK's com_change_flstart() enumerates UVC devices via v4l2-ctl, which is not
always installed, so this sends the flstart/reboot pair over CDC directly.

  uv run python viewer/asdt1_mode.py --show
  uv run python viewer/asdt1_mode.py hist
  uv run python viewer/asdt1_mode.py cdc
"""
import argparse
import glob
import os
import sys
import time

SDK_SRC = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "SDK_for_AS-DT1_Ver1.01", "application", "src",
)
sys.path.insert(0, os.path.normpath(SDK_SRC))
from API.as_dt1_api_pcd import as_dt1_api_pcd  # noqa: E402

REBOOT_WAIT = 8.0


def find_cdc_port():
    """First CDC port whose USB VID/PID matches the AS-DT1."""
    import serial.tools.list_ports as lp
    for p in lp.comports():
        if p.vid == 0x054C and p.pid == 0x0FC4:
            return p.device
    return None


def find_uvc_node():
    """Video node belonging to the AS-DT1 (not some other camera on the bus)."""
    import subprocess
    for node in sorted(glob.glob("/dev/video*")):
        try:
            out = subprocess.run(
                ["udevadm", "info", "--query=property", "-n", node],
                capture_output=True, text=True, timeout=5).stdout
        except Exception:
            continue
        if "ID_VENDOR_ID=054c" in out and "ID_MODEL_ID=0fc4" in out:
            # only capture nodes can be read; metadata nodes cannot
            if "ID_V4L_CAPABILITIES=:capture:" in out:
                return node
    return None


def show():
    port = find_cdc_port()
    uvc = find_uvc_node()
    if port:
        api = as_dt1_api_pcd()
        ser = api.com_open_com(serial_port=port)
        if ser:
            print("mode        : {0}".format(api.firmware_kind or "?"))
            print("firmware    : {0}".format(api.firmware_version))
            print("serial      : {0}".format(api.serial_number))
            print("range mode  : {0}".format(api.flmode))
            api.com_close_com(ser)
    else:
        print("mode        : HIST (no CDC port exposed)" if uvc else "mode        : not found")
    print("cdc port    : {0}".format(port or "-"))
    print("uvc node    : {0}".format(uvc or "-"))


def switch(target):
    port = find_cdc_port()
    if target == "hist":
        if port is None:
            if find_uvc_node():
                print("already in HIST mode ({0})".format(find_uvc_node()))
                return 0
            print("AS-DT1 not found", file=sys.stderr)
            return 1
        cmd = "flstart hist"
    else:
        if port is None:
            print("No CDC port. The device is in HIST mode, which exposes no serial\n"
                  "control channel, so it cannot be switched back from software.\n"
                  "Unplug and replug the AS-DT1, then run this again.", file=sys.stderr)
            return 1
        cmd = "flstart cdc"

    api = as_dt1_api_pcd()
    ser = api.com_open_com(serial_port=port)
    if ser is None:
        print("could not open {0}".format(port), file=sys.stderr)
        return 1
    current = api.firmware_kind
    print("current mode: {0}  ({1})".format(current, port))
    if current.lower().find(target) >= 0:
        print("already in {0} mode".format(target.upper()))
        api.com_close_com(ser)
        return 0

    print("sending: {0}".format(cmd))
    api.com_send_recv(ser, cmd)
    print("sending: reboot")
    api.com_send(ser, "reboot")
    time.sleep(0.5)
    api.com_close_com(ser)

    print("waiting {0:.0f}s for re-enumeration...".format(REBOOT_WAIT))
    time.sleep(REBOOT_WAIT)
    show()
    return 0


def main():
    ap = argparse.ArgumentParser(description="AS-DT1 firmware mode switch")
    ap.add_argument("target", nargs="?", choices=["cdc", "hist"], help="mode to switch to")
    ap.add_argument("--show", action="store_true", help="just report the current mode")
    args = ap.parse_args()
    if args.show or not args.target:
        show()
        return 0
    return switch(args.target)


if __name__ == "__main__":
    sys.exit(main())
