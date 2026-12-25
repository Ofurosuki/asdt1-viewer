#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Finding the AS-DT1 and reading raw HIST frames from it, on Linux and macOS.

HIST data travels as UVC video labelled YUY2, but the bytes are binary records,
so any colour conversion on the way in destroys them.

  Linux : V4L2 through OpenCV, with conversion turned off.
  macOS : AVFoundation, asking for the camera's own 'yuvs' format so the bytes
          pass through untouched. OpenCV cannot be used here: its AVFoundation
          backend always converts to BGR. macOS also keeps the UVC controls to
          itself, so the measurement interval is set over CDC ("fsync") instead
          of through the UVC exposure control.
"""
import glob
import os
import subprocess
import sys
import threading
import time

import numpy as np

USB_VID, USB_PID = 0x054C, 0x0FC4
IS_MAC = sys.platform == "darwin"

SDK_NAME = "SDK_for_AS-DT1_Ver1.01"

# --interval value (the UVC exposure setting, manual p.22) -> milliseconds
INTERVAL_MS = {0: 1000.0, -1: 500.0, -2: 250.0, -3: 125.0, -4: 62.5, -5: 31.25}


def add_sdk_to_path():
    """Make the Sony SDK's `API` package importable.

    Looks at $ASDT1_SDK, then in this repository, then next to it.
    """
    repo = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    roots = [os.path.join(repo, SDK_NAME),
             os.path.join(os.path.dirname(repo), SDK_NAME)]
    if os.environ.get("ASDT1_SDK"):
        roots.insert(0, os.path.expanduser(os.environ["ASDT1_SDK"]))
    for root in roots:
        src = os.path.join(root, "application", "src")
        if os.path.isdir(os.path.join(src, "API")):
            sys.path.insert(0, src)
            return src
    sys.exit("Sony AS-DT1 SDK not found. Looked in:\n  {0}\n"
             "See README.md (Setup), or set ASDT1_SDK.".format("\n  ".join(roots)))


def find_cdc_port():
    """First CDC port whose USB VID/PID matches the AS-DT1."""
    import serial.tools.list_ports as lp
    for p in lp.comports():
        if p.vid == USB_VID and p.pid == USB_PID:
            return p.device
    return None


def read_until_quiet(ser, quiet=0.06, limit=0.5):
    """Read from the CDC port until nothing arrives for `quiet` seconds.

    Also needed before closing a port the IMU is streaming on: whatever is left
    unread stays queued and comes out in front of the next session's replies.
    """
    data = b""
    start = last = time.monotonic()
    while last - start < limit and time.monotonic() - last < quiet:
        n = ser.in_waiting
        if n:
            data += ser.read(n)
            last = time.monotonic()
        else:
            time.sleep(0.005)
    return data


def find_uvc_node():
    """The AS-DT1's video device (not some other camera), or None.

    A /dev/video* path on Linux, an AVFoundation unique ID on macOS.
    """
    if IS_MAC:
        devs = _avf_devices()
        return str(devs[0].uniqueID()) if devs else None
    for node in sorted(glob.glob("/dev/video*")):
        try:
            out = subprocess.run(
                ["udevadm", "info", "--query=property", "-n", node],
                capture_output=True, text=True, timeout=5).stdout
        except Exception:
            continue
        # only capture nodes can be read; metadata nodes cannot
        if ("ID_VENDOR_ID=054c" in out and "ID_MODEL_ID=0fc4" in out
                and "ID_V4L_CAPABILITIES=:capture:" in out):
            return node
    return None


def open_capture(node, interval, cdc_port=None):
    """Open the HIST stream at the given --interval setting.

    The returned object has width, height, read() -> (ok, uint8 array),
    release(), and a `recorder` attribute. While `recorder` is set, every frame
    is passed to recorder.add().
    """
    if IS_MAC:
        return AVFCapture(node, interval, cdc_port)
    return V4L2Capture(node, interval)


class V4L2Capture:
    def __init__(self, node, interval):
        import cv2
        self.recorder = None
        self._cap = cv2.VideoCapture(node, cv2.CAP_V4L2)
        if not self._cap.isOpened():
            sys.exit("could not open {0}".format(node))
        self._cap.set(cv2.CAP_PROP_FORMAT, -1)
        self._cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
        self._cap.set(cv2.CAP_PROP_EXPOSURE, interval)
        self.width = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    def read(self):
        ok, raw = self._cap.read()
        if not ok:
            return False, None
        d = np.frombuffer(raw, dtype=np.uint8).ravel()
        if d.size < self.width * self.height * 2:
            return False, None
        if self.recorder is not None:
            # copy: the capture buffer is reused by the next read
            self.recorder.add(d.tobytes())
        return True, d

    def release(self):
        self._cap.release()


# --- macOS -----------------------------------------------------------------

_YUVS = int.from_bytes(b"yuvs", "big")      # YUY2 byte order, the native format
_delegate_class = None


def _avf_devices():
    import AVFoundation as AV
    want = "VendorID_{0} ProductID_{1}".format(USB_VID, USB_PID)
    return [d for d in AV.AVCaptureDevice.devicesWithMediaType_(AV.AVMediaTypeVideo)
            if want in str(d.modelID())]


def _require_camera_access():
    """macOS treats the AS-DT1 as a camera, so the terminal app needs access."""
    import AVFoundation as AV
    status = AV.AVCaptureDevice.authorizationStatusForMediaType_(AV.AVMediaTypeVideo)
    if status == AV.AVAuthorizationStatusNotDetermined:
        print("waiting for camera permission (see the macOS dialog)...", flush=True)
        done = threading.Event()

        def answered(_granted):      # must return None: the block is void
            done.set()

        AV.AVCaptureDevice.requestAccessForMediaType_completionHandler_(
            AV.AVMediaTypeVideo, answered)
        done.wait(120)
        status = AV.AVCaptureDevice.authorizationStatusForMediaType_(AV.AVMediaTypeVideo)
    if status != AV.AVAuthorizationStatusAuthorized:
        sys.exit("No camera permission. Allow your terminal app under System Settings >\n"
                 "Privacy & Security > Camera, restart it, and try again.")


def _make_delegate(owner):
    # An Objective-C class can only be registered once per process.
    global _delegate_class
    if _delegate_class is None:
        import objc
        from Foundation import NSObject

        class ASDT1FrameDelegate(NSObject, protocols=[objc.protocolNamed(
                "AVCaptureVideoDataOutputSampleBufferDelegate")]):
            def captureOutput_didOutputSampleBuffer_fromConnection_(self, _o, sample, _c):
                self.owner._on_sample(sample)

            def captureOutput_didDropSampleBuffer_fromConnection_(self, _o, _s, _c):
                self.owner._on_drop()

        _delegate_class = ASDT1FrameDelegate
    d = _delegate_class.alloc().init()
    d.owner = owner
    return d


class AVFCapture:
    """Raw frames through AVFoundation.

    Frames arrive on a dispatch queue and go to the recorder from there, not
    from read(): macOS blocks the main thread while a window is being dragged
    or resized, and a recording must not lose frames to that. read() only
    serves the display, so it returns the newest frame and skips older ones.
    """

    def __init__(self, node, interval, cdc_port=None):
        import AVFoundation as AV
        import CoreMedia
        import Quartz
        from dispatch import dispatch_queue_create
        self._quartz, self._coremedia = Quartz, CoreMedia
        self.recorder = None
        self.error = None
        self._cond = threading.Condition()
        self._frame = None
        self._count = 0

        _require_camera_access()
        dev = next((d for d in _avf_devices() if str(d.uniqueID()) == node), None)
        if dev is None:
            sys.exit("could not open {0}".format(node))
        dim = CoreMedia.CMVideoFormatDescriptionGetDimensions(
            dev.activeFormat().formatDescription())
        self.width, self.height = dim.width, dim.height

        inp, err = AV.AVCaptureDeviceInput.deviceInputWithDevice_error_(dev, None)
        if inp is None:
            sys.exit("could not open {0}: {1}".format(node, err))
        out = AV.AVCaptureVideoDataOutput.alloc().init()
        out.setVideoSettings_({Quartz.kCVPixelBufferPixelFormatTypeKey: _YUVS})
        out.setAlwaysDiscardsLateVideoFrames_(False)
        # keep a reference: AVFoundation does not retain its delegate
        self._delegate = _make_delegate(self)
        out.setSampleBufferDelegate_queue_(
            self._delegate, dispatch_queue_create(b"asdt1.capture", None))

        self._session = AV.AVCaptureSession.alloc().init()
        self._session.beginConfiguration()
        self._session.addInput_(inp)
        self._session.addOutput_(out)
        self._session.commitConfiguration()
        self._session.startRunning()
        self._set_interval(cdc_port, INTERVAL_MS[interval])
        self._settle(INTERVAL_MS[interval])

    def _settle(self, ms):
        """Wait out the start of the stream.

        After a change to a slower interval, the frame following the first one
        never arrives, and nothing reports it as dropped. Returning only once
        two frames are in keeps that hole out of recordings.
        """
        with self._cond:
            seen = self._count
            if not self._cond.wait_for(lambda: self._count >= seen + 2,
                                       timeout=4 * ms / 1000.0 + 3.0):
                print("the AS-DT1 is not sending frames; try replugging it")

    @staticmethod
    def _set_interval(port, ms):
        try:
            import serial
            with serial.Serial(port or find_cdc_port(), 0, timeout=0.3) as ser:
                read_until_quiet(ser)
                ser.write("fsync {0:g}\r".format(ms).encode())
                reply = read_until_quiet(ser, quiet=0.2)
            if b"fsync" not in reply or b"err" in reply or b"illegal" in reply:
                raise RuntimeError("unexpected reply {0!r}".format(reply[:60]))
        except Exception as exc:
            print("could not set the measurement interval over CDC ({0}); "
                  "using the rate the device is already at".format(exc))

    def _on_sample(self, sample):
        try:
            buf = self._copy(sample)
        except Exception as exc:      # an exception here would abort the process
            if self.error is None:
                print("capture error: {0}".format(exc), flush=True)
            self.error = str(exc)
            self._on_drop()
            return
        rec = self.recorder
        if rec is not None:
            # The presentation time is on the time.monotonic() clock and steady
            # to ~0.03 ms. Arrival here is ~29 ms later (the USB transfer) and
            # jitters by several ms whenever Python is busy drawing.
            cm = self._coremedia
            rec.add(buf, ts=cm.CMTimeGetSeconds(
                cm.CMSampleBufferGetPresentationTimeStamp(sample)))
        with self._cond:
            self._frame = buf
            self._count += 1
            self._cond.notify()

    def _copy(self, sample):
        q = self._quartz
        pb = self._coremedia.CMSampleBufferGetImageBuffer(sample)
        q.CVPixelBufferLockBaseAddress(pb, q.kCVPixelBufferLock_ReadOnly)
        try:
            w, h = q.CVPixelBufferGetWidth(pb), q.CVPixelBufferGetHeight(pb)
            stride = q.CVPixelBufferGetBytesPerRow(pb)
            if q.CVPixelBufferGetPixelFormatType(pb) != _YUVS or \
                    (w, h) != (self.width, self.height):
                raise RuntimeError("macOS delivered a converted frame")
            buf = bytes(q.CVPixelBufferGetBaseAddress(pb).as_buffer(stride * h))
        finally:
            q.CVPixelBufferUnlockBaseAddress(pb, q.kCVPixelBufferLock_ReadOnly)
        if stride != w * 2:           # rows may be padded for alignment
            buf = np.frombuffer(buf, np.uint8).reshape(h, stride)[:, :w * 2].tobytes()
        return buf

    def _on_drop(self):
        rec = self.recorder
        if rec is not None:
            rec.dropped += 1

    def read(self):
        """Newest frame not returned yet; (False, None) if none comes in 50 ms.

        The short wait keeps the window responsive at slow intervals.
        """
        with self._cond:
            if self._frame is None:
                self._cond.wait(0.05)
            buf, self._frame = self._frame, None
        if buf is None:
            return False, None
        return True, np.frombuffer(buf, dtype=np.uint8)

    def release(self):
        self._session.stopRunning()
