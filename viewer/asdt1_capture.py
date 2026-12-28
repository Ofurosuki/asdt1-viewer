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
import subprocess
import sys
import threading
import time

import numpy as np

USB_VID, USB_PID = 0x054C, 0x0FC4
IS_MAC = sys.platform == "darwin"

# --interval value (the UVC exposure setting, manual p.22) -> milliseconds
INTERVAL_MS = {0: 1000.0, -1: 500.0, -2: 250.0, -3: 125.0, -4: 62.5, -5: 31.25}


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


def set_interval(port, ms):
    """Set the measurement interval over CDC.

    The UVC exposure control is the documented way to do this, but on Linux
    OpenCV's CAP_PROP_EXPOSURE silently does nothing here: set() returns True
    and the value reads back 0.0 whatever is written, and the device keeps its
    previous rate. Writing "fsync <ms>" on the CDC port is what actually takes,
    on both platforms, so both use it.
    """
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


def open_capture(node, interval, cdc_port=None):
    """Open the HIST stream at the given --interval setting.

    The returned object has width, height, read() -> (ok, uint8 array),
    release(), and a `recorder` attribute. While `recorder` is set, every frame
    is passed to recorder.add().
    """
    if IS_MAC:
        return AVFCapture(node, interval, cdc_port)
    return V4L2Capture(node, interval, cdc_port)


class V4L2Capture:
    """HIST stream on Linux, read on its own thread.

    Reading inline in the draw loop loses frames: a slow paint -- resizing the
    window, say -- delays the next read past the 31.25 ms the sensor allows,
    and the frame is gone. Measured while dragging the window, that cost 3
    frames in 171. macOS does not have the problem because AVFoundation
    delivers on its own queue, so this gives Linux the same shape: the thread
    reads as fast as the device produces and hands recording off itself, and
    the draw loop takes whatever frame is current.
    """

    def __init__(self, node, interval, cdc_port=None):
        import cv2
        self.recorder = None
        self._cap = cv2.VideoCapture(node, cv2.CAP_V4L2)
        if not self._cap.isOpened():
            sys.exit("could not open {0}".format(node))
        self._cap.set(cv2.CAP_PROP_FORMAT, -1)
        self._cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
        self.width = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        set_interval(cdc_port, INTERVAL_MS[interval])

        self._lock = threading.Lock()
        self._frame = None
        self._fresh = False
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        want = self.width * self.height * 2
        while not self._stop.is_set():
            ok, raw = self._cap.read()
            if not ok:
                continue
            d = np.frombuffer(raw, dtype=np.uint8).ravel()
            if d.size < want:
                continue
            # Hand to the recorder here, not in read(): every frame must be
            # recorded, even the ones the draw loop is too busy to collect.
            # tobytes() copies, which matters because OpenCV reuses the buffer.
            rec = self.recorder
            if rec is not None:
                rec.add(d.tobytes())
            with self._lock:
                self._frame = d
                self._fresh = True

    def read(self):
        """Return the newest frame, or (False, None) if none is new."""
        with self._lock:
            if not self._fresh:
                return False, None
            self._fresh = False
            return True, self._frame

    def release(self):
        self._stop.set()
        self._thread.join(timeout=2.0)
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
        set_interval(cdc_port, INTERVAL_MS[interval])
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
