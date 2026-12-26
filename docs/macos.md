# macOS

The commands are the same as on Linux, and no driver is needed.

## Camera permission

macOS treats the AS-DT1 as a camera, so the first run asks for camera access for
the terminal app. If it was refused, allow it under System Settings > Privacy &
Security > Camera and restart the terminal.

## What differs from Linux

The macOS capture path is in `viewer/asdt1_capture.py`.

- **Capture** goes through AVFoundation in the camera's native YUY2 format, which
  hands over the 403200 bytes per frame unchanged. OpenCV is not used, because
  its macOS backend converts to BGR and that destroys the histogram data.
- **`--interval`** is sent as the CDC command `fsync`, since macOS does not expose
  the UVC exposure control. The intervals are the same, and it sticks until the
  device reboots.
- **Recording** runs off the capture thread, so dragging or resizing the window
  does not lose frames.
- **Frame timestamps** are the capture times macOS assigns, not the times Python
  received the frame. They are far steadier (0.03 ms against several ms) but
  about 29 ms earlier relative to the IMU blocks than on Linux. To align IMU and
  histogram, use the [trigger samples](data-format.md#aligning-imu-and-frames)
  rather than these timestamps.

Measured on an Apple silicon MacBook Air over USB High Speed: 30.0 fps with no
dropped frames, checked against the sensor's own clock in the frame metadata.

## Point cloud viewer

It works in CDC mode, but does not find the port by itself. Pass the one that
`asdt1_mode.py --show` prints:

```bash
uv run python viewer/asdt1_simple_viewer.py --port /dev/cu.usbmodem...
```
