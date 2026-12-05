# C — Perception

Runs on the Pi (our only Raspberry Pi 5; AI HAT+ optional). Keep it light: 640x480 at 15 fps, colour detection. Camera calibration (calib.json), tool detection on vision/tools, hand detection on vision/hand.

Tasks: C1–C9 in the build plan. Code against `common/topics.md`; test alone with `common/fake_bus.py`.

## Files

| File | Task | Run |
|---|---|---|
| `rs_live.py` | C3 | RealSense colour + depth viewer (VNC) |
| `thermal_test.py`, `thermal_live.py` | C3 | MLX90640 check and live viewer |
| `calibrate.py` | C7 | `python calibrate.py <W_mm> <H_mm>` (marker 0→1 and 0→3, centre to centre) → `calib.json` |
| `tools.py` | C8 | `python tools.py --host <Mac IP>`; debug: `python tools.py --dry --show` |

## Credits

Intel RealSense SDK (librealsense, Apache-2.0), OpenCV incl. ArUco (Apache-2.0), Eclipse Paho MQTT (EPL-2.0/EDL-1.0), Adafruit CircuitPython MLX90640 + Blinka (MIT), Hailo Raspberry Pi 5 examples (MIT).
