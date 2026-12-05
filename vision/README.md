# C — Perception

Runs on the Pi (our only Raspberry Pi 5; AI HAT+ optional). Keep it light: 640x480 at 15 fps, colour detection. Camera calibration (calib.json), tool detection on vision/tools, hand detection on vision/hand.

Tasks: C1–C9 in the build plan. Code against `common/topics.md`; test alone with `common/fake_bus.py`.

## Files

| File | Task | Run |
|---|---|---|
| `rs_live.py` | C3 | RealSense colour + depth viewer (VNC) |
| `thermal_test.py`, `thermal_live.py` | C3 | MLX90640 check and live viewer |
| `calibrate.py` | C7 | `python calibrate.py <W_mm> <H_mm>` (marker 0→1 and 0→3, centre to centre) → `calib.json` |
| `vision_node.py` | C8, C10, C11 | **The one to run.** Owns the RealSense, publishes `vision/tools` (5 Hz) and `vision/hand` (10 Hz): `python vision_node.py --host 192.168.10.27`. Debug: `--dry --show` (VNC) or `--dry --snap out.jpg`; parts off: `--no-tools`, `--no-hands`, `--no-side`, `--no-thermal` |
| `mat.py` | C7 | Overhead camera + mat geometry (calib.json, 3D mat plane fitted at start-up, pixel → mat mm) |
| `tools.py` | C8 | Tool finder by colour tape (used by `vision_node.py`) |
| `hands.py` | C10 | Hand finder: overhead depth with the person-edge rule + MediaPipe Hands on the overhead colour; side camera + thermal at the hand-over spot once `common/handover_spot.json` is set |
| `models/hand_landmarker.task` | C10 | MediaPipe hand model, not in git: `curl -L -o models/hand_landmarker.task https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task` |
| `autosync.sh` | — | Git auto-sync every minute (see `CLAUDE.md`) |

## Credits

Intel RealSense SDK (librealsense, Apache-2.0), OpenCV incl. ArUco (Apache-2.0), Eclipse Paho MQTT (EPL-2.0/EDL-1.0), Adafruit CircuitPython MLX90640 + Blinka (MIT), Hailo Raspberry Pi 5 examples (MIT), Google MediaPipe + Hand Landmarker model (Apache-2.0).
