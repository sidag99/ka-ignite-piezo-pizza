# C — Perception

Runs on the Pi (our only Raspberry Pi 5; AI HAT+ optional). Keep it light: 640x480 at 15 fps, colour detection. Camera calibration (calib.json), tool detection on vision/tools, hand detection on vision/hand.

Tasks: C1–C9 in the build plan. Code against `common/topics.md`; test alone with `common/fake_bus.py`.

## Files

| File | Task | Run |
|---|---|---|
| `rs_live.py` | C3 | RealSense colour + depth viewer (VNC) |
| `thermal_test.py`, `thermal_live.py` | C3 | MLX90640 check and live viewer |
| `calibrate.py` | C7 | `python calibrate.py <W_mm> <H_mm>` (marker 0→1 and 0→3, centre to centre) → `calib.json` |
| `vision_node.py` | C8, C10, C11 | **The one to run.** Owns the RealSense (30 fps), table webcam and thermal camera, publishes `vision/tools` (5 Hz) and `vision/hand` (`--hand-hz`, default 19 Hz; 30 = every frame but runs the Pi at its heat limit). Exits when any camera stops (fail-safe): `python vision_node.py --host 192.168.10.27`. Debug: `--dry --show` (VNC) or `--dry --snap out.jpg`; parts off: `--no-tools`, `--no-hands`, `--no-side`, `--no-thermal` |
| `systemd/vision-node.service`, `node.env` | C11 | Runs the node at boot and restarts it 2 s after any exit. `systemctl --user enable --now vision-node`; args in `node.env`; log `/tmp/vision-node.log` |
| `viewer.py` | — | Live view for the VNC desktop: overhead + table webcam (annotated), thermal, hand status, from the running node's `--view /dev/shm/vision_view.jpg` (~10 Hz). Opens no camera. `python viewer.py`, q closes |
| `pi_monitor.py` | — | Watches the Pi while the node runs: temperature, CPU clock, throttling, node CPU use, vision/hand rate. `python pi_monitor.py 10 30` |
| `gripper_view.py` | — | Gripper (arm) camera viewer with a dropout log, for testing cable/arm-move disturbances. Not part of vision |
| `calibrate_side.py` | C6 | Table webcam -> mat frame from the marker corners (`calib_side.json`, check picture `calib_side_check.jpg`). Re-run if the webcam moves |
| `calibrate_thermal.py` | C6 | Thermal (32x24) -> webcam pixels from a 45 s hand wave (`calib_thermal.json`). Refuses to save a run that covers too little of the picture |
| `thermal_readout.py` | C6 | Live thermal max temperature and warm-blob position, for aiming the thermal camera |
| `mat.py` | C7 | Overhead camera + mat geometry (calib.json, 3D mat plane fitted at start-up, pixel → mat mm) |
| `tools.py` | C8 | Tool finder: names + boxes from the Mac's detector (`vision/detections`, `--tools mac`), or tape colours (`--tools hsv`) |
| `cam_server.py` | — | Pi camera server: sends all camera frames to the Mac (`cam/*`); systemd `cam-server` |
| `remote.py` | — | Remote cameras for `vision_node.py --remote` on the Mac |
| `mac/run_vision.sh` | — | Mac: starts the vision node + tool detector with auto-restart |
| `hands.py` | C10 | Hand finder: overhead depth with the person-edge rule + MediaPipe Hands on the overhead colour; side camera + thermal at the hand-over spot once `common/handover_spot.json` is set |
| `models/hand_landmarker.task` | C10 | MediaPipe hand model, not in git: `curl -L -o models/hand_landmarker.task https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task` |
| `autosync.sh` | — | Git auto-sync every minute (see `CLAUDE.md`) |

## Credits

Intel RealSense SDK (librealsense, Apache-2.0), OpenCV incl. ArUco (Apache-2.0), Eclipse Paho MQTT (EPL-2.0/EDL-1.0), Adafruit CircuitPython MLX90640 + Blinka (MIT), Hailo Raspberry Pi 5 examples (MIT), Google MediaPipe + Hand Landmarker model (Apache-2.0).
