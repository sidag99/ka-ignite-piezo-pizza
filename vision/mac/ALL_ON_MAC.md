# All vision on the Mac: the Pi only sends camera frames

Decided Sat 5 Dec 23:10 (KD, also acting as E). Extends `README.md` (tool recognition on the Mac): now hand
detection and the tools geometry move to the Mac as well. The Pi only reads the cameras and sends frames, so it
runs cool (it sat at 84 °C, soft-throttling, with vision at 280% CPU) and has room for the piezo Pico's signal.

## Why the safety path gets no weaker

The broker and the supervisor already run on the Mac. Today `vision/hand` goes Pi → (Ethernet, router, Wi-Fi)
→ Mac. After the move the frames take that same hop and `vision/hand` is made on the Mac. Same link, same
machine; only more data on it. The supervisor's rule is unchanged: no `vision/hand` for 500 ms → STOP
(`safety/supervisor.py`; never run it with `--no-vision` for the demo).

Measured Sat 23:00: Pi → Mac ping 12 ms average, 46 ms worst, no loss over 20 pings (the spikes are most likely
the Mac's Wi-Fi power saving).

## Frames, not video

Each frame goes as its own JPEG (depth as a 16-bit PNG) with its capture time:

- The Pi 5 has no hardware H.264 encoder; software H.264 would take about a core and buffer 50–200 ms.
- A lost frame is just a gap, which the staleness rules already treat as "assume a hand".
- Depth (16-bit mm) can't go through a video codec without wrecking the values.
- Cost on the Pi (measured): 640x480 JPEG q80 = 37 KB in 2.3 ms; depth 320x240 PNG ≈ 13–80 KB in ~4 ms.
  The table webcam already delivers MJPEG, so its frames are forwarded without decoding.
- Total about 2–4 MB/s (20–30 Mbit/s): easy for Ethernet + Wi-Fi 6.

## Topics (in `common/topics.md`)

| Topic | From | Rate | Payload |
|---|---|---|---|
| `cam/overhead` | Pi `cam_server.py` | 30 Hz | `{"jpg", "depth_png", "w", "h", "ts"}`: RealSense colour (JPEG q80, base64) and depth aligned to colour, 320x240 uint16 mm PNG (base64; 0 = no reading), same capture. `ts` = capture time |
| `cam/side` | Pi | 15–20 Hz (the webcam's own MJPEG rate) | `{"jpg", "w", "h", "ts"}`: table webcam (its own MJPEG frame) |
| `cam/thermal` | Pi | ~4 Hz | `{"c": [768 °C, 0.1 steps, row-major 24x32 as the sensor gives it], "ts"}`; corrupt frames are not sent |
| `cam/gripper` | Pi | 5 Hz | unchanged |
| `cam/info` | Pi | retained, on start + 1 Hz | `{"overhead": {"fx", "fy", "cx", "cy", "w", "h"}, "depth": {"w", "h"}, "ts"}`: colour intrinsics |
| `vision/hand` | **C on the Mac** | 19–30 Hz | unchanged payload |
| `vision/tools` | **C on the Mac** | 5 Hz | unchanged payload |

`vision/detections` stays as it is (or becomes an in-process call once the tools code runs on the Mac).

## Pi side: `vision/cam_server.py` (systemd `cam-server`, replaces `vision-node`; built Sat 23:20)

- RealSense 640x480 @ 30 fps colour + depth, aligned to colour, depth downsampled to 320x240 (nearest).
- Webcam MJPEG, gripper cam, MLX90640: each in its own thread, each published as it arrives.
- A camera that stops: log it and stop publishing its topic (the Mac sees it stale). The process exits only
  if the RealSense stops (systemd restarts it).
- No MediaPipe, no fusion, no view picture. Target under 100% CPU; check with `pi_monitor.py`.
- Interlock: `cam_server` and the old `vision_node` both need the RealSense, so they can't run together, and
  only one `vision/hand` publisher can exist.

## Mac side: `vision_node.py --remote` (built Sat 23:20)

No new program: `vision_node.py --remote` takes its cameras from the `cam/*` topics (`vision/remote.py`:
`RemoteOverhead`, `RemoteCap`, `RemoteThermal` stand in for the RealSense, the webcam and the thermal camera), so
`hands.py` and `tools.py` run on the Mac unchanged, with the same calibration files from the repo.

- Fail-safe as on the Pi, timed by **arrival** on the Mac (the clocks aren't synced): no new `cam/overhead` for
  1 s, webcam result older than 0.5 s, thermal older than 1.0 s -> the node exits, `vision/hand` stops, the
  supervisor sends STOP 500 ms later. A frame arriving more than 0.4 s later than the quickest seen so far
  (network backlog) is dropped as if it never came.
- Tested on the Pi itself (Sat 23:15): 19 Hz `vision/hand` with all four cameras remote; killing `cam_server.py`
  -> last message 0.12 s later, node exited after 1.3 s. `cam_server.py` alone: **52% CPU** (vision-node: 280%),
  Pi 84 -> 67 °C within a minute. Rates: overhead 30, side 20 (the webcam's own rate), thermal 2, gripper 5 /s.

Run it on the Mac (from `vision/`; MediaPipe needs Python 3.9-3.12):

```bash
uv venv --python 3.12 .venv-hands
uv pip install --python .venv-hands/bin/python mediapipe opencv-python numpy paho-mqtt
mkdir -p models && curl -L -o models/hand_landmarker.task https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
.venv-hands/bin/python vision_node.py --remote --host localhost --hand-hz 30 --dry    # check first: prints, no publishing
.venv-hands/bin/python vision_node.py --remote --host localhost --hand-hz 30 --view /tmp/vision_view.jpg
```

`python viewer.py /tmp/vision_view.jpg` shows the live 2x2 picture. Keep it running with a loop
(`while true; do ...; sleep 2; done`) so it comes back after a fail-safe exit, as systemd does on the Pi.
`mac/detector_node.py` gets `cam/overhead` at 30 Hz and runs at 5 Hz (E, Sat 23:23).

**Start both with `vision/mac/run_vision.sh`** (`stop`, `status`): it replaces the hand-typed restart loops.

## Switch-over (keep the demo safe)

1. `vision-node` and `cam_server.py` can't run side by side (one RealSense), so test in a quiet window with the
   arm in HOME and the supervisor on.
2. Pi: `systemctl --user disable --now vision-node && systemctl --user enable --now cam-server`
   (`systemd/cam-server.service`, installed, not enabled yet; `Conflicts=vision-node`). Mac: start
   `vision_node.py --remote` as above.
3. Check: `vision/hand` at ≥ 19 Hz from the Mac, hand at the mat edge → STOP, pull the Pi's Ethernet → STOP
   within 0.5 s, kill the Mac's vision node → STOP, unplug each camera → STOP.
4. Fallback: `systemctl --user stop cam-server && systemctl --user enable --now vision-node` (Pi does it all again).

## Open

- Depth alignment stays on the Pi (pyrealsense2 on the Mac is uncertain). If it turns out to be the Pi's
  biggest cost, send raw depth + extrinsics and align on the Mac.
- The piezo Pico: its topic is not in the contract yet.
