# Vision on the Mac: tool recognition without tape

Plan doc (comments welcome): https://claude.ai/artifact/KYFkPSNZF8rskoSmW3RSYg

We have no coloured tape, so `tools.py`'s HSV colour masks can't name the tools. A vision model on the Mac
names them instead. The Pi keeps the cameras, the depth geometry and hand detection; `vision/tools` keeps its
exact payload and C still publishes it, so the orchestrator and arm need no change. The safety path
(`vision/hand`) never depends on the Mac.

## How a frame flows (~100 ms round trip; tools lie still, boxes up to 1 s old are fine)

1. The Pi publishes the RealSense colour frame (640x480 JPEG, quality 80) on `cam/overhead` at 5 Hz, and the
   gripper camera frame on `cam/gripper` at 5 Hz.
2. The Mac (`detector_node.py`) runs YOLO-World on each overhead frame (~20 ms) and names each box by its
   nearest reference photo (CLIP image embeddings).
3. The Mac publishes `vision/detections`: boxes in that frame's pixels, with the tool id and the frame's `ts`.
4. The Pi takes the newest boxes and, inside each box, finds the tool's outline against the white mat, then
   runs today's maths on it (minAreaRect, depth drop to the mat, x/y/z/yaw in mat mm).
5. The Pi publishes `vision/tools` exactly as today.
6. For the gripper camera, the Mac publishes `gripper/seen`: which tool is between the jaws, or null.

Topics: see `common/topics.md` (`cam/overhead`, `cam/gripper`, `vision/detections`, `gripper/seen`).

## Pi side (C, KD: KD changes and commits this)

- [ ] Gripper camera back into the Pi, old port (`platform-xhci-hcd.1-usb-0:1:1.0-video-index0`); it doesn't connect to the Mac.
- [ ] Publish `cam/overhead`: the colour frame the tools code uses (before drawing),
      `cv2.imencode('.jpg', col, [cv2.IMWRITE_JPEG_QUALITY, 80])`, base64 in `{"jpg", "w", "h", "ts"}`, ~5 Hz.
      `ts` = capture time (the Mac echoes it back as `frame_ts`).
- [ ] Publish `cam/gripper` the same way at 5 Hz. If it stops, log it, don't exit (not a safety camera).
- [ ] Subscribe to `vision/detections`, keep the newest.
- [ ] `--tools hsv|mac` (default `mac`). In `mac` mode `ToolFinder.find` builds each tool's mask from its box
      instead of an HSV colour: inside the box, pixels that aren't white mat (e.g. saturation > 60 or value
      < 120, tune it), opened with the 5x5 kernel, largest contour. The rest (`_on_mat`, minAreaRect, depth
      drop, yaw) stays as it is. Open pliers/cutters make a V, so lay them closed for a clean yaw.
- [ ] Boxes older than 1.0 s: publish `vision/tools` with an empty list.
- [ ] Draw the boxes and names in the `--view` picture.
- [ ] Mind the Pi's heat (84 °C at 29 Hz): two JPEG encodes at 5 Hz are small, but check `pi_monitor.py`.

## Mac side (this folder)

```bash
cd vision/mac
uv venv --python ~/miniconda3/bin/python --system-site-packages .venv   # torch + transformers come from conda
uv pip install --python .venv/bin/python opencv-python paho-mqtt ultralytics
.venv/bin/python detector_node.py --host localhost             # first run downloads the models (~1 GB)
```

Teach the names: put ONE tool on the mat (or in the jaws for `--cam gripper`), then

```bash
.venv/bin/python detector_node.py teach cutter                 # also screwdriver, tool3
.venv/bin/python detector_node.py teach cutter --cam gripper   # cutter between the jaws
.venv/bin/python detector_node.py teach empty --cam gripper    # nothing between the jaws
```

5 to 10 photos per tool, moving it a little each time. Photos go to `refs/` (committed). Teach the cutter AND the
pliers: they look alike, and each box takes the nearest match.

Test without the Pi: `.venv/bin/python fake_cam.py out/overhead.jpg` publishes a picture as `cam/overhead` and
prints what comes back. One picture, no broker: `detector_node.py --image pic.jpg`.

## Test results (Sat 22:30, live frame from the Pi, Mac M3 Pro)

| Model | Time per frame | Pliers found | False boxes |
|---|---|---|---|
| YOLO-World v2 small (used) | 20 ms | yes, but named "scissors" (0.45) | none |
| YOLO-World v2 large | 41 ms | weak (0.06) | none |
| Grounding DINO tiny | 1,200 ms | yes, "pliers" (0.43) | 3 to 4 off the mat |

Naming with 1 reference photo of the pliers: 0.88 for the pliers seen by the other camera, 0.73 for a clamp,
0.79 for a cutter-like tool (threshold 0.80). Through the broker with `fake_cam.py`: 39 of 39 frames answered,
70 ms average frame to answer, pliers named `tool3`. Not yet tested: the screwdriver and the cutter on the mat.
