# Piezo Pizza: Workshop Assistant Arm

Team Piezo Pizza's project for the **KA:IGNITE hardware hackathon** (KIT nova, Karlsruhe, 4–6 Dec 2026), Robotics Challenge.

A voice-controlled robot arm that hands you tools on request, handle first, and lets go only when it feels you pull. When you put a tool down anywhere on the bench, it finds the tool and puts it back in its holder.

- **Start here (read first):** https://claude.ai/artifact/ABorjZKA41cYbF2B6YV6wB
- **Your task doc:** [A arm](https://claude.ai/artifact/GAAkVvno4hfbaVpN5C55Gx) · [B gripper](https://claude.ai/artifact/UFgj8UtdSuz3zbrRmrhVLz) · [C perception](https://claude.ai/artifact/MVpSU32Vcx1m5dmB1EgZ29) · [D voice and screen](https://claude.ai/artifact/HeoVM4BgMCLBaEMrXGMwFB) · [E safety, network and bench](https://claude.ai/artifact/7eACBNqpHcgAav3tuDzUwi)
- **Full technical plan (older, reference only):** https://claude.ai/artifact/T747uYeHvkMoywu7DhVyWe
- **Parts list:** https://claude.ai/artifact/MvY7aPLT7DX5bpV1KRd3u6
- **Snapshots in this repo:** [`docs/`](docs/) has Markdown copies of Start Here, A–E and the Parts List (Sat 5 Dec). The claude.ai docs are the ones we edit; these copies can be out of date.
- **Message contract:** [common/topics.md](common/topics.md)

## How it works

Every part is a separate program talking JSON over **MQTT** (Mosquitto broker on the Mac). The topics and payloads are fixed in [common/topics.md](common/topics.md). AI (speech, detection) only reports what it hears and sees: plain code decides every move.

```
voice ──voice/intent──▶ orchestrator ──arm/cmd──▶ arm node ──▶ servos
cameras ─▶ detectors ──vision/tools, gripper/aim, handover/hand──▲
stop box ─▶ supervisor ──safety/state (10 Hz)──▶ arm node: moves only on fresh RUN/SLOW
```

**Hardware.** ElRobot follower arm: 8 Feetech STS3215 serial-bus servos (7 joints + gripper), 12 V, driven from the Mac over USB through NormaCore Station. Cameras on a Raspberry Pi stream frames to the Mac: an Intel RealSense overhead (colour + depth), a camera on the gripper, a table webcam and a 32×24 thermal sensor. Stop box and piezo pad sensor each on a Raspberry Pi Pico 2 W (MicroPython).

**Arm and motion** ([arm/](arm/arm_node.py), runs on the Mac)
- **Mat frame:** cameras report tool positions in mat millimetres; [common/arm_base.json](common/arm_base.json) (fitted by touching ArUco markers, [measure_base.py](arm/measure_base.py)) converts them to the arm's frame.
- **Inverse kinematics:** NormaCore's ElRobot IK API (URDF model, **placo** solver). Every pose of a move is solved and collision-checked before the arm moves; an unreachable target fails without moving.
- **Route planning:** straight up, across at a safe height (15 cm) with the jaws turning with the base, then straight down a vertical line, gripper pointing down. Guards refuse any waypoint that would swing a joint more than 75° (the solver jumping to another arrangement of the arm) or put the jaw tips below the table.
- **Smoothness:** the arm stops and settles at every waypoint (waits until all motors are still) instead of flowing through, with gentle acceleration; a shoulder sag correction nudges motor 2 onto its goal.
- **Picking:** the gripper camera centres the open jaws on the tool before the last few cm down; the jaws close until the servo stalls on the tool (or the piezo pad feels contact for delicate tools); a full close means a miss: one retry. After lifting, the gripper camera checks the tool is still held.
- **Hand-over:** held out 22 cm from the base, 20 cm up, kept close in so the shoulder stays under the servo's overload threshold.

**Perception** ([vision/](vision/), detectors in [vision/mac/](vision/mac/))
- **Finding tools (overhead):** **YOLO-World** (open-vocabulary detector, `yolov8s-worldv2`) proposes boxes; **CLIP ViT-B/32** names each box by its nearest reference photo (a handful taught per tool); each tool's measured length rules out look-alikes; OpenCV contours + `minAreaRect` give the exact centre and angle. Fallback: one colour of tape per tool (HSV thresholds).
- **What is in the jaws (gripper camera):** CLIP on the whole frame (`gripper/seen`), and plain thresholding for where the tool lies across the open jaws (`gripper/aim`).
- **Hands:** RealSense depth (anything raised over the mat connected to the person's edge), **MediaPipe Hand Landmarker** on the overhead and table cameras, confirmed warm by the thermal camera. A hand under the held-out tool (`handover/hand`) tells the gripper to let go.
- **Calibration:** ArUco markers on the mat map each camera's picture onto the mat (homography).

**Voice and screen** ([voice/](voice/)): push-to-talk, **ElevenLabs** speech-to-text (Scribe) and text-to-speech (Flash v2.5), with the laptop's own voice offline. A word matcher (no AI) turns what was heard into a fixed command; no match → "Sorry, which tool?". A web dashboard shows status and has a keyboard backup.

**Gripper** ([gripper/](gripper/gripper.py)): 3D-printed jaws with a piezo disk in the fixed pad. Gentle close by servo load limit per tool; release on a tug (load jump) or a hand under the tool.

**Safety and orchestration** ([safety/](safety/supervisor.py), [orchestrator/](orchestrator/orchestrator.py))
- **Stop box:** big STOP button, sends a heartbeat 10× a second over Wi-Fi *and* its USB cable (whichever arrives first counts).
- **Supervisor:** publishes `safety/state` 10× a second: STOP on the button, on 0.5 s without a heartbeat, or on a hand in the work zone (vision off for now: stop box only).
- **Fail-safe:** the arm node moves only while the latest `safety/state` is RUN or SLOW and younger than 300 ms; otherwise it holds where it is, torque on.
- **Orchestrator:** the only sender of `arm/cmd`; turns "cutter, please" into find → `pick_at` → `go_handover` → release, one step at a time, each only after the last reports done.

**Testing:** each part tests alone against [common/fake_bus.py](common/fake_bus.py); the arm logic has ~90 pytest tests on a fake arm; [orchestrator/rehearse.py](orchestrator/rehearse.py) runs the whole demo end to end with fakes for any missing part.

## Workstreams and folders

Each workstream works only in its own folder. Changes to `common/` go through the owner of E.

| WS | Workstream | Folder | Owner |
|---|---|---|---|
| A | Arm and motion | `arm/` | |
| B | Gripper | `gripper/` | |
| C | Perception | `vision/` | |
| D | Voice and screen | `voice/` | |
| E | Safety, power, network, bench | `safety/`, `orchestrator/`, `common/` | |

## Gates

| Gate | When | Pass when |
|---|---|---|
| G0 | Fri 23:00 | Everyone on MQTT, each part works alone |
| G1 | Sat 12:00 | Hand-over by keyboard works 5/5, both stops work |
| G2 | Sat 17:00 | Voice fetch + vision tidy work; hand in work zone stops the arm within 300 ms |
| G3 | Sat 23:00 | Full demo 5 times in a row; backup video recorded |
| Freeze | Sun 12:00 | Code tagged, demo rehearsed twice |

## Quick start

```bash
pip install -r requirements.txt
# Fake the other workstreams while you build yours (the broker runs on the Mac, .10):
python common/fake_bus.py --host <mac-ip> --fake vision safety
```

Run `python common/fake_bus.py --help` for all options.

## Credits

List here every library, model and piece of code we reuse (event rule): NormaCore arm and SDK, ElevenLabs, OpenCV, librealsense, Mosquitto, paho-mqtt, YOLO-World (Ultralytics, AGPL-3.0; `yolov8s-worldv2.pt`) and OpenAI CLIP ViT-B/32 via Hugging Face Transformers + PyTorch for tool recognition on the Mac (`vision/mac/`), placo (IK solver, used by NormaCore's ElRobot IK API), Google MediaPipe Hand Landmarker (`hand_landmarker.task`), NumPy, pyserial, MicroPython (stop box and piezo Picos), ElRobot arm design, …
