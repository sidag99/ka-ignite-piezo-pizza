# Message contract

Copied from the build plan's Interfaces section. Change a topic only after telling the team; the owner of E updates this file and the plan together.

**Transport:** MQTT. Broker = Mosquitto on the Mac, port 1883 (WebSocket 9001 for the dashboard), started with `mosquitto -c common/mosquitto.conf`. Every message is JSON with `ts` (Unix seconds, float).

**Network (as set up Sat 5 Dec; replaces the planned .10–.13):** Wi-Fi `Piezo`, router 192.168.10.1. Reserve these in the router (Devices → edit) so they don't change:

| Device | Address | Runs |
|---|---|---|
| Siddharth's Mac | **192.168.10.27** (the broker: everyone connects here) | arm, broker, supervisor, orchestrator |
| The Pi | 192.168.10.29 Ethernet (also .30 on Wi-Fi) | cameras (sends frames to the Mac), gripper if B needs it, status screen |
| D's laptop | fill in | voice |
| Stop box (Pico 2 W) | 192.168.10.76 | stop button |

On the Mac, "Private Wi-Fi address" must be off for `Piezo`, or its address changes.

| Topic | Publisher | Rate | Payload |
|---|---|---|---|
| `voice/intent` | D | on event | `{"intent": "fetch"/"tidy"/"stop"/"resume"/"home"/"dance"/"upright"/"jaw_open"/"jaw_close"/"wrist_spin", "tool": "screwdriver"/"cutter"/"tool3"/"pencil"/"lip_balm"/"forceps"/"clay_ball"/null, "text": "heard words", "ts"}` |
| `vision/tools` | C (Mac from the switch-over; Pi until then) | 5 Hz | `{"tools": [{"id", "x_mm", "y_mm", "z_mm", "yaw_deg", "conf"}], "ts"}`, only tools on the mat, not in holders |
| `vision/hand` | C (Mac from the switch-over, `vision/mac/ALL_ON_MAC.md`; Pi until then) | 10 Hz minimum, 19–30 Hz | `{"present": bool, "zone": "work"/"handover"/null, "dist_mm": number/null, "source": "depth"/"thermal"/"both", "ts"}` |
| `cam/overhead` | C (Pi) | 5 Hz; 30 Hz from the switch-over | `{"jpg": base64 JPEG, "w", "h", "ts"}`: the RealSense colour frame the tools code uses, `ts` = capture time. For the Mac's tool detector (`vision/mac/`). From the switch-over (`vision/mac/ALL_ON_MAC.md`) also `"depth_png"`: depth aligned to colour, 320x240 uint16 mm PNG, base64, 0 = no reading, same capture |
| `cam/side` | C (Pi) | 15–20 Hz (the webcam's own rate) | `{"jpg", "w", "h", "ts"}`: the table webcam (its own MJPEG frame), for hand detection on the Mac |
| `cam/thermal` | C (Pi) | ~4 Hz | `{"c": [768 numbers, °C, 0.1 steps, 24 rows x 32 as the sensor gives them], "ts"}`; corrupt frames are not sent |
| `cam/info` | C (Pi) | retained, on start + 1 Hz | `{"overhead": {"fx", "fy", "cx", "cy", "w", "h"}, "depth": {"w", "h"}, "ts"}`: RealSense colour intrinsics |
| `cam/gripper` | C (Pi) | 5 Hz | `{"jpg", "w", "h", "ts"}` as `cam/overhead`, from the gripper (wrist) camera |
| `vision/detections` | Mac detector (`vision/mac/`) | per overhead frame | `{"frame_ts", "boxes": [{"id": "screwdriver"/"cutter"/"tool3"/"pencil"/"lip_balm"/"forceps"/"clay_ball", "conf", "x0", "y0", "x1", "y1"}], "ts"}`: boxes in the pixels of the `cam/overhead` frame with that `ts`. Only C's tools code reads it: it measures each tool inside its box and publishes `vision/tools`; boxes older than 1 s count as none |
| `handover/hand` | Mac (`vision/mac/handover_hand.py`) | 5 Hz | `{"present": bool, "cameras": ["gripper"/"overhead"/"side"], "ts"}`: a hand right under the tool the arm holds out (gripper camera: any hand in view; overhead and side: a hand inside the hand-over circle). The orchestrator lets go after 0.5 s without a break. Not a safety signal: the supervisor still uses `vision/hand` |
| `gripper/aim` | Mac (`vision/mac/jaw_aim.py`) | with each `cam/gripper` frame (~5 Hz) | `{"offset_px": float/null, "width_px", "near_px": int, "frame_ts", "ts"}`: with the jaws open (0.95) and the gripper pointing down, how far the tool is from midway between the jaw pads in the gripper picture (> 0: right of it; null: no tool seen). `pick_at` centres the jaws on it at the hover point before going down (~0.33 mm/px there). `near_px`: how many columns just above the pads, between them, are tool; `pick_at` compares it right after the close and after the lift (much narrower = the tool fell) |
| `gripper/seen` | Mac detector (`vision/mac/`) | 5 Hz | `{"tool": "screwdriver"/"cutter"/"tool3"/"pencil"/"lip_balm"/"forceps"/"clay_ball"/null, "conf", "ts"}`: what the gripper camera sees between the jaws |
| `gripper/state` | B | 20 Hz | `{"pos_pct", "load_pct", "holding": bool, "tug": bool, "ts"}` |
| `gripper/cmd` | E | on event | `{"action": "open"/"close_gentle"/"release_on_tug", "limit_pct": number}` |
| `gripper/piezo` | B (piezo Pico) | 20 Hz + at once on an event | `{"level": 0-65535, "contact": bool, "touch": bool, "press": bool, "ts"}`: the piezo pad in the fixed jaw. `contact` = light touch (the arm stops closing on it for delicate tools), `press` = firm/long (B lets go on it while armed). Pico clock: use receive time. |
| `arm/cmd` | E | on event | `{"action": "home"/"pick_from_holder"/"go_handover"/"pick_at"/"place_in_holder"/"dance"/"upright"/"jaw_open"/"jaw_close"/"wrist_spin", "tool", "x_mm", "y_mm", "z_mm", "yaw_deg", "speed": "slow"/"normal"}`. No holders (Sat 5 Dec): `pick_from_holder` is unused, and `place_in_holder` means "put the tool you hold down at the drop spot" (no position in the message; the arm knows the spot as a taught pose). `dance` (A15): the arm plays its dance (about 30–40 s at normal speed: up to `upright`, small moves, back home); it obeys `safety/state` like every move. `go_handover` with `"release": true`: open the jaws, only if the arm already holds the tool out at the hand-over pose (else fail, nothing moves); the orchestrator sends it when `handover/hand` sees a hand under the tool. `upright` (stop box UPRIGHT): straight up and stays there until `home` or another action. `jaw_open` / `jaw_close`: the jaws only. `wrist_spin`: the wrist turn (motor 7) end to end and back (from home it lifts to `upright` first). For trying the arm from the stop box menu; the orchestrator passes the intent of the same name straight through |
| `arm/status` | A | 10 Hz + on done | `{"busy": bool, "action", "result": "ok"/"fail"/null, "ts"}` |
| `arm/joints` | A | 10 Hz | `{"points": [[x, y, z], ...], "ts"}`: metres in the arm's frame (base axis at table level, x forward, y left, z up), 9 points from the base to the tool tip (base, joints 1–6, gripper base, tool point). **Display only** (the status screen's 3D arm): no program may decide a move from it |
| `safety/estop` | E (stop box) | 10 Hz | `{"pressed": bool, "boot": int, "seq": int, "ts"}`; the heartbeat itself matters. Each message comes twice: over Wi-Fi and over the box's USB cable via `safety/usb_bridge.py` (adds `"via": "usb"`). Same `boot` + `seq` = same message: the supervisor drops the copy that arrives second |
| `safety/state` | E (supervisor) | 10 Hz | `{"state": "RUN"/"SLOW"/"STOP", "reason": "hand_in_work_zone"/"estop"/"heartbeat_lost"/null, "ts"}` |
| `safety/display` | E (supervisor) | on change + 1 Hz | `{"state", "reason"` as in `safety/state`, `"arm_busy": bool, "ts"}`; for screens only (the stop box's), never for safety decisions. A slow copy so the stop box's Wi-Fi stays quiet |
| `ui/say` | E | on event | `{"text": "Here's the screwdriver"}`; D speaks and shows it |

## Fail-safe rules

- **A:** the arm moves only while the latest `safety/state` is RUN or SLOW and younger than 300 ms; otherwise it holds still. SLOW = at most 30% speed.
- **E:** the supervisor sends STOP when `safety/estop` is pressed or older than 500 ms, when `vision/hand` reports a hand in the work zone during any move other than the hand-over, or when `vision/hand` is older than 500 ms.
- **B:** the gripper opens on a tug only after `gripper/cmd` `release_on_tug`; otherwise it never opens on its own.

## Mat frame (A, B, C)

Four ArUco markers (DICT_4X4_50, IDs 0–3, 50 mm) at the mat corners. Origin = centre of marker 0; x towards marker 1, y towards marker 3, z up; millimetres. `yaw_deg` = angle of the tool's long axis from +x, counter-clockwise, 0–180.

## Bench positions (`common/`, mat frame, filled in once the bench is fixed)

| File | Who measures | Fields | Used by |
|---|---|---|---|
| `arm_base.json` | A (A7) | `x_mm`, `y_mm`: the base servo's turning axis on the mat; `yaw_deg`: the arm's forward (+x) direction from mat +x, counter-clockwise | A converts mat ↔ arm: mat = (x_mm, y_mm) + rotate(yaw_deg) · 1000 · (x_arm, y_arm); z_mat = 1000 · z_arm |
| `handover_spot.json` | E with A (E7) | `x_mm`, `y_mm`, `z_mm`: where the arm holds tools out; `radius_mm`: the hand-over zone around it | C: a hand inside the radius is zone `handover`, elsewhere on the mat `work` |
| `drop_spot.json` | E with A | `x_mm`, `y_mm`: where tidy (and "nobody took it") puts tools down; `radius_mm` | E: tools inside it count as put away; A teaches it as a pose for `place_in_holder` |
| `holders.json` | — | unused since Sat 5 Dec (no holders) | — |

Send the measured numbers to E; E commits them. The orchestrator reads `drop_spot.json` when it starts.

## Tools

Up to 7 items, one of each. No tape since Sat 5 Dec: the Mac's detector (`vision/mac/`) names them from reference photos. The ids stay as they were so voice, gripper and tests keep working.

| ID | Item | Said as |
|---|---|---|
| `screwdriver` | Precision screwdriver | screwdriver |
| `cutter` | KNIPEX flush cutter | cutter, KNIPEX |
| `tool3` | Needle-nose pliers | pliers |
| `pencil` | Pencil | pencil |
| `lip_balm` | Lip balm | lip balm |
| `forceps` | Forceps | forceps |
| `clay_ball` | Green modelling-clay ball (fragile: tests the piezo stop; deforms easily) | clay ball, ball |
