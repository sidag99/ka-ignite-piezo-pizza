# KA:IGNITE — Piezo Pizza · A: Arm and motion

Dec 4, 2026 · @Siddharth Agarwal

## Your job

Make the robot arm move from code. You teach it a few fixed positions and write simple moves ("pick up the tool where the camera sees it", "hold it out to the person", "go home") that other parts of the system can call.

**No tool holders (decided Sat 5 Dec).** Tools lie on the mat and C's camera says where. The arm fetches with `pick_at` (A11) at the camera's position, then `go_handover`. `pick_from_holder`, the holder positions and `common/holders.json` are no longer used. Tidy needs a drop spot instead of holders; the team hasn't picked one yet. Tools must lie within the arm's reach, about 20 cm from its base with the gripper pointing down.

**Your parts:** the ElRobot arm kit (main arm, leader arm with pistol grip, both power supplies, servo driver boards, arm camera), Siddharth's Mac (it runs the arm), a USB-C to USB-A adapter, Xbox controller.

**Your folder:** `arm/`

**You work with:** B (they fit our printed jaws on your arm's gripper, and their gripper code shares Station with yours), C (their camera tells you where tools are), E (they send you commands and the safety signal).

## Progress (Sat 5 Dec)

The arm is built, calibrated and moves from code on the Mac. A2–A4 and A10 are done; `home` and `go_handover` run on the real arm from `arm/cmd`, under the real stop box and E's supervisor. Details, joint ranges and scripts are in `arm/README.md`.

| Task | State |
| --- | --- |
| A1 | Partly answered. Still open: weight it can hold at full reach. |
| A2 | Done for the main arm. Leader arm not built yet. |
| A3 | Done: Station app and IK API run on the Mac. |
| A4 | Done: every joint moved ±10° from code (`arm/joint_test.py`). |
| A5 | Waiting for E's switched power strip. |
| A8 | `handover` taught by hand (`arm/teach_pose.py`), re-taught Sat 19:10 for the new layout: mat (88, 226, 55) mm, in `common/handover_spot.json`. No holder positions: there are no holders. |
| A9 | `arm/arm_node.py`: `home` and `go_handover` work on the real arm (both lift to `upright` first). Fetching needs `pick_at` (A11), not written yet. |
| A10 | Done on the real arm: STOP on the stop box froze `go_handover` within 0.05 s, torque on; a new command is refused while STOP is held. Also tested with `fake_bus.py` (`stop`, and killing it mid-move). 28 fake-arm tests pass. |
| A15 | `dance` written (17 keyframes from straight up, ~8 s, starts only from home), fake-arm tests pass. Ran once on the real arm; still to do: 5 in a row, STOP halfway. |
| A6, A7, A11–A14 | Not started. A7 and A11 matter most now that tools lie on the mat. |

What we learned:

- The IK API turned torque off on the whole arm before each move (it sends Station a mirroring stop, and Station answers by switching every motor off). The arm dropped onto the table once. Our copy of the IK API is patched so it no longer does this; tell NormaCore.
- The gripper is servo 8. Open it with 0.95, not 1: at 1 it strains against its end stop.
- Moves longer than 8 s report "timeout" but still finish.
- Saved poses in `arm/poses.json`: `rest` (tucked, safe to switch off), `upright` and `handover`.
- Not yet tried on the real arm: gripper close inside the node, holding a tool, SLOW, the dance 5 times in a row or with STOP halfway. Once a safety-signal gap over 300 ms was seen, which correctly held the arm.

## The arm's software: NormaCore Station

NormaCore's arm runs on **Station**, one ready-made program from NormaCore that talks to the servos. You don't write servo code yourself; your code talks to Station.

- **Get it:** from the [latest release](https://github.com/norma-core/norma-core/releases/latest), take `station-linux-arm64.tar.gz` only as a backup if the arm ever moves to the Pi. The arm runs on the Mac: take `the macOS Station app (.dmg)` for it. You don't need the source code.
- **Run it:** `./station --web --tcp`. Its web page is at `http://localhost:8889`: it shows every servo and has the Calibration page.
- **Config:** put a `station.yaml` next to it with only the servo driver on. Keep it in `arm/station.yaml`:

```yaml
drivers:
  st3215:
    enabled: true
    current-threshold: 100
    deadband: 20
  system-info: true
  usb-video: { enabled: false }
  vesc-trampa: { enabled: false }
  hikmicro-thermal: { enabled: false }
  yahboom-dogzilla-lite: { enabled: false }
  arduino-nicla-sense-me: { enabled: false }
```

`usb-video` must stay off: otherwise Station may grab cameras (the RealSense is on the Pi, but keep it off anyway).

**Our arm is an ElRobot** (NormaCore's own arm), so use their ready-made **IK API** (`software/station/examples/elrobot-ik-api` in the [norma-core repo](https://github.com/norma-core/norma-core)). You give it a position and an angle for the gripper tip; it works out the joints and moves the arm. Needs Python 3.12 and uv (uv downloads Python 3.12 for you; install uv with brew install uv):

```bash
git clone --depth 1 https://github.com/norma-core/norma-core.git
cd norma-core/software/station/examples/elrobot-ik-api
uv sync
STATION_URL=ws://localhost:8889/api IK_PORT=8020 uv run elrobot-ik
```

Try it at `http://localhost:8020/docs`. The calls you need:

- `GET /api/v1/arms`: the arm's id (use the `follower` one), where the tip is now, and the joints.
- `POST /api/v1/arms/{id}/move-to` with `position`, `orientation` and `execute: true`: move the tip there. Leave `execute` false to only check a point is reachable.
- `POST /api/v1/arms/{id}/gripper` with `open` 0 to 1 (use 0.95 for fully open), and `POST /api/v1/arms/{id}/torque`.

Things to know:

- It won't move the arm until it is calibrated: Station page → Calibration → Auto Calibrate → Freeze.
- Its positions are in **metres**, measured from the base servo's turning axis at table level (x forward, y left, z up). Our mat uses millimetres from marker 0, so you convert (task A7).
- **Reach is short:** with the gripper pointing down it reaches only about 20 cm from the base. Tools on the mat and the hand-over point must be within reach.
- To read servo values directly (B needs the gripper's load), use Station's Python client: see `software/station/examples/so101-autocalibration-py`.

## Tonight, before G0 (Fri 23:00)

### A1 · Get the arm and learn about it

**Do:** pick up the arm kit from the NormaCore desk, and ask for their assembly guide and these 5 questions.

1. Is NormaCore Station the right software for our ElRobot, and which servo ID is the gripper?
2. How much weight can it hold at full reach?
3. Do the servos come with their IDs already set?
4. What power supply does it need?
5. Is there example code to move one joint?

**Done when:** the answers are written in `arm/README.md`.

- [ ] A1 done

### A2 · Assemble the arm (with B, about 2–3 hours, start right away)

**This is the most important job tonight.** Everything else waits on a working arm. B helps you.

**Do:**

1. Clear a table, lay out every part from the kit, and tick them off against NormaCore's parts list. Ask them right away if anything is missing. The assembly manuals (main arm and leader arm) are in the norma-core repo under hardware/elrobot.
2. **Before any servo goes in,** set it up one at a time: connect it alone to the spare servo driver board and Feetech's software on the Mac (skip this if the kit's servos come set up already), give it the ID the guide says (1 for the base up to 8 at the gripper), and move it to its centre position. Put a tape label with its ID on each servo.
3. Build in the order the guide gives, usually: base → shoulder → upper arm → elbow → forearm → wrist → gripper. Build the gripper as the manual says; B swaps in our printed jaws later.
4. Screws: use the lengths the guide says and tighten until snug. Forcing a long screw into a printed part cracks it.
5. Run the servo cables through the cable guides, chained from servo to servo, with a loose loop at every joint so they don't pull when it moves.
6. Move every joint gently by hand through its range. Nothing may catch or grind.
7. First power-on: power supply into the switched power strip (A5), nothing and nobody within the arm's reach, then check each servo answers on its ID.
8. Build the leader arm (the one with the pistol grip) after the main arm, the same way. It can wait until Saturday morning; it's the easiest way to teach positions (A8).

**Done when:** every joint moves freely by hand, and all servos answer from the software with the right IDs.

- [x] A2 done

### A3 · Set up the Mac for the arm

**Do:** get Station (and the IK API) running on Siddharth's Mac. The Mac runs the arm and is also our message hub; the one Raspberry Pi is for C's cameras.

1. Plug the arm's servo board into the Mac by USB (with the USB-C adapter). Keep the Mac on its charger.
2. Keep the Mac awake: run caffeinate -dims in a terminal and leave it open while you work and during the demo. Turn off automatic updates for the weekend.
3. Install Station (see "The arm's software" above): install the .dmg (its config lives in \~/Library/Application Support/@normacore/station-app/), put arm/station.yaml next to it, start ./station --web --tcp. Also start the IK API.

**Done when:** Station's page at http://localhost:8889 on the Mac shows every servo.

- [x] A3 done

### A4 · Move every joint from code

**Do:** first calibrate in Station (Calibration → Auto Calibrate → Freeze). Then write a tiny script that moves each joint a little, slowly, one at a time (through the IK API, or Station's Python client).

**Done when:** every joint moves, and you've noted each joint's safe range in `arm/README.md`.

- [x] A4 done

### A5 · Plug the arm into the off switch

**Do:** plug the arm's power supply into the switched power strip that E puts at the front of the bench (not into a wall socket).

**Done when:** switching the strip off makes the arm go limp.

- [ ] A5 done

## Before G1 (Sat 12:00)

### A6 · Fix the arm to the bench

**Do:** clamp or screw the arm base onto the mat so it can't shift. Draw around the base with a marker.

**Done when:** pushing the arm by hand doesn't move the base.

- [ ] A6 done

### A7 · Measure where the arm sits on the mat

**Wait for:** C to tape the 4 square markers on the mat corners (Sat morning).

**Do:** move the gripper tip by hand onto the centre of markers 0, 1 and 3, read the tip position each time (GET /api/v1/arms; metres from the base axis), and calculate where the arm base is on the mat (ask your Claude to do the maths). Save it to `common/arm_base.json` (send it to E, who owns `common/`).

**Done when:** you tell the arm "go to marker 2" and the tip lands within 1 cm of it.

- [ ] A7 done

### A8 · Teach the fixed positions

**Wait for:** nothing: there are no tool holders.

**Do:** move the leader arm by its pistol grip so the main arm copies it in Station (or use the Xbox controller) and save these positions in `arm/poses.json`:

1. `home`: tucked up, out of the way.
2. The tidy drop spot, once the team picks one (there are no holders).
3. `handover`: in front of the arm, gripper level, so a person can grab the handle. It must be within reach (about 20 cm from the base; test with execute false first). Tell C and E how far from the base tools can lie.

**Done when:** the arm goes to each saved position from code.

- [ ] A8 done

### A9 · Two moves other parts can call

**Do:** write `pick_from_holder(tool)` (no holders: this is now pick_at from A11, at the camera's position) and `go_handover()`. Start them when a message arrives on `arm/cmd`; report on `arm/status` when done.

**Test alone:** `python common/fake_bus.py --fake safety`, then publish an `arm/cmd` message by hand.

**Done when:** a message makes the arm pick the screwdriver and hold it out.

- [ ] A9 done

### A10 · Obey the safety signal

**Do:** the arm may move only if the latest `safety/state` message says RUN or SLOW and is less than 0.3 s old. Otherwise it stops and holds still. On SLOW, move at 30% speed or less (the speed field of move-to). To stop mid-move, send a move-to to where the tip is now; test that it stops quickly. Don't turn torque off while holding a tool: it would drop.

**Test:** run `fake_bus.py --fake safety`, start a move, type `stop`. Then kill `fake_bus.py` mid-move.

**Done when:** the arm stops in both tests.

- [x] A10 done

**At G1:** with B's gripper on, a key press makes the arm pick the screwdriver and hold it out, 5 times out of 5.

## Before G2 (Sat 17:00) and G3 (Sat 23:00)

### A11 · Pick a tool lying anywhere

**Do:** write `pick_at(x, y, z, angle)`: go above the spot, turn the gripper to the tool's angle, go down slowly, close, lift. Convert C's mat millimetres to the arm's metres with common/arm\_base.json, then call move-to. Skip spots move-to says are unreachable and report result: fail. Until C's camera works, use positions you measure with a ruler.

**Done when:** a tool put down at 5 different spots and 3 angles gets picked 4 times out of 5.

- [ ] A11 done

### A12 · Put a tool back

**Do:** write `place_in_holder(tool)`: no holders, so put it down at the tidy drop spot: go above it, go down, open, lift, go home.

**Done when:** each tool goes to the drop spot 5 times out of 5.

- [ ] A12 done

### A13 · One retry, then give up

**Do:** if B reports the gripper isn't holding anything after a pick, try once more, then report `result: fail` on `arm/status`.

**Done when:** picking from an empty spot fails cleanly after one retry.

- [ ] A13 done

**At G2:** the arm picks tools where C's camera says they are, and puts them back.

### A14 · Make it smooth for the demo

**Do:** slow down near the person, no jerks while holding a tool, time each move.

**Done when:** the full demo runs 5 times in a row (G3).

- [ ] A14 done

### A15 · Extra: a short dance (after G2, about an hour)

**Do:** teach 4–5 poses with the leader arm and save them in `arm/poses.json`: a wave (shoulder up, wrist side to side), a bow (elbow down and back up), a wrist spin, two gripper "claps" (open and close), then home. Write `dance()` that plays them in order, about 10–15 s in all. Start it when `arm/cmd` says dance (E's brain sends it when someone picks dance on the stop box and presses GO, or says "dance").

**Rules:** it obeys the safety signal like every move (STOP, a hand in the work area or a lost signal stops it at once). It starts only when the gripper is empty and the arm is home; otherwise report `result: fail` and E says "Put the tool back first." Keep every pose within the arm's normal reach, away from the person's side of the bench.

**Done when:** the dance runs 5 times in a row, and pressing STOP halfway stops it at once.

**Status (Sat 5 Dec 20:05):** built without taught poses: from straight up (facing forward), 17 keyframes move several joints at once and are sent on the beat so it flows (sway, snake wave, nod-and-clap, spin, a pose; ~8 s). Starts only from home; E refuses it while the arm holds a tool. Ran once on the real arm. Still to do: 5 in a row, STOP halfway. Details: `DANCE_KEYS` in `arm/arm_node.py`.

- [ ] A15 done
