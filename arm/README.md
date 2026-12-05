# A — Arm and motion

Runs on the Mac: NormaCore Station + the ElRobot IK API (servo board on the Mac by USB). Calibrated arm, named poses (poses.json), pick / place / hand-over moves on arm/cmd, status on arm/status.

Tasks: A1–A12 in the build plan. Code against `common/topics.md`; test alone with `common/fake_bus.py`.

## Status (Sat 5 Dec)

| Task | State |
|---|---|
| A1 Answers from NormaCore | Partly: see below. Payload at full reach still unknown. |
| A2 Assemble the arm | Done (follower arm). Leader arm not built yet. |
| A3 Set up the Mac | Done: Station app + IK API run on the Mac. |
| A4 Move every joint from code | Done: `joint_test.py`, all 7 joints + gripper. |
| A5 Off switch | Not yet: arm is on its 12 V adapter, waiting for E's switched strip. |
| A9 Two moves other parts can call | `arm_node.py`: `home` works on the real arm; `go_handover` works on the real arm (rest → handover in ~7 s, lands within 1°, under the real stop box + supervisor); fetching now needs `pick_at` (A11): there are no tool holders. |
| A10 Obey the safety signal | Done on the real arm (5 Dec). Real stop box + E's supervisor: STOP pressed 1.8 s into `go_handover` froze the arm within 0.05 s (button → supervisor STOP → `result: fail`), torque on; with STOP held, a new command is refused. Also with `fake_bus.py`: `stop` and killing it mid-move. Plus 28 fake-arm tests. |
| A8 Teach the fixed positions | `handover` re-taught by hand Sat 5 Dec 19:10 for the new camera and work-area layout (`teach_pose.py`); measured at mat (88, 226, 55) mm, saved in `common/handover_spot.json`. No holder positions needed: there are no tool holders. |
| A15 Dance | `dance` action written (`DANCE_KEYS`: 17 keyframes from straight up, ~8 s, starts only from home), with fake-arm tests. Ran once on the real arm; still to do: 5 in a row, STOP halfway. |
| A6, A7, A11–A14 | Not started. |

## No tool holders

**No tool holders (decided Sat 5 Dec).** Tools lie on the mat and C's camera says where. The arm fetches with `pick_at` (A11) at the camera's position, then `go_handover`. `pick_from_holder`, the holder positions and `common/holders.json` are no longer used. Tidy needs a drop spot instead of holders; the team hasn't picked one yet. Tools must lie within the arm's reach, about 20 cm from its base with the gripper pointing down.

## The arm

- ElRobot follower: 8 Feetech ST3215 servos, IDs 1–8 (1 = base … 7 = wrist roll, **8 = gripper**).
- 12 V adapter. Servo board on `/dev/tty.usbmodem5B610346361`; arm id **`5B61034636`**.
- Calibrated in Station (Calibration → Auto Calibrate → Freeze).
- Station is the macOS app (dmg, not zip). Config: `arm/station.yaml` (servo driver only), live copy in `~/Library/Application Support/@normacore/station-app/station.yaml`. Web UI http://localhost:8889.
- IK API: `cd norma-core/software/station/examples/elrobot-ik-api && STATION_URL=ws://localhost:8889/api IK_PORT=8020 uv run elrobot-ik`. Docs at http://localhost:8020/docs.
- Keep the Mac awake: `caffeinate -dims` in a terminal.

## Joint ranges (calibrated limits, from Station + the model)

| Motor | Joint (probable) | Range |
|---|---|---|
| 1 | base turn | ±88.9° |
| 2 | shoulder | ±92.4° |
| 3 | upper arm | ±100.9° |
| 4 | elbow | ±100.5° |
| 5 | forearm roll | −150.1° to 186.3° |
| 6 | wrist pitch | −78.9° to 101.1° |
| 7 | wrist roll | −183.4° to 156.6° |
| 8 | gripper | 0 to 126.2° (open 0–1) |

Joints 2, 3, 4 and 6 tilt the arm in the same plane. Each joint was tested ±10° from rest; the full ranges above are not yet tested on the real arm.

## Saved poses (`poses.json`)

- `rest`: tucked, gripper resting on the table to the arm's right. Safe to hold and safe to turn torque off.
- `upright`: straight up, tip ~50.6 cm high. Holds easily but falls furthest if torque is lost.
- `handover`: gripper held out for the person. Re-taught Sat 5 Dec: tip at x 0.270, y -0.231, z 0.133 m in the arm frame = mat (88, 226, 55) mm (jaw-tip middle, from marker 0's centre; z above the mat). The arm frame's zero height is about 78 mm off the mat's. Re-teach it, and update `common/handover_spot.json`, if the hand-over spot moves.

Teach a pose by hand: `teach_pose.py release` (from rest, the arm goes limp), move and hold the arm, then `teach_pose.py record NAME` (saves it and holds it there, no jump).

## Things we learned

- **The IK API made the arm go limp (fixed).** Before each move it sent Station a "stop mirroring" command, and Station answers that by turning torque off on *every* motor. Only the motors in the next move got torque back, so e.g. a gripper command dropped the whole arm. Patched in our copy of the IK API: it no longer sends that command unless `STOP_MIRRORING=1` (only needed while the leader arm mirrors). 134 tests pass. Tell NormaCore. The patch is `arm/patches/elrobot-ik-api-no-mirroring-stop.patch`; on a fresh clone apply it with `cd norma-core/software/station/examples/elrobot-ik-api && patch -p1 < ../../../../../arm/patches/elrobot-ik-api-no-mirroring-stop.patch`. `arm_node.py` refuses to start without it.
- **Gripper:** use `open: 0.95`, not 1. Its calibrated arc is 15° off the model, so at 1 it stalls at 0.98 and keeps straining.
- **Moves over 8 s return `"timeout"`** but the arm still finishes. Use speed ≥ 300 for long moves, or check the position after.
- Reach is short: with the gripper pointing down, about 20 cm from the base.
- Servo protection: max torque 50 %, cuts out on over-current / temperature. Don't hold stretched poses for long.

## The arm node (`arm_node.py`, A9 + A10)

Listens on `arm/cmd`, reports `arm/status` at 10 Hz and when an action ends. It moves only while the latest `safety/state` is RUN or SLOW and younger than 300 ms; SLOW (or `"speed": "slow"`) = 30% speed. If the signal turns STOP, goes stale or stops coming mid-move, every motor holds where it is (torque stays on, the jaws don't open) and the action reports `result: fail`.

- Actions: `home` (pose `home`, else `rest`), `go_handover` (`handover`), `dance` (A15), `pick_from_holder` / `place_in_holder` (`above_<tool>`, `in_<tool>`; unused now that there are no holders). An action whose positions aren't in `poses.json` yet fails at once without moving. `pick_at` (A11) isn't written yet.
- `home` first lifts to `upright` (so the gripper doesn't drag on the table), then lowers to home at 90% speed. `go_handover` also lifts to `upright` first, so the tool is held high on the way. Both skip the lift when the arm is already at the target. `place_in_holder` and `dance` end the same way home.
- Publishes `arm/joints` at 10 Hz (9 points, base to tool tip) for the status screen's 3D arm. Display only.
- Every arm move is checked for collisions and joint limits in the model first.
- The gripper is driven here (open 0.95, close 0.2) only until B's `close_gentle` takes over.
- One action at a time: `arm/cmd` messages that arrive while busy are ignored.
- Bench testing only: `--allow-goto` also accepts `{"action": "goto", "pose": "<name>"}` (not in the contract; off by default).

```bash
# real arm (Station running; the IK API can stay off)
uv run --project norma-core/software/station/examples/elrobot-ik-api --with paho-mqtt python arm/arm_node.py
# no arm: prints the moves instead
uvx --with paho-mqtt python arm/arm_node.py --fake-arm
# fake the safety signal, then type stop / run / slow
python common/fake_bus.py --fake safety
mosquitto_pub -t arm/cmd -m '{"action": "home"}'
# tests (fake arm)
uvx --with paho-mqtt pytest arm/test_arm_node.py
```

## Tuning the dance (A15)

- The moves are `DANCE_KEYS` in `arm_node.py`: `(beat seconds, {motor: offset in rad}, jaws 0–1 or None)`, offsets from straight up facing forward. Motors: 1 base turn, 2 shoulder lean, 4 elbow, 5 forearm turn, 6 wrist bend, 7 wrist turn. Each keyframe is sent on the beat before the arm arrives, so shorter beats = smaller, quicker moves; longer beats = full range.
- Speed `DANCE_SPEED` 1500 steps/s (the driver's maximum), `DANCE_ACCEL` 80 (max 100), climb `DANCE_CLIMB_SPEED` 800.
- Before it moves, every keyframe and the path between keyframes is checked for joint limits and collisions; one that fails is left out and logged (`dance: leaving out keyframe …`). Checked against the model on 5 Dec: all 17 pass; lowest tool tip 20 cm above the table (the final pose), otherwise above 38 cm.
- Safety as for every move: checked every 50 ms, STOP holds every motor at once (`result: fail`), SLOW = 30 % speed with the beats stretched.

## Scripts

- `joint_test.py`: A4 test. Goes to `rest`, moves each joint ±10° and back, ends at `rest`. Dry run by default; `--execute` moves the arm.
  `uv run --project norma-core/software/station/examples/elrobot-ik-api python arm/joint_test.py --execute`

These bench scripts move the arm directly and do **not** check `safety/state`. Use them only for testing, with someone at the power switch. The real moves (A9 onwards) must go through the safety check (A10).

## Open questions for NormaCore

- How much weight can it hold at full reach?
- Is there a fix coming for Station torquing off all motors on mirroring stop?
