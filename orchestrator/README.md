# E — Orchestrator

Runs on the Mac. The team's "brain": turns `voice/intent` (voice, keyboard, the stop box's GO and HOME) into steps, and is the only sender of `arm/cmd` and `gripper/cmd`. It also sends `ui/say`. Plain code decides every move; the arm still obeys only `safety/state`.

Tasks: E8 (fetch), E11 (tidy) in the build plan. Code against `common/topics.md`; test alone with `common/fake_bus.py`.

## Status (Sat 5 Dec)

| Intent | State |
|---|---|
| `fetch <tool>` | Written for the **no-holder** plan: camera position → `pick_at` → `go_handover` (slow) → gripper `release_on_tug` → "Here you go" → `home`. Waits until the arm's `pick_at` (A11) exists; today the arm answers `fail` and the orchestrator says so and sends the arm home. Refuses to start without B's `gripper/state` (`--no-gripper` to test without B). |
| `tidy` | Every tool the camera sees outside the drop spot: `pick_at` → `place_in_holder` (= put it at the drop spot) → next tool → `home`. Two failed picks: "please put it back". Off until `common/drop_spot.json` is filled; the arm needs `place_in_holder` at the drop spot (A12). |
| `home` | Works: ends the current job, then `home` once the arm is free and safety allows. |
| `stop` (voice) | Ends the current job only. The arm finishes its current step: the real stop is the stop box. |
| `upright`, `jaw_open`, `jaw_close`, `wrist_spin` | From the stop box menu: says what it does ("Standing up."...), sends the `arm/cmd` of the same name, and leaves the arm where it ends (HOME brings it back). Refused while busy or while the stop is on. |
| `dance` | Says "Let's dance!", sends `arm/cmd` `dance`, then `home`. Needs the arm's `dance` (A15); until then the arm answers `fail` and it says "I can't dance right now." and goes home. |

## Fetch, step by step

1. Find the tool in `vision/tools` (seen in the last second, outside the drop spot, highest `conf`). Not seen: "I can't see the cutter."
2. `arm/cmd` `pick_at` with the tool's `x_mm`, `y_mm`, `z_mm`, `yaw_deg` (mat frame, as C sends them; the arm converts to its own frame).
3. `arm/cmd` `go_handover`, `speed: slow`.
4. `gripper/cmd` `release_on_tug`, say "Here's the cutter…", wait for `gripper/state` `holding: false`. Reminds every 20 s. After 60 s: puts it at the drop spot (if set), else goes home holding it. If `gripper/state` stops for 1 s: "The gripper stopped answering", home holding it.
5. "Here you go.", `arm/cmd` `home`.

Rules:
- Starts a job only while `safety/state` is RUN or SLOW and fresh, and only one job at a time ("Busy with…, press HOME").
- Each arm step: sent only when the arm isn't busy; must start within 3 s and end within 30 s with `result: ok`. A result from before the command doesn't count (`ts`).
- A failed step says why, waits for safety to allow moves, and sends the arm home.

```bash
uvx --with paho-mqtt python orchestrator/orchestrator.py
uvx --with paho-mqtt python orchestrator/orchestrator.py --no-gripper     # bench, before B's node runs
uvx --with paho-mqtt pytest orchestrator/                                 # 26 tests, fake arm/gripper/camera
```

## Rehearsal (`rehearse.py`): the demo end to end

Drives the **real** supervisor and orchestrator and fakes whatever isn't built yet (vision, gripper, arm), then prints PASS / FAIL per check: `hand` (a hand in the work zone → STOP within 300 ms), `vision_lost` (silent vision → STOP), `not_seen`, `fetch`, `tidy`, `stop_box` (`--manual`: you press STOP / RESUME). It refuses to fake a part that is already running: say `--real-arm`, `--real-gripper` or `--real-vision` instead.

```bash
# start these first: broker, supervisor (WITH vision for the demo), orchestrator, stop box plugged in
uvx --with paho-mqtt python orchestrator/rehearse.py                       # fake arm: nothing moves
uvx --with paho-mqtt python orchestrator/rehearse.py --real-arm --manual   # the real arm MOVES; clear the bench
uvx --with paho-mqtt python orchestrator/rehearse.py --real-arm --real-gripper --real-vision --times 5   # G3
```

With a fake arm, stop `arm/arm_node.py` first (or run everything on a test broker: `mosquitto -p 1884` and `--port 1884` on each program).

## Open questions

- Voice "stop": should it also stop the arm through the supervisor, like the box's STOP? Today it only ends the job.
- Automatic tidy (E11: a tool on the mat and no hand for 2 s) isn't built; tidy runs only when asked.
