# E — Orchestrator

Runs on the Mac. The team's "brain": turns `voice/intent` (voice, keyboard, the stop box's GO and HOME) into steps, and is the only sender of `arm/cmd` and `gripper/cmd`. It also sends `ui/say`. Plain code decides every move; the arm still obeys only `safety/state`.

Tasks: E8 (fetch), E11 (tidy) in the build plan. Code against `common/topics.md`; test alone with `common/fake_bus.py`.

## Status (Sat 5 Dec)

| Intent | State |
|---|---|
| `fetch <tool>` | Written for the **no-holder** plan: camera position → `pick_at` → `go_handover` (slow) → gripper `release_on_tug` → "Here you go" → `home`. Waits until the arm's `pick_at` (A11) exists; today the arm answers `fail` and the orchestrator says so and sends the arm home. |
| `home` | Works: ends the current job, then `home` once the arm is free and safety allows. |
| `stop` (voice) | Ends the current job only. The arm finishes its current step: the real stop is the stop box. |
| `tidy`, `dance` | Not built: says "isn't ready yet". Tidy needs a drop spot (no holders); dance needs an arm action. |

## Fetch, step by step

1. Find the tool in `vision/tools` (seen in the last second, highest `conf`). Not seen: "I can't see the cutter."
2. `arm/cmd` `pick_at` with the tool's `x_mm`, `y_mm`, `z_mm`, `yaw_deg` (mat frame, as C sends them; the arm converts to its own frame).
3. `arm/cmd` `go_handover`, `speed: slow`.
4. `gripper/cmd` `release_on_tug`, say "Here's the cutter…", wait for `gripper/state` `holding: false`. Reminds every 20 s and keeps holding: with no holders there is nowhere to put it back yet.
5. "Here you go.", `arm/cmd` `home`.

Rules:
- Starts a fetch only while `safety/state` is RUN or SLOW and fresh, and only one job at a time ("Busy with…, press HOME").
- Each arm step: sent only when the arm isn't busy; must start within 3 s and end within 30 s with `result: ok`. A result from before the command doesn't count (`ts`).
- A failed step says why, waits for safety to allow moves, and sends the arm home.

```bash
uvx --with paho-mqtt python orchestrator/orchestrator.py
uvx --with paho-mqtt pytest orchestrator/                  # 14 tests, fake arm/gripper/camera
# without C and B: fake camera + gripper (not safety, if the supervisor runs)
uvx --with paho-mqtt python common/fake_bus.py --fake vision gripper
```

## Open questions

- Tidy and "nobody took it": where does a tool go without holders? A fixed drop spot or tray (one taught position, like `handover`) would need one new `arm/cmd` action in `common/topics.md`.
- Voice "stop": should it also stop the arm through the supervisor, like the box's STOP? Today it only ends the job.
