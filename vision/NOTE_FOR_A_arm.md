# Note for A (arm) and B (gripper): jerky motion, missed grabs, failed home, squished delicate objects

From KD (C), Sun 6 Dec, updated 08:25. Read against `arm/arm_node.py` on origin/main at ae557d2 (includes A's ed6fc1d and 02dd2c8).
Only suggestions, nothing changed in `arm/` or `gripper/`. None of the numbers below have been tried on the real arm.
Traces come from a recorder on the Pi (`arm/cmd`, `arm/status`, and the tip height from the last point of `arm/joints`, i.e. what the arm's model thinks).

## What we see

- Since this morning the arm is much jerkier and misses many grabs.
- After the ruler calibration (02:15–02:29) it was accurate for a while, then got worse.
- After a delivery, or any action that ends by going home, the home often fails.

## Checked and ruled out (from the Pi, live bus)

- Safety: steady RUN at 10 Hz, no hand alarms, no gaps. Nothing stops the arm mid-move.
- Cameras: wired gigabit, ~20 ms behind, no gaps.
- Detection: a lone screwdriver was found in 99% of frames, steady to ±0.3 mm.

So the arm gets good positions and isn't stopped by safety. The cause is in the motion.

## Since your 07:52 and 08:07 commits

- ed6fc1d (the IK picked far solutions; a 6 mm step swung motor 4 by 129 deg) explains most of the jerks and the "jaw tips below the table" fails. Thanks: it matches what we saw.
- From 08:08 (node restarted on the new code) a full cycle worked once: pick, hand-over, release, home (08:12–08:13).
- Still failing after it (details in section 3):
  - **08:10:** `pick_at` screwdriver at x 343, y 369 mm refused in 0.8 s, never busy (planning). It may be the far spot, about 37 cm into the mat; the retry at y 322 worked.
  - **08:17:** `upright` from home dipped the jaws into the mat and failed.
  - **08:17:** the `home` after it went up and down several times, then landed 25 mm off and below the table: fail. The next retry worked.

## 1. Jerky motion: speed plus stop at every waypoint

Still true on main after ed6fc1d:
- `NORMAL_SPEED` is 650 (300 last night), and the arm sways at each start and stop.
- `FLOW = False`: the arm stops dead at every waypoint and waits up to 1.2 s (`_wait_still`). With waypoints 2 cm apart down (`LINE_STEP_M`) and 4 cm across (`CROSS_STEP_M`), a route becomes stop-go-stop-go.

ed6fc1d removes the wild swings between waypoints, so the stop-and-settle may no longer be needed high up.

## 2. Accuracy that fades: one fixed offset for a shoulder that sags

- The ruler readings became one constant: `JOINT_OFFSET_RAD = {2: +6.25 deg}`. The individual readings weren't saved; only the summary in 415eae5 survives.
- The same comment block says the shoulder also leans forward and stops short by 11 deg at 14 cm and 4.9 deg at 22 cm. That is sag. It changes with reach, load and servo temperature, and the servos have run for hours (motor 4 overloaded at 07:15, motor 2 at 07:55).
- Three corrections fire when the tip height looks wrong, all near the table where grabs happen:
  - the floor guard in `_drive` holds the move ("floor");
  - `_tip_above_table` eases the shoulder back 1 deg at a time, up to 6 times, then fails;
  - the overshoot fix sends one extra move of up to 12 deg.
- Some of the earlier "below the table" fails were ed6fc1d's swings, not sag. The fails at the rest spot below (section 3) still happen on the new code, so check the offset as described at the end.

## 3. Home and upright fail near the rest spot

**Signature:**
- Every successful home caught ended around x 4–6, y -153 to -155, tips at +7 to +9 mm.
- Every failed home caught came down around x 2–3, y -130/-131: 25 mm off, at -6 to -13 mm.
- So when home fails, the last way down lands in a different place and too low. It's consistent, which points at one path rather than random drift.

**08:05, old code (before ed6fc1d), right after `go_handover` with `release`:**
- Home 1: never crossed high. From the hand-over (tips 190 mm, 28 cm out) it came down while sweeping toward home, failed at 19 mm (x 88, y -178), and kept going down to 2.4 mm after reporting `fail`.
- Home 2 (orchestrator retry at once): rose to 155 mm, dropped onto rest in about 1.2 s (63 to -13 mm) at x 3, y -131. Then about 1 mm steps up (-13 to -9.1 mm, the `_tip_above_table` nudges), then fail.

**08:17, new code:**
- **`upright` from home (fail, 2.5 s):** tips started at +7.6 mm and went down to -6.3 mm, then held at -2.8 mm and failed. The `upright` action is one joint move from wherever the arm is (`[("pose", "upright")]`); from rest its path first pushes the jaws down. Suggest: from home or rest, lift straight up first, as `wrist_spin` and home already do.
- **`home` after that (fail, 28 s):** tips went 20, 148, 36, 64, 28 mm (up and down several times), then landed at x 2, y -130 and -6 mm: fail.
- **`home` retry (ok, 26 s):** also up and down (141, 41, 61, 23 mm), but ended at x 4, y -153, +6.9 mm.

**Questions for A:**
- Which path lands at y -130 instead of -155? Its log line will say; the fail reason isn't on the bus.
- Why does home go up and down several times on the new code? The 08:17 homes took 26–28 s.
- After a fail the orchestrator sends `home` at once, from a low pose next to the mat. That retry is where most fails happen.

## Suggested changes (`arm/arm_node.py`)

1. **Slow down:** `NORMAL_SPEED` to about 450. Less sway means less load-dependent lean and fewer settle waits.
2. **Flow only high up:** now that ed6fc1d removed the swings, pass through waypoints while crossing above about 10 cm, never on `approach`. In `_steps`, set `via` only for `pose`/`slow_pose` followed by `pose`/`slow_pose`. In `_step`, when the existing high check (with the limit raised to 0.10 m) is false, set `via = False` so it settles there.
3. **Near the rest spot:**
   - `upright` from home or rest: lift straight up first (see above);
   - raise `HOME_LIFT_M` from 12 mm to about 25 mm;
   - for the home route, turn the floor guard into a log line, not a fail (the rest spot is beside the mat, nothing to grab there);
   - on a failed move, hold the arm where it is (08:05 home 1 kept going another 17 mm down after the fail).
4. **Grab margin:** stop a few mm higher over the tool and let the close (which stops on the tool) do the work, rather than trusting the exact tip height.
5. **Aim after the arm is still:** `AIM_SETTLE_S` 0.5 to about 0.8, or count it from the end of `_wait_still`.
6. **Say why it failed:** add `"reason"` to `arm/status` on `result: fail`. That's a contract change in `common/topics.md`, so it needs E. It would turn every failure into a one-line diagnosis.

## Re-check the shoulder offset without the old readings

The old numbers aren't needed. Compare the ruler with what the arm itself says now:

1. With the arm warm, send it to 3 spots at a known height with `hover_at` and `"aim": false`, for example 14, 18 and 22 cm out at 40 mm up.
2. At each spot, measure the jaw tips above the mat with a ruler.
3. Compare with the commanded height. The last point of `arm/joints` gives the height the model thinks the tips are at.
4. If the gap is over about 3 mm, or differs between near and far spots, the fixed offset no longer matches: it is sag or drift, not a wrong constant.
5. Also check the motor 2 horn screw and gear slack, and the motor 2 and 4 temperatures in Station.

## 4. Delicate objects get squished (for A and B): a gentle grip with the servo only

**Why it squishes now:**
- `USE_PIEZO = False` (since 06:40), so delicate tools (pencil, lip balm, clay ball) take the normal path in `_close`: the jaw target is fully shut (`GRIP_CLOSE_TARGET = 0.0`) and the arm waits for the servo to stall.
- A stall only comes when the servo pushes as hard as it can, so a soft object is crushed first.
- The gentle settings in `gripper/limits.json` (`limit_pct: 8`, `close_step: 0.008`, `hold_squeeze: 0.005`) belong to B's `gripper.py` (`close_gentle`). The arm node drives motor 8 itself and doesn't use them.

**The clay ball never got the 8% (checked Sun 08:50):**
- `clay_ball` has `limit_pct: 8` and `stop_on_contact: true` in `limits.json` (added 06:08, 1cbc596).
- The arm node reads only `stop_on_contact` from that file (`load_delicate_tools`), to build its delicate list. It never reads `limit_pct`, `close_step` or `hold_squeeze`.
- B's `gripper.py`, the only code that applies the 8%, wasn't running: no `gripper/state` or `gripper/cmd` on the bus at 07:45 or 08:50.
- So since 06:40 (`USE_PIEZO = False`) a clay ball pick closes like a screwdriver: jaw target fully shut, at the servo's full built-in torque (the arm README says max 50%), until it stalls. On something soft the stall only comes once it's squashed.
- From 06:08 to 06:40 a delicate pick stopped on piezo contact if the piezo Pico was up. No servo load limit then either.
- No jaw torque cutoff is set anywhere in the repo. Motor 8's real max torque, protection current and overload settings live in the servo (see Station's page). Nobody has recorded them.
- The recorder (07:58–08:42) saw no clay ball pick, so there's no trace of one.

**Servo-only gentle close, for delicate tools:**
1. **Cap the force.**
   - Before closing, set motor 8's torque limit to about 10-20%: register 48 "Torque Limit" on the STS3215, RAM, 0-1000 = 0-100%. Check it against `elrobot_ik.station.registers`, and that Station allows the write.
   - Set it back to normal after letting go, and on any fail.
   - Then the servo can't squeeze harder whatever the code does. This is the most important step.
2. **Never target fully shut.** Move the target in small steps (about 0.008 of the 0-1 range per 50 ms tick), each just ahead of where the jaws are. The servo's force grows with the gap between target and position, so a small gap means a small squeeze.
3. **Contact from the servo itself.** Stop when either:
   - the present load (register 60; `gripper.py` already reads it via Station) rises a few % above its free-closing level; or
   - the jaws stop following the target, so the gap grows past about `stall_gap`.
4. **Hold lightly.**
   - Set the target to where contact happened plus `hold_squeeze` (0.005).
   - Keep the existing squeeze test before lifting: ask for a bit tighter; closing freely means nothing is held.
5. **Optional: known size.** `vision/mac/refs/overhead/sizes.json` gives each object's size. For the clay ball and lip balm, target "width minus about 2 mm" so it can't go much further even before contact is noticed.

Steps 2-4 are what `close_gentle` already does. The quickest route is probably for `_close` to do the same for `self.delicate` picks, with the torque cap on top.

**Tuning:** try the clay ball at 10%, 15% and 20% torque. Use the lowest that lifts it without slipping, and put it per tool in `limits.json` (for example `"torque_pct"`, which is B's file).
