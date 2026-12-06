"""A: the arm's MQTT node (tasks A9 and A10).

Listens on `arm/cmd`, reports on `arm/status` (10 Hz + on done), and moves the arm only while the
latest `safety/state` is RUN or SLOW and younger than 300 ms (common/topics.md, fail-safe rule A).
If the signal turns STOP, goes stale or stops arriving mid-move, the arm holds where it is
(torque stays on: it may be holding a tool) and the action reports `result: fail`.

Named positions come from arm/poses.json (joint angles, taught by hand or with the leader arm):
    home (falls back to rest), handover, above_<tool>, in_<tool>, upright (dance)
An action whose positions are not taught yet fails at once without moving.

pick_at (A11 + A13): the tool's mat position from C (x_mm, y_mm, z_mm, yaw_deg) -> arm frame with
common/arm_base.json (A7, see measure_base.py) -> IK solves for "above" and "down" with the gripper pointing
straight down and the jaws across the tool, all before the arm moves (unreachable = fail, nothing moved).
Then: straight up where it is to CLEAR_Z_M (15 cm; the gripper may tilt up there), across at that height,
jaws open, down to the top of the straight line above the tool (TRANSIT_Z_M, ~9 cm pointing straight down),
down the vertical line to APPROACH_M above it, centre the jaws on the tool with the gripper camera (gripper/aim),
the rest of the way down slowly, close; the jaws stop short on the tool ("stalled") or close fully
(missed: open, up, down again, one more try, then fail); ease off a little; straight back up the same line; the gripper camera checks the tool is still between the
jaws as wide as right after the close (it slipped out: fail, gripper/aim near_px).
Delicate tools (B's piezo pad, gripper/piezo): for a tool marked "stop_on_contact" in gripper/limits.json
(or a pick_at with "delicate": true) the jaws close slower and stop the moment the pad feels contact, then
squeeze only DELICATE_SQUEEZE more, instead of closing until the servo stalls. No gripper/piezo messages
(piezo Pico off) = they close as before. Other tools ignore the piezo.
place_in_holder (A12, no holders): the same way down at common/drop_spot.json, jaws open, up, home.

dance (A15): fast climb to straight up facing forward (nothing sweeps over the bench), then a flowing
groove streamed on the beat, several joints at once (DANCE_KEYS): a slow worm-like wave running up the
arm, then the same while the base sways, a bow; then home. The moves are small offsets from
`upright` (DANCE below), each checked against joint limits and collisions; a dance move that fails the
check is skipped, not forced. Safety works as for every move: STOP holds the arm at once and the
dance reports fail. Untested on the real arm until it is tried with the bench clear.

Run on the Mac (Station running, arm calibrated; the IK API does not need to be running):
    uv run --project norma-core/software/station/examples/elrobot-ik-api --with paho-mqtt \
        python arm/arm_node.py
Test alone:
    python common/fake_bus.py --fake safety      # then type stop / run / slow
    mosquitto_pub -t arm/cmd -m '{"action": "home"}'
Dry run (no arm needed, prints what it would do):
    python arm/arm_node.py --fake-arm
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import time
from pathlib import Path

from mat_frame import jaw_yaws, load_arm_base, load_drop_spot, mat_to_arm, wrap_pi

POSES_FILE = Path(__file__).with_name("poses.json")
ARM_ID = "5B61034636"
ARM_MOTORS = (1, 2, 3, 4, 5, 6, 7)  # 8 is the gripper
SAFETY_MAX_AGE_S = 0.3
SLOW_FACTOR = 0.3  # SLOW = at most 30% speed
NORMAL_SPEED = 450  # servo steps/s (975 until Sun 6 Dec 09:45, user: KD's slow-down; 650 until Sun 6 Dec 08:40, user: try 1.5x; 300 until Sun 6 Dec 04:45, 400 until 06:15, 500 until 07:10: too slow)
VIA_TOL_HIGH_STEPS = 160   # high up (both ends above THIN_LOW_Z_M): the next goal goes out before the servo
                           # brakes (650 steps/s at accel 10-12 needs ~150-210 steps): one flowing move, no dip
VIA_TOL_STEPS = 60  # a waypoint on the way (not the end of a route) counts as passed this close (~5 deg per
                    # joint): the next goal goes out while still moving, so routes flow instead of stop-settle-
                    # nudge at every 4 cm (Sun 6 Dec: "jerky, it keeps adjusting")
SETTLE_S = 0.25
IK_MARGIN_RAD = 0.0   # see StationMover.connect: nearest solution to the seed wins (3 deg was not enough: rest sits 2-3 deg from three limits)
SYNC_SPEEDS = False       # scale each motor's speed and accel by its share so all arrive together? Off since Sun 6 Dec
                          # 09:55 (user: the base turned much slower than before 06:31). Off = one speed and accel
                          # for all (m2/m3 still at most HEAVY_MAX_SPEED), as before 06:31: the path can bend
MIN_SYNC_SPEED = 20       # servo steps/s: the floor for a motor that barely moves (0 would mean full speed)
HEAVY_MOTORS = (2, 3)     # shoulder and elbow: they shake the whole arm, so they keep the old (pre-1.5x) speed
HEAVY_MAX_SPEED = 650     # (a ratio 650/975 until 09:45, when NORMAL_SPEED went to 450) user, Sun 6 Dec 08:50: "m2 and m3 can stay at the old speed while others can be faster".
                                # A synced move slows as a whole until m2/m3 turn no faster than this share of the asked
                                # speed (slowing only them would make them arrive late and bend the path, 06:22)
# Every move gives each motor its own speed and acceleration, in proportion to how far it turns, so all arrive
# together and the arm follows the straight joint path the planner checked. One speed for all (the IK API's way)
# let the small turns finish first: crossing home from the hand-over (30-40 deg per waypoint) bent the path down
# until the jaws touched the mat (Sun 6 Dec 06:22).     # the IK service: positions unchanged this long = stopped (its default 0.4 s)
FRESH_STATE_S = 0.15     # before a move, wait (up to 2 s) for motor state this fresh: long IK planning holds the
                         # loop and Station's state goes stale (home failed: "latest motor state is 1420 ms old")
SHOULDER_FIX_BELOW_M = 0.06   # the shoulder-overshoot correction only near the mat (goal tip lower than this);
                              # higher up a few mm don't matter and the extra move made every route stutter
ACCEL = 8   # (6 until Sun 6 Dec 09:55, user asked) gentler starts and stops (10 until Sun 6 Dec 07:40: the arm swayed and vibrated at each one)
FLOW = False   # pass waypoints on the move (VIA_TOL_*)? Off since Sun 6 Dec 07:40: a new goal mid-swing shook
               # the arm ("better to stop and stabilize than moving and missing with jerky movements")
FLOW_HIGH = True          # ...but pass planned waypoints high up (KD's note, Sun 6 Dec 09:10): pose to pose only, never
FLOW_HIGH_Z_M = 0.10      # on the way down, with both ends this high. Lower down it stops and settles as before
REACH_TORQUE_MOTORS = (2, 3, 4, 5)   # shoulder, elbow, wrist: 3 since Sun 6 Dec 10:45, 4 and 5 since 11:00 (user asked)
M2_TORQUE_NORMAL = 500    # their torque limit (reg 0x30, RAM, 0-1000) in close, as all the motors were set
M2_TORQUE_BY_REACH = ((0.28, 850), (0.20, 750))   # (tip at least this far from the base axis, m: limit): stretched out
                          # m2 carries the whole arm and overloaded at max reach (user, Sun 6 Dec 10:40). Raised for a
                          # pick_at this far out and while the tip stays out there; back to normal once in close.
                          # A far pick that fails goes to PICK_FAILS_FILE with its distance: raise a band if they do
PICK_FAILS_FILE = Path(__file__).resolve().parent / "pick_fails.jsonl"
JAW_TORQUE_NORMAL = 500   # motor 8 torque limit (reg 0x30, RAM, 0-1000): 500 as all the motors were set (read 09:10)
DELICATE_TORQUE = 150     # delicate tools (limits.json stop_on_contact): the jaws close with at most 15% so a soft
                          # one stops them before it squashes (KD's note: try 10-20%). Per tool: "torque_pct"
STILL_S = 0.2        # after each move: every arm motor within settle jitter this long = the arm is still
STILL_MAX_S = 1.2    # ...but wait no longer than this for it
GRIP_OPEN = 0.95  # 1.0 strains the gripper against its end stop
GRIP_CLOSED_DEFAULT = 0.2  # until B's close_gentle takes over
JAW_CLOSE_TO = 0.19       # jaw_close (stop box CLOSE JAW): where the gripped jaws just touch, so no straining
                          # (measured Sat 5 Dec 23:30 with the new grips: touch ~0.185, squeezed 0.174)
SPIN_MARGIN_RAD = 0.05    # wrist_spin turns to this far inside each end of the wrist's range
WATCH_PERIOD_S = 0.05
FRESH_GATE_WAIT_S = 1.0   # after planning blocked the loop (06:54 Sun: two forceps fetches refused, "signal lost")
# arm/joints (for the status screen's 3D arm): positions of these model frames, base to tool point.
SKELETON = ["base_link", "Joint_01_1", "Joint_02_1", "Joint_03_v1_1", "Joint_04_v1_1", "Joint_05_v1_1",
            "Joint_06_v1_1", "Gripper_Base_v1_1", "tcp"]


def skeleton_points(model, angles: list[float]) -> list[list[float]]:
    """[x, y, z] in metres (arm frame: base axis at table level, x forward, y left, z up) for SKELETON."""
    from elrobot_ik.kinematics.transforms import urdf_to_world
    model.set_angles(angles)
    return [[round(float(v), 4) for v in urdf_to_world(model.frame_urdf(f))[:3, 3]] for f in SKELETON]
# pick_at (A11) and the put-down at the drop spot (A12): all heights are of the tool point (the closed jaws' tip
# edge) above the mat, metres. The gripper points straight down.
MIN_GRIP_Z_M = 0.008      # never lower than this: the jaw tips would scrape the mat
MAX_GRIP_Z_M = 0.04
GRIP_BELOW_TOP_M = 0.01   # grip this far below the top C reports (z_mm), so the jaws reach around the handle
APPROACH_M = (0.05, 0.035, 0.025)   # go this high above the grip first, then straight down; lower ones only
                                    # where the arm can't hover higher (the edge of reach, 22-24 cm out)
APPROACH_FACTOR = 0.4     # the last bit down: 40% of normal speed
TRANSIT_Z_M = (0.15, 0.12, 0.10, 0.09, 0.08, 0.07)  # cross over to the tool this high (tool point above the mat,
                          # the highest the arm reaches there), then straight down: never sweep low past other tools.
                          # Gripper pointing down, the real arm reaches ~90 mm up at 18 cm out, ~58 mm at 21 cm
                          # (offline check, Sun 6 Dec): from upright the tool point only comes down to this height
                          # at the very end of the swing, and the line down stays within 1 mm of the vertical
THIN_TOL_M = 0.006         # a run of planned waypoints is merged where one synced joint move stays this close to
THIN_TOL_LOW_M = 0.002     # the planned route (this close where it comes within THIN_LOW_Z_M of the table): each
THIN_LOW_Z_M = 0.06        # waypoint slows the servos down; fewer of them = smoother and quicker, same route
LINE_STEP_M = 0.02        # the straight line down and back up is waypoints this far apart (one joint move
                          # between two of them bends off the line by only a mm or so)
# No stop at upright between moves (Sun 6 Dec, the user: "hover above enough to not knock the tools around"):
# a tool point lower than SAFE_Z_M first rises straight up where it is, then the arm goes straight across to
# the next high point. Home = straight across to LIFT_Z_M above the rest spot (beside the arm, off the mat),
# then slowly down. Offline (real model): rest -> a tool directly dips to 27-40 mm over the mat; this way the
# tool point stays at the crossing height (58-150 mm) over the mat.
SAFE_Z_M = 0.055
LIFT_Z_M = (0.12, 0.10, 0.08, 0.07, 0.06, SAFE_Z_M)   # rise this high, the highest that solves (~58 mm
                                # is all the arm reaches 22 cm out, Sun 6 Dec 02:19)
# crossing over the mat (Sun 6 Dec 03:15: going to the hand-over from 90 mm up, the pliers held by one handle
# dragged on the mat): straight up where it is to CLEAR_Z_M, across at that height in CROSS_STEP_M steps, then
# down. Straight down the gripper reaches only ~100 mm up, so up there it may tilt (TILTS_RAD).
CLEAR_Z_M = (0.15, 0.13, 0.12, 0.10)   # the highest that solves all the way across
CROSS_STEP_M = 0.04
# A waypoint a few cm from the last one may turn no motor more than this. More means the solver jumped to another
# arrangement of the joints: the arm swings wildly between two near points (motor 7 turned 325 deg on a 4 cm step
# home, Sun 6 Dec 08:00). The planner then tries a tilt / height / jaw direction that doesn't.
MAX_SWING_RAD = math.radians(75)
TILTS_RAD = tuple(math.radians(d) for d in (0, 15, 30, 45, 60))
TIP_FLOOR_M = 0.0         # the tool point (jaw tips) never below the table top, by the arm's own joint readings:
                          # a move aiming lower is refused; one that sinks below it (the shoulder stops forward of
                          # its goal and the tip drops) is held, then the shoulder is eased back until it's above
TURN_Z_M = 0.08           # a gripper not pointing down (at rest it lies on its side) goes straight up as it is to
                          # this height before it turns (and comes down as it will lie): turning the wrist ~130 deg
                          # near the table swung the jaw tips into it (Sun 6 Dec, getting up from home)
TIP_NUDGE_RAD = math.radians(1.0)   # each ease-back of the shoulder, from where it is; at most TIP_NUDGES of them
TIP_NUDGES = 6
HOME_LIFT_M = 0.025       # home ends this far above the taught rest (same turn): rest lies on the mat, and the last
                          # bit down pressed the jaws in, motor 4 strained, crept for 8 s a move and overloaded (07:15 Sun)
VIA_STUCK_S = 0.25        # a waypoint the arm stops closing in on (by 3 steps) this long counts as passed
FLOOR_Z_M = 0.03          # nothing waits or crosses lower than this over the mat (the straight line onto a tool aside)
MAX_REACH_M = 0.35        # quick refusal; the IK has the final say (about 0.24 m with the gripper down, to ~35 cm
                          # tilted: FAR_TILTS_RAD; 0.26 until Sun 6 Dec 10:20, branch far-picks, user asked)
FAR_TILTS_RAD = tuple(math.radians(d) for d in (15, 25, 35, 45))   # a pick the gripper can't reach pointing straight
                          # down: the same tilt (top of the gripper towards the base) all the way down the line, so the
                          # wrist doesn't swing on the way; the taught far pose (taught_1, 38.7 cm) is tilted ~45 deg
GRIP_CLOSE_TARGET = 0.0   # close fully: "stalled" on the way = the jaws met the tool
GRIP_SHUT = 0.174         # a full close with nothing held stops here (new grips, Sat 5 Dec 23:30: 0.174 twice)
GRIP_EMPTY_BELOW = GRIP_SHUT + 0.02   # jaws closer than this after the close: nothing between them (touch ~0.185)
GRIP_RELIEVE = 0.005      # after a stalled close, back off this little so the servo doesn't strain (IK API advice).
                          # Was 0.05: the padded jaws squeeze only ~0.011 past touch (0.185 -> 0.174), so 0.05
                          # let go of the tool and parts slipped out on the way up (Sun 6 Dec)
# Piezo pad in the fixed jaw (B, gripper/piezo): delicate tools stop closing on contact.
PIEZO_MAX_AGE_S = 1.0        # no gripper/piezo for this long = piezo Pico off: close as before
USE_PIEZO = False            # Sun 6 Dec 06:40, the user: ignore the piezo for now (it fired on nothing on a pencil):
                             # delicate tools close until the jaws stall like the rest. True = stop on contact again
PIEZO_IGNORE_S = 0.15        # contact this soon after the close starts = the jaw's own start jerk
DELICATE_CLOSE_FACTOR = 0.4  # delicate tools close at 40 % speed: less overshoot after the contact
DELICATE_SQUEEZE = 0.02      # after contact, close this much more (0-1 open), just enough to hold
# Gripper-camera aim (vision/mac/jaw_aim.py -> gripper/aim): at <name>_above, before the slow way down, move the
# open jaws across until the tool sits midway between them. Measured Sun 6 Dec 01:47 over the screwdriver at 17 cm:
# vision's position was ~18 mm off across the jaws there, more than the ~7 mm the 39 mm open jaws leave around a
# 24 mm handle, so a pad came down on the handle and dragged it away.
AIM_MM_PER_PX = 0.33      # at the hover height, 17 cm out: moves of +27, -18, +15 mm shifted the tool 73, 54, 48 px
AIM_OK_PX = 6             # this close to the middle (~4 mm): go down
AIM_TRIES = 4
AIM_MAX_M = 0.04          # more than this from where vision said: not the tool, don't go down
AIM_SETTLE_S = 0.8        # (0.5 until Sun 6 Dec 09:10, KD's note: aim once the arm is still) after arriving, only frames from this much later (camera 5 Hz + lag)
AIM_WAIT_S = 2.0
TWO_ARMED = {"cutter", "tool3"}   # grip one handle, not both (both: the jaws ride on the splayed pair, it slips); forceps are gripped by the head or middle like one piece (the user, Sun 6 Dec: the strip search chased between its arms)
TOOL_LENGTH_M = {"cutter": 0.129, "forceps": 0.124, "tool3": 0.128}   # vision/mac/refs/overhead/sizes.json
ARM_SHIFT_FRAC = (0.25, 0.30)  # look this share of the tool's length from its middle (vision's rectangle centre)
                          # along it, either way, for the end where the two handles lie apart; a little further out
                          # if they are seen too close. 0.25 = the middle of a handle (cutter: 32 mm out, 32 mm from
                          # the handle end); 0.30 still 26 mm from it. Sun 6 Dec: 50 mm out gripped the cutter by its
                          # very end, the middle by the metal joint (the user: unsafe)
ARM_GAP_PX = 100          # the handle strips at least this far apart (~33 mm at 0.33 mm/px): the jaws open 39 mm, so
                          # centred on one handle (~10 mm wide) the pads clear the other by ~5 mm (06:21: the cutter's
                          # handles 111 px apart at 35 mm out sent the jaws out to the very end at 50 mm)
HOLD_KEEP_FRAC = 0.6       # after the lift the tool must still look this wide (gripper/aim near_px) as right after the
                          # close, else it fell: held screwdriver 75 px, the same lying 50 mm below the jaws 31-42 px
SQUEEZE_TEST = 0.06       # after the lift, ask the jaws this much tighter: a tool stops them at once
SQUEEZE_FREE = 0.035      # closed this much further = nothing between them (it fell), whatever the camera says
                          # (Sun 6 Dec 03:30: the pliers lay 8 cm under the empty jaws and looked as wide as held)
HOLD_MIN_REF_PX = 10      # narrower than this right after the close: the camera can't judge it, skip the check
AIM_ALIVE_S = 2.0         # no gripper/aim for this long = jaw_aim not running: go down where vision said
LIMITS_FILE = Path(__file__).resolve().parent.parent / "gripper" / "limits.json"
PLACE_Z_M = 0.03          # release the tool this high above the mat at the drop spot
HOME_DOWN_FACTOR = 0.9    # the last bit down to home: 90% of normal speed (was 30%, too slow; Sat 5 Dec)
RELEASE_TOLERANCE_RAD = 0.2  # ~11 deg: a hand taking the tool pushes the wrist off the pose (6.3 deg, Sun 6 Dec)
HOME_NEAR_M = 0.02         # the dance starts "at home" with the jaw tips this close to home's (see _at_home)
HOME_TOLERANCE_RAD = 0.05  # ~3 deg: already at home, skip the trip up to upright

# The dance: keyframes (beat seconds, joint offsets in rad from straight-up-facing-forward, jaws or None).
# Every keyframe moves several joints at once and is sent on the beat, before the arm arrives, so the
# motion flows instead of stopping between moves. Motors: 1 base turn, 2 shoulder lean, 4 elbow,
# 5 forearm turn, 6 wrist bend, 7 wrist turn. All keyframes and the paths between them are checked
# against joint limits and collisions before the dance starts; one that fails is left out.
DANCE_SPEED = 1050        # (700 until Sun 6 Dec 08:40, 1.5x trial) servo steps/s: smooth, not snappy (driver max 1500; normal moves: NORMAL_SPEED)
DANCE_ACCEL = 25          # gentle starts and stops (driver max 100; normal moves: ACCEL)
DANCE_CLIMB_SPEED = 1200  # (800 until 08:40) the trip up to straight-up before the groove
DANCE_BASE_TURN = 0.0     # the groove faces forward: upright's own base turn (-1.5) sits near the -1.55 stop


def _worm(cycles: int, steps_per_cycle: int, beat: float, sway: float) -> list:
    """A wave running up the arm like a worm: shoulder (2), elbow (4) and wrist (6) bend in the same plane,
    each a little after the one below it; the wrist turn (7) rolls along, the base (1) sways at half pace."""
    keys = []
    for i in range(cycles * steps_per_cycle):
        ph = 2 * math.pi * i / steps_per_cycle
        keys.append((beat, {2: 0.22 * math.sin(ph), 4: 0.45 * math.sin(ph - 1.0), 6: 0.55 * math.sin(ph - 2.0),
                            7: 0.35 * math.sin(ph - 2.5), 1: sway * math.sin(ph / 2)}, None))
    return keys


DANCE_KEYS: list[tuple[float, dict[int, float], float | None]] = (
    _worm(2, 8, 0.4, 0.0)                                              # wriggle in place
    + _worm(4, 8, 0.4, 0.5)                                            # wriggle while swaying side to side
    + [(1.2, {2: 0.1, 4: 0.3, 6: 0.6, 7: 0.0}, 0.95)]                  # a bow, jaws open (then it settles
)                                                                      # back to straight up and goes home)



def plain_speeds(speed: int, motors) -> dict[int, int]:
    """SYNC_SPEEDS off: the asked speed for every motor, the shoulder and elbow at most HEAVY_MAX_SPEED."""
    return {m: max(1, round(min(speed, HEAVY_MAX_SPEED) if m in HEAVY_MOTORS else speed)) for m in motors}


def synced_speeds(speed: int, shares: dict[int, float]) -> dict[int, int]:
    """Each motor's speed for a synced move: its share of the move's speed, where the move's speed is the asked one
    lowered just enough that the shoulder and elbow (HEAVY_MOTORS) turn no faster than HEAVY_MAX_SPEED."""
    move = float(speed)
    for m in HEAVY_MOTORS:
        if shares.get(m, 0) > 0:
            move = min(move, HEAVY_MAX_SPEED / shares[m])
    return {m: max(MIN_SYNC_SPEED, round(move * k)) for m, k in shares.items()}

class SafetyGate:
    """The arm may move only while the latest safety/state is RUN or SLOW and fresh."""

    def __init__(self, max_age_s: float = SAFETY_MAX_AGE_S):
        self.max_age_s = max_age_s
        self.state: str | None = None
        self.received_at: float | None = None  # monotonic time of the last message

    def update(self, payload: dict, now: float, wall_now: float | None = None) -> None:
        state = payload.get("state")
        ts = payload.get("ts")
        wall_now = time.time() if wall_now is None else wall_now
        # A message already old when it arrives (e.g. queued by the broker) counts as stale.
        if state not in ("RUN", "SLOW", "STOP") or (isinstance(ts, (int, float)) and wall_now - ts > self.max_age_s):
            state = "STOP"
        self.state, self.received_at = state, now

    def allows(self, now: float) -> bool:
        return (self.state in ("RUN", "SLOW") and self.received_at is not None
                and now - self.received_at < self.max_age_s)

    def why_not(self, now: float) -> str:
        if self.state is None:
            return "no signal"
        if self.state in ("RUN", "SLOW"):
            return "signal lost (older than 300 ms)"
        return self.state

    def speed_factor(self) -> float:
        return SLOW_FACTOR if self.state == "SLOW" else 1.0


class StopMove(Exception):
    """The safety gate closed (or a step could not run): the action fails."""


# Measured Sun 6 Dec 02:15-02:29 (ruler on the jaw tips at 5 spots, 13-22 cm out, 13-68 mm up): the tips sat
# 13-25 mm lower than the model said from the joint readings, more the further out, and the jaws leaned out.
# One offset explains all five: the shoulder (motor 2) is 6.25 deg further forward than its reading
# (left over: 1.3 mm rms, worst 2.3 mm; no other single joint fits). The model's angle = reading + offset.
JOINT_OFFSET_RAD = {2: math.radians(6.25)}
# The shoulder sometimes stops short of its goal, leaning further forward (11 deg at 14 cm, 4.9 deg at 22 cm;
# within 1 deg at other spots): one corrective goal, only back (up), never further down.
SHOULDER_SETTLE_RAD = math.radians(1.5)
SHOULDER_FIX_MAX_RAD = math.radians(12)


def m2_torque_for(dist_m: float) -> int:
    """Motor 2's torque limit for the tool point this far (m) from the base axis (M2_TORQUE_BY_REACH)."""
    for at_least, limit in M2_TORQUE_BY_REACH:
        if dist_m >= at_least:
            return limit
    return M2_TORQUE_NORMAL


def swing_problem(a: list[float], b: list[float], limit: float | None) -> str | None:
    """Why the move a -> b turns a motor by more than limit (rad), or None (also with no limit)."""
    if limit is None:
        return None
    j = max(range(7), key=lambda k: abs(b[k] - a[k]))
    if abs(b[j] - a[j]) <= limit:
        return None
    return f"motor {j + 1} would swing {math.degrees(b[j] - a[j]):.0f} deg (another arrangement of the arm)"


class StationMover:
    """Moves the real arm through Station, reusing the elrobot-ik package (calibration, collisions).
    Angles in and out are the model's (JOINT_OFFSET_RAD applied), as the IK and collision checks use them."""

    def __init__(self, svc, client, serial: str):
        self.svc, self.client, self.serial = svc, client, serial
        self._goals: dict[int, int] = {}

    @classmethod
    async def connect(cls, station_url: str, serial: str) -> StationMover:
        from elrobot_ik.config import Settings
        from elrobot_ik.kinematics.model import ElrobotModel
        from elrobot_ik.service import ArmService
        from elrobot_ik.station.client import StationClient

        settings = Settings(station_url=station_url)
        try:
            import dataclasses
            settings = dataclasses.replace(settings, settle_window_s=SETTLE_S)
        except (TypeError, ValueError):
            pass
        if getattr(settings, "stop_mirroring", None) is not False:
            # Unpatched IK API (or STOP_MIRRORING=1): every move would torque off the whole arm first.
            raise SystemExit("Apply arm/patches/elrobot-ik-api-no-mirroring-stop.patch to the IK API "
                             "and leave STOP_MIRRORING unset (see arm/README.md).")
        client = StationClient(settings.station_url)
        await client.start()
        if not await client.wait_frame(10):
            raise SystemExit(f"No motor state from Station at {station_url}")
        model = await asyncio.to_thread(ElrobotModel)  # keep the Station link alive while it loads
        mover = cls(ArmService.build(client, settings, model), client, serial)
        import elrobot_ik.service as service_module
        service_module.drive_commands = mover.synced_drive_commands   # the IK API's moves too
        import elrobot_ik.kinematics.ik as ik_module
        # The solver ranks its solutions by room from the joint limits first (up to 15 deg), nearness to the seed
        # second: near a limit (rest, the low poses) each waypoint took a different arrangement of the arm, and
        # neighbouring waypoints mm apart swung a joint 120-320 deg (the wild, jerky moves, Sun 6 Dec). With 3 deg
        # 0 every solution ties on room and the one nearest where the arm is wins (rest sits 2-3 deg from the limits of
        # motors 1, 4 and 6, so the nearby solution always had 0 deg room and lost even to a 1.3 deg far one).
        ik_module._MARGIN_CAP_RAD = IK_MARGIN_RAD
        return mover

    def synced_drive_commands(self, bus_serial: str, goals: dict[int, int], speed: int, accel: int) -> list:
        """drive_commands with each motor's speed and acceleration scaled by its share of the longest turn."""
        from elrobot_ik.station import registers as R
        from elrobot_ik.station.commands import drive_commands, sync_write
        cmds = drive_commands(bus_serial, goals, speed, accel)      # [torque, speed, accel, goal]
        if not SYNC_SPEEDS:
            self._shares = {}
            cmds[1] = sync_write(bus_serial, R.ADDR_GOAL_SPEED,
                                 [(m, v.to_bytes(2, "little")) for m, v in plain_speeds(speed, goals).items()])
            return cmds
        try:
            bus = self.svc.resolve(self.serial)
            dist = {m: abs(g - bus.motor(m).steps) for m, g in goals.items()}
        except Exception:
            return cmds
        far = max(dist.values(), default=0)
        if far <= 0 or len(goals) < 2:
            return cmds
        self._shares = {m: d / far for m, d in dist.items()}
        cmds[1] = sync_write(bus_serial, R.ADDR_GOAL_SPEED,
                             [(m, v.to_bytes(2, "little")) for m, v in synced_speeds(speed, self._shares).items()])
        if accel > 0:                                               # 0 = no ramp at all: leave it alone
            cmds[2] = sync_write(bus_serial, R.ADDR_ACCEL, [(m, bytes([max(1, round(accel * k))])) for m, k in self._shares.items()])
        return cmds

    def _bus(self):
        bus = self.svc.resolve(self.serial)
        self.svc._require_movable(bus)
        return bus

    planning_from: list[float] | None = None   # ArmNode._run plans from this one reading

    def current(self) -> list[float]:
        if self.planning_from is not None:
            return list(self.planning_from)
        q = list(self.svc._current_angles(self._bus()))
        for m, off in JOINT_OFFSET_RAD.items():
            q[m - 1] += off
        return q

    @staticmethod
    def _to_servo(angles: dict[int, float]) -> dict[int, float]:
        return {m: a - JOINT_OFFSET_RAD.get(m, 0.0) for m, a in angles.items()}

    def points(self) -> list[list[float]]:
        return skeleton_points(self.svc.model, self.current())

    def tcp(self, angles: list[float] | None = None) -> list[float]:
        """Tool point (x, y, z) in metres, arm frame, now or for the given angles."""
        return skeleton_points(self.svc.model, list(angles) if angles is not None else self.current())[-1]

    def gripper_angle(self, fraction: float) -> float:
        return self.svc._gripper_angle(fraction)

    def gripper_fraction(self) -> float:
        return self.svc._gripper_fraction(self.current()[7])

    def fraction_of(self, angle: float) -> float:
        return self.svc._gripper_fraction(angle)

    def joint_range(self, motor: int) -> tuple[float, float]:
        lim = self.svc.mapper.limits[motor - 1]
        return lim.lower, lim.upper

    def solve_tcp(self, xyz: tuple[float, float, float], jaw_yaw: float, seed: list[float]) -> tuple[list[float] | None, str | None]:
        """Joint angles that put the tool point at xyz (arm frame, m) pointing straight down, the jaws opening
        along jaw_yaw (rad, 0 = forward). Solve only, nothing moves. Returns (angles, None), or (None, why) if
        out of reach, or (angles, why) if the way there from seed hits a joint limit or a collision.
        Runs on the event loop on purpose: the placo model is shared with arm/joints (display)."""
        from elrobot_ik.kinematics.transforms import make_transform, rpy_to_rotation
        T = make_transform(rpy_to_rotation(-math.pi / 2, 0.0, jaw_yaw), xyz)
        res = self.svc.solver.solve_pose(T, list(seed), accept=self.svc._collision_free)
        if not res.reachable:
            return None, f"out of reach ({res.position_error * 1000:.0f} mm off)"
        angles = [float(a) for a in res.angles]
        angles[7] = seed[7]
        return angles, self.segment_problem(list(seed), angles)

    def solve_high(self, xyz: tuple[float, float, float], jaw_yaw: float, seed: list[float],
                   max_swing: float | None = None) -> tuple[list[float] | None, str | None]:
        """Like solve_tcp, but the gripper may tilt (up to MAX_TILT_RAD, towards or away from the base) when it
        can't point straight down there: straight down it reaches only ~100 mm up, crossing is CLEAR_Z_M."""
        import numpy as np
        from elrobot_ik.kinematics.transforms import make_transform, rpy_to_rotation
        down = np.asarray(rpy_to_rotation(-math.pi / 2, 0.0, jaw_yaw))
        phi = math.atan2(xyz[1], xyz[0])
        u = np.array([-math.sin(phi), math.cos(phi), 0.0])          # horizontal, across the reach
        K = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
        last = "out of reach"
        for tilt in TILTS_RAD:
            for sign in ((1.0, -1.0) if tilt else (1.0,)):
                a = sign * tilt
                R = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K   # tilt about u
                res = self.svc.solver.solve_pose(make_transform(R @ down, xyz), list(seed), accept=self.svc._collision_free)
                if not res.reachable:
                    continue
                angles = [float(v) for v in res.angles]
                angles[7] = seed[7]
                why = swing_problem(seed, angles, max_swing) or self.segment_problem(list(seed), angles)
                if why is None:
                    return angles, None
                last = why
        return None, last

    def solve_tilted(self, xyz: tuple[float, float, float], jaw_yaw: float, tilt: float, seed: list[float]
                     ) -> tuple[list[float] | None, str | None]:
        """Like solve_tcp, the gripper tilted by exactly tilt (rad) about the horizontal axis across the reach
        (sign as solve_high's). For far picks: one tilt for the whole line down."""
        import numpy as np
        from elrobot_ik.kinematics.transforms import make_transform, rpy_to_rotation
        down = np.asarray(rpy_to_rotation(-math.pi / 2, 0.0, jaw_yaw))
        phi = math.atan2(xyz[1], xyz[0])
        u = np.array([-math.sin(phi), math.cos(phi), 0.0])
        K = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
        R = np.eye(3) + math.sin(tilt) * K + (1 - math.cos(tilt)) * K @ K
        res = self.svc.solver.solve_pose(make_transform(R @ down, xyz), list(seed), accept=self.svc._collision_free)
        if not res.reachable:
            return None, f"out of reach ({res.position_error * 1000:.0f} mm off)"
        angles = [float(v) for v in res.angles]
        angles[7] = seed[7]
        return angles, self.segment_problem(list(seed), angles)

    def solve_like(self, xyz: tuple[float, float, float], ref: list[float], seed: list[float]
                   ) -> tuple[list[float] | None, str | None]:
        """The tool point at xyz with the gripper turned exactly as in the pose ref (lifting off from rest, where
        it lies on its side: no turning the wrist near the table)."""
        import numpy as np
        from elrobot_ik.kinematics.model import TCP_FRAME
        from elrobot_ik.kinematics.transforms import make_transform, rotation_angle, urdf_to_world, world_to_urdf
        self.svc.model.set_angles(list(ref))
        R = urdf_to_world(self.svc.model.frame_urdf("tcp"))[:3, :3]
        T_urdf = world_to_urdf(np.asarray(make_transform(R, xyz), dtype=float))
        model = self.svc.model

        def add_tasks(solver):
            solver.add_frame_task(TCP_FRAME, T_urdf).configure("tcp_frame", "soft", 1.0, 1.0)

        def errors():
            T = model.frame_urdf(TCP_FRAME)
            return float(np.linalg.norm(T[:3, 3] - T_urdf[:3, 3])), rotation_angle(T[:3, :3].T @ T_urdf[:3, :3])
        # one local solve from the seed only: the solver's restarts can land on another arrangement of the joints
        # with the same gripper turn (the wrist swings ~135 deg on the way)
        res = self.svc.solver._solve_from(add_tasks, errors, list(seed[:7]) + [seed[7]], seed[7])
        if not res.reachable:
            return None, f"out of reach ({res.position_error * 1000:.0f} mm off)"
        angles = [float(a) for a in res.angles]
        angles[7] = seed[7]
        if not self.svc._collision_free(list(angles)):
            return None, "collides"
        return angles, self.segment_problem(list(seed), angles)

    def points_down(self, angles: list[float]) -> bool:
        """The gripper within ~25 deg of pointing straight down: solve_tcp's down is rpy(-90 deg, 0, yaw), so the
        tool frame's y axis points down (its z axis is horizontal there). Checking z (until Sun 6 Dec 07:45) called
        every pose sideways: each route from a pick rose as if from rest, and the hand-over failed from 21 cm out."""
        from elrobot_ik.kinematics.transforms import urdf_to_world
        self.svc.model.set_angles(list(angles))
        R = urdf_to_world(self.svc.model.frame_urdf("tcp"))[:3, :3]
        return -R[2, 1] > math.cos(math.radians(25))

    def jaw_yaw(self, angles: list[float]) -> float:
        """solve_tcp's jaw_yaw for these angles (the tool frame's x axis in the table plane)."""
        from elrobot_ik.kinematics.transforms import urdf_to_world
        self.svc.model.set_angles(list(angles))
        R = urdf_to_world(self.svc.model.frame_urdf("tcp"))[:3, :3]
        return math.atan2(R[1, 0], R[0, 0])

    def path_problem(self, target: list[float]) -> str | None:
        return self.segment_problem(self.current(), target)

    def segment_problem(self, start: list[float], target: list[float]) -> str | None:
        """Why the straight joint path start -> target is not allowed (limits, collisions), or None."""
        for i, (a, lim) in enumerate(zip(target, self.svc.mapper.limits)):
            if not lim.lower <= a - JOINT_OFFSET_RAD.get(i + 1, 0.0) <= lim.upper:
                return f"motor {i + 1} outside its limits"
        if self.svc.model.collisions(target).any:
            return "collides at the target"
        self_pairs, table_pairs = self.svc._check_path(start, target)
        if self_pairs or table_pairs:
            return f"collides on the way {self_pairs + table_pairs}"
        return None

    async def fresh(self) -> None:
        """Wait (at most 2 s) until Station's motor state is FRESH_STATE_S fresh again."""
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            age = self.client.frame_age_ms()
            if age is not None and age <= FRESH_STATE_S * 1000:
                return
            await asyncio.sleep(0.02)

    async def _wait_still(self) -> None:
        """Hold until no arm motor moves more than the settle jitter for STILL_S (at most STILL_MAX_S), so the
        next move starts from a still arm, not mid-sway."""
        from elrobot_ik.service import find_arm
        jitter = getattr(self.svc.settings, "settle_jitter_steps", 2)
        end = time.monotonic() + STILL_MAX_S
        last, since = None, time.monotonic()
        while time.monotonic() < end:
            arm = find_arm(self.client.buses(), self.serial)
            if arm is None:
                return
            now = arm.steps()[:len(ARM_MOTORS)]
            if last is None or any(abs(a - b) > jitter for a, b in zip(now, last) if a >= 0 and b >= 0):
                since = time.monotonic()
            elif time.monotonic() - since >= STILL_S:
                return
            last = now
            await asyncio.sleep(0.02)

    async def move(self, angles: dict[int, float], speed: int, accel: int = ACCEL, via: bool = False,
                   via_tol: int = VIA_TOL_STEPS, nudge: bool = True) -> str:
        bus = self._bus()
        self._goals = goals = {m: self.svc.mapper.angle_to_steps(m - 1, a, bus.motor(m))
                               for m, a in self._to_servo(angles).items()}
        if not via:
            import dataclasses
            keep = self.svc.settings
            if not nudge:       # the IK API re-sends a goal the servos stopped short of: small extra jerks
                self.svc.settings = dataclasses.replace(keep, max_nudges=0)
            try:
                async with self.svc._exclusive(self.serial) as ticket:
                    result = await self.svc._execute(bus, goals, speed, accel, ticket)
            finally:
                self.svc.settings = keep
            if result.status in ("reached", "stalled"):
                await self._wait_still()     # "reached" comes within 15 steps, often still swinging in
            return result.status
        # on the way: send the goal and return once close (VIA_TOL_STEPS) while still moving; no settle, no nudges
        from elrobot_ik.station.commands import drive_commands
        async with self.svc._exclusive(self.serial) as ticket:
            *setup, goal = self.synced_drive_commands(self.serial, goals, speed, accel)
            await self.svc._send(setup)
            await self.svc._send([goal])
        end = time.monotonic() + 8.0
        best, still_since = None, time.monotonic()
        while True:
            if self.svc._superseded(self.serial, ticket) or self._goals is not goals:
                return "unknown"
            age = self.client.frame_age_ms()
            if age is not None and age <= self.svc.settings.stale_after_ms:
                b = self.svc.resolve(self.serial)
                now = {m: b.motor(m).steps for m in goals}
                left = max(abs(now[m] - g) for m, g in goals.items())
                if left <= via_tol:
                    return "reached"
                # closing in counts, creeping doesn't: a motor pressed against the mat crept 8 s a waypoint
                if best is None or left < best - 3:
                    best, still_since = left, time.monotonic()
                elif time.monotonic() - still_since >= VIA_STUCK_S:
                    return "stalled"
            if time.monotonic() >= end:
                return "timeout"
            await asyncio.sleep(0.02)

    async def stream(self, angles: dict[int, float], speed: int, accel: int) -> None:
        """Send new goals and return at once (no waiting to arrive): the dance flows from one to the next.
        Takes a ticket like every move, so it supersedes the move in flight; hold() still stops it."""
        from elrobot_ik.station import registers as R
        from elrobot_ik.station.commands import drive_commands, sync_write
        async with self.svc._exclusive(self.serial):
            bus = self._bus()
            self._goals = {m: self.svc.mapper.angle_to_steps(m - 1, a, bus.motor(m)) for m, a in self._to_servo(angles).items()}
            *setup, goal = drive_commands(self.serial, self._goals, speed, accel)
            setup[1] = sync_write(self.serial, R.ADDR_GOAL_SPEED,      # one speed for all, m2/m3 at the old share
                                  [(m, max(1, round(min(speed, HEAVY_MAX_SPEED) if m in HEAVY_MOTORS else speed)).to_bytes(2, "little"))
                                   for m in self._goals])
            await self.svc._send(setup)
            await self.svc._send([goal])

    async def set_speed(self, speed: int) -> None:
        """Change the speed of the move in flight (servos take it on the next goal write)."""
        from elrobot_ik.station import registers as R
        from elrobot_ik.station.commands import goal_command, sync_write
        if self._goals:
            shares = getattr(self, "_shares", {})
            await self.client.send_commands([
                sync_write(self.serial, R.ADDR_GOAL_SPEED,
                           [(m, v.to_bytes(2, "little")) for m, v in
                            (synced_speeds(speed, {m: shares.get(m, 1.0) for m in self._goals}) if SYNC_SPEEDS
                             else plain_speeds(speed, self._goals)).items()]),
                goal_command(self.serial, self._goals)])

    async def set_torque(self, motor: int, limit: int) -> None:
        """One motor's torque limit (reg 0x30, RAM, 0-1000; back to the EEPROM value on power-up)."""
        from elrobot_ik.station.commands import sync_write
        await self.client.send_commands([sync_write(self.serial, 0x30, [(motor, int(limit).to_bytes(2, "little"))])])

    async def set_jaw_torque(self, limit: int) -> None:
        """Motor 8's torque limit (reg 0x30, RAM, 0-1000): how hard the jaws can ever squeeze."""
        from elrobot_ik.station.commands import sync_write
        await self.client.send_commands([sync_write(self.serial, 0x30, [(8, int(limit).to_bytes(2, "little"))])])

    async def hold(self) -> None:
        """Freeze every motor, jaws included, where it is now; supersedes the move in flight. Torque stays on."""
        from elrobot_ik.station.commands import goal_command
        async with self.svc._exclusive(self.serial):
            bus = self._bus()
            here = {m: bus.motor(m).steps for m in (*ARM_MOTORS, 8)}  # jaws too: freeze, don't drop
            await self.client.send_commands([goal_command(self.serial, here)])
        self._goals = {}


class FakeMover:
    """Stands in for the arm: tests and --fake-arm dry runs."""
    thin_routes = False    # its tool point is linear in the angles: every line would merge into one move
    lift_home = False      # the tests' home is the taught pose itself
    def __init__(self, move_time_s: float = 0.5, verbose: bool = False):
        self.angles = [0.0] * 8
        self.move_time_s, self.verbose = move_time_s, verbose
        self.log: list[tuple] = []
        self._held = asyncio.Event()
        # what each full close of the jaws meets: "tool" (stops at 0.25 open, "stalled") or "nothing"
        self.closes: list[str] = []

    def current(self) -> list[float]:
        return list(self.angles)

    def points(self) -> list[list[float]] | None:
        """Like the real arm when the IK package is installed (for trying the status screen), else None."""
        if not hasattr(self, "_model"):
            try:
                from elrobot_ik.kinematics.model import ElrobotModel
                self._model = ElrobotModel()
            except Exception:
                self._model = None
        return skeleton_points(self._model, self.current()) if self._model else None

    def tcp(self, angles: list[float] | None = None) -> list[float]:
        return list((angles if angles is not None else self.angles)[:3])   # solve_tcp's fake angles encode it

    def solve_high(self, xyz, jaw_yaw: float, seed: list[float], max_swing: float | None = None):
        return self.solve_tcp(xyz, jaw_yaw, seed)

    def solve_tilted(self, xyz, jaw_yaw: float, tilt: float, seed: list[float]):
        return None, "out of reach"       # tests: no far picks

    def solve_like(self, xyz, ref: list[float], seed: list[float]):
        self.log.append(("solve_like", tuple(round(v, 4) for v in xyz)))
        return self.solve_tcp(xyz, ref[3], seed)

    def points_down(self, angles: list[float]) -> bool:
        return not getattr(self, "sideways", False)    # tests set it to model a gripper lying on its side

    def gripper_angle(self, fraction: float) -> float:
        return fraction * 2.2

    def gripper_fraction(self) -> float:
        return self.angles[7] / 2.2

    def fraction_of(self, angle: float) -> float:
        return angle / 2.2

    def joint_range(self, motor: int) -> tuple[float, float]:
        return -2.0, 2.0

    def solve_tcp(self, xyz, jaw_yaw: float, seed: list[float]):
        """Pretend IK: reaches 0.22 m from the base; the angles just encode the target (for tests)."""
        self.log.append(("solve", tuple(round(v, 4) for v in xyz), round(jaw_yaw, 3)))
        if math.hypot(xyz[0], xyz[1]) > 0.22:
            return None, "out of reach"
        return [xyz[0], xyz[1], xyz[2], jaw_yaw, 0.0, 0.0, 0.0, seed[7]], None

    def path_problem(self, target: list[float]) -> str | None:
        return None

    def segment_problem(self, start: list[float], target: list[float]) -> str | None:
        return None

    async def stream(self, angles: dict[int, float], speed: int, accel: int) -> None:
        self.log.append(("stream", dict(angles), speed))
        if self.verbose:
            print(f"  [fake arm] stream {sorted(angles)} at speed {speed}")
        for m, a in angles.items():
            self.angles[m - 1] = a

    async def move(self, angles: dict[int, float], speed: int, accel: int = ACCEL, via: bool = False,
                   via_tol: int = VIA_TOL_STEPS, nudge: bool = True) -> str:
        self.log.append(("move", dict(angles), speed))
        if self.verbose:
            print(f"  [fake arm] move {sorted(angles)} at speed {speed}")
        self._held.clear()
        try:
            await asyncio.wait_for(self._held.wait(), self.move_time_s)
            if set(angles) == {8} and angles[8] < self.angles[7]:
                self.holding = True   # a close stopped on contact (piezo): the jaws are on the tool
            return "unknown"  # superseded by hold()
        except asyncio.TimeoutError:
            was = self.angles[7]
            if set(angles) == {8} and getattr(self, "holding", False) and angles[8] < was:
                return "stalled"                              # the tool in the jaws stops a squeeze
            for m, a in angles.items():
                self.angles[m - 1] = a
            if set(angles) == {8} and angles[8] < self.gripper_angle(GRIP_EMPTY_BELOW):  # a full close
                if (self.closes.pop(0) if self.closes else "tool") == "tool":
                    self.angles[7] = self.gripper_angle(0.25)
                    self.holding = True
                    return "stalled"
                self.holding = False
            elif set(angles) == {8} and angles[8] > was + self.gripper_angle(0.05):
                self.holding = False                          # opened well past easing off: let go
            return "reached"

    async def set_speed(self, speed: int) -> None:
        self.log.append(("speed", speed))

    async def set_torque(self, motor: int, limit: int) -> None:
        self.log.append(("torque", motor, limit))

    async def set_jaw_torque(self, limit: int) -> None:
        self.log.append(("jaw_torque", limit))

    async def hold(self) -> None:
        self.log.append(("hold",))
        if self.verbose:
            print("  [fake arm] HOLD")
        self._held.set()


POSE_KINDS = ("pose", "slow_pose", "approach", "dance_pose", "dance_climb")


def _dist_to_segment(x, s, e) -> float:
    d = [e[i] - s[i] for i in range(3)]
    n = sum(v * v for v in d)
    t = 0.0 if n < 1e-12 else max(0.0, min(1.0, sum((x[i] - s[i]) * d[i] for i in range(3)) / n))
    return math.dist(x, [s[i] + t * d[i] for i in range(3)])


def _line(top: float, bottom: float) -> list[float]:
    """Heights from top down to bottom (both in), evenly, at most LINE_STEP_M apart."""
    if top - bottom < 1e-6:
        return [top]
    n = math.ceil((top - bottom) / LINE_STEP_M - 1e-9)
    return [top - (top - bottom) * i / n for i in range(n + 1)]


def load_jaw_torques(path: Path = LIMITS_FILE) -> dict[str, int]:
    """Per tool jaw torque limit (0-1000) from B's limits.json "torque_pct", for the tools that set it."""
    try:
        tools = json.loads(path.read_text()).get("tools", {})
        return {n: int(float(c["torque_pct"]) * 10) for n, c in tools.items()
                if isinstance(c, dict) and isinstance(c.get("torque_pct"), (int, float))}
    except Exception:
        return {}


def load_delicate_tools(path: Path = LIMITS_FILE) -> set[str]:
    """Tools B marked "stop_on_contact" in gripper/limits.json (the piezo stops their close)."""
    try:
        tools = json.loads(path.read_text()).get("tools", {})
    except (OSError, ValueError):
        return set()
    return {name for name, t in tools.items() if isinstance(t, dict) and t.get("stop_on_contact")}


def load_poses(path: Path = POSES_FILE) -> dict[str, list[float]]:
    data = json.loads(path.read_text())
    if data.get("arm_id") not in (None, ARM_ID):
        raise SystemExit(f"{path.name} was recorded for arm {data['arm_id']}, not {ARM_ID}")
    return {name: [float(a) for a in p["joints_rad"]] for name, p in data["poses"].items()}


class ArmNode:
    def __init__(self, mover, poses: dict[str, list[float]], publish, clock=time.monotonic, allow_goto: bool = False,
                 base: dict | None = None, drop_spot: dict | None = None, delicate_tools: set[str] | None = None,
                 use_piezo: bool = USE_PIEZO):
        self.mover, self.poses, self.publish, self.clock = mover, poses, publish, clock
        self.taught = set(poses)    # poses.json names; planned waypoints are added to self.poses later
        # rest/upright were recorded with the jaws at 0.012, well past where they meet (~0.18): every home
        # squeezed them together until the servo's overload protection cut its torque (Sun 6 Dec 06:17)
        for k, a in list(poses.items()):
            if len(a) > 7 and hasattr(mover, "fraction_of") and mover.fraction_of(a[7]) < GRIP_CLOSED_DEFAULT:
                poses[k] = [*a[:7], mover.gripper_angle(GRIP_CLOSED_DEFAULT), *a[8:]]
        self.base = base            # common/arm_base.json (A7): needed by pick_at
        self.drop_spot = drop_spot  # common/drop_spot.json: where place_in_holder puts a tool down
        self.allow_goto = allow_goto  # bench testing only: {"action": "goto", "pose": name}
        self.dance_tempo = 1.0        # beat length multiplier (tests make it tiny)
        self.gate = SafetyGate()
        self.busy = False
        self.action: str | None = None
        self.result: str | None = None
        self.reason: str | None = None  # for the log; not part of arm/status
        self._task: asyncio.Task | None = None
        self.delicate_tools = set(delicate_tools or ())
        self.jaw_torques = load_jaw_torques()   # per tool, from B's limits.json "torque_pct" (none set yet)
        self.pick_tool: str | None = None
        self.pick_dist: float | None = None     # pick_at: the spot's distance from the base axis (m)
        self.m2_torque: int | None = None       # what motor 2's torque limit was last set to (None: not yet)
        self.jaw_torque: int | None = None      # what motor 8's torque limit was last set to (None: not yet)
        self.use_piezo = use_piezo
        self.delicate = False                 # the pick in progress is a delicate tool
        self.lines: dict[str, tuple[list[str], list[str]]] = {}   # _pick/_place: waypoint names (high part, slow part)
        self.line_top: dict[str, float] = {}
        self.piezo_seen_at: float | None = None
        self.arm_tool: str | None = None      # the two-armed tool _find_arm looks for (its length)
        self.aim_one_arm = False              # aim at the tool strip nearest the jaws' middle (one handle)
        self.timing: list[str] = []           # per action: seconds per step, printed at the end
        self.hold_ref: int | None = None      # gripper/aim near_px right after the jaws closed on a tool
        self.aim: dict | None = None          # newest gripper/aim and when it came
        self.aim_at: float | None = None
        self.line_at: dict[str, tuple[float, float, float, float, float]] = {}   # name: (x, y, z_low, rise, yaw)
        self.line_tilt: dict[str, float] = {}   # name: the gripper's tilt down that line (0 = straight down)
        self.piezo_contact_at: float | None = None

    # ---- messages in ----
    def on_message(self, topic: str, payload: bytes) -> None:
        try:
            msg = json.loads(payload)
        except ValueError:
            msg = {}
        if topic == "safety/state":
            self.gate.update(msg if isinstance(msg, dict) else {}, self.clock())
        elif topic == "arm/cmd" and isinstance(msg, dict):
            self.handle_cmd(msg)
        elif topic == "gripper/aim" and isinstance(msg, dict):
            self.aim, self.aim_at = msg, self.clock()
        elif topic == "gripper/piezo" and isinstance(msg, dict):
            now = self.clock()
            self.piezo_seen_at = now
            if msg.get("contact") or msg.get("touch") or msg.get("press"):
                self.piezo_contact_at = now

    def piezo_alive(self) -> bool:
        return self.piezo_seen_at is not None and self.clock() - self.piezo_seen_at < PIEZO_MAX_AGE_S

    def handle_cmd(self, cmd: dict) -> None:
        action = cmd.get("action")
        if self.busy:
            print(f"busy with {self.action}: ignoring {action}")
            return
        self.busy, self.action, self.result, self.reason = True, action, None, None
        self._task = asyncio.get_running_loop().create_task(self._run(cmd))

    # ---- status out ----
    def status(self) -> dict:
        return {"busy": self.busy, "action": self.action, "result": self.result, "ts": time.time()}

    async def status_loop(self) -> None:
        while True:
            self.publish("arm/status", self.status())
            self.publish_joints()
            await asyncio.sleep(0.1)

    def publish_joints(self) -> None:
        """arm/joints for the status screen's 3D arm. Display only: nothing reads it to decide a move."""
        try:
            pts = self.mover.points() if hasattr(self.mover, "points") else None
        except Exception:  # Station link down, arm not calibrated...: skip, arm/status still goes out
            return
        if pts:
            self.publish("arm/joints", {"points": pts, "ts": time.time()})

    # ---- actions ----
    def _plan(self, cmd: dict) -> list[tuple[str, object]]:
        """The action as steps: ("pose", name) moves the arm, ("grip", fraction) the jaws."""
        action, tool = cmd.get("action"), cmd.get("tool")
        if action == "home":
            return self._home_steps()
        if action == "upright":
            return self._upright_steps()              # straight up and stays there (until home or another action)
        if action == "jaw_open":
            return [("grip", GRIP_OPEN)]
        if action == "jaw_close":
            return [("grip", JAW_CLOSE_TO)]
        if action == "wrist_spin":
            return self._spin_steps()
        if action == "go_handover" and cmd.get("release"):
            # the hand-over's last part: a hand is under the tool, open the jaws. Only where the arm already holds
            # it out (the supervisor lets hands near the arm during go_handover; nothing else moves)
            if not self._near("handover", RELEASE_TOLERANCE_RAD):
                raise StopMove("release: not at the hand-over spot")
            return [("grip", GRIP_OPEN)]
        if action == "go_handover":
            # up to CLEAR_Z_M where it is, across that high towards the hand-over spot, then to it
            if self._near("handover"):
                return [("pose", "handover")]
            hx, hy, _ = self.mover.tcp(self.poses["handover"])
            route, _ = self._high_route((hx, hy), tag="_xh", reach_only=True)
            return route + [("pose", "handover")]
        if action == "pick_from_holder":
            return [("grip", GRIP_OPEN), ("pose", f"above_{tool}"), ("pose", f"in_{tool}"),
                    ("grip", GRIP_CLOSED_DEFAULT), ("pose", f"above_{tool}")]
        if action == "pick_at":
            return self._pick_steps(cmd)
        if action == "hover_at":
            # pick_at's way in, stopping above the tool with the jaws open (to look at it with the gripper camera)
            return self._pick_steps(cmd, hover=True)
        if action == "place_in_holder":
            return self._place_steps()
        if action == "dance":
            if "upright" not in self.poses:
                return [("pose", "upright")]          # fails at once: not taught
            home = "home" if "home" in self.poses else "rest"
            if not (self._at_home(home) or self._at_home("upright")):   # upright: high and clear of the mat
                raise StopMove("the dance starts only from home or upright")   # A15 rule (+ upright, Sun 6 Dec 09:00:
                                                                    # a dance after the Upright button was refused)
            base = list(self.poses["upright"])
            base[0] = DANCE_BASE_TURN                 # straight up, facing forward: turns sweep nothing
            self.poses["_dance_up"] = base
            steps: list[tuple[str, object]] = []
            if not self._near("_dance_up"):
                # straight up where it is first (home is next to the mat; like upright, Sun 6 Dec 08:17), then climb
                steps, start = self._rise()
                z0 = self.mover.tcp(start)[2]
                if self._lowest_on(start, base) < min(z0, TIP_FLOOR_M) - 0.002 or self.mover.segment_problem(start, base):
                    raise StopMove("dance: no way up from here that keeps the jaws off the mat")
                steps.append(("dance_climb", "_dance_up"))
            steps += [("dance_flow", None), ("dance_pose", "_dance_up"),       # the groove, then settle
                      ("jaw", self.mover.current()[7])] + self._home_steps()   # jaws back as they were
            return steps
        if action == "goto" and self.allow_goto:
            return [("pose", str(cmd.get("pose")))]
        raise StopMove(f"action {action!r} not implemented yet")

    # ---- pick_at (A11, A13) and put down at the drop spot (A12) ----
    def _high_route(self, to_xy: tuple[float, float], start: list[float] | None = None, tag: str = "_x",
                    reach_only: bool = False) -> tuple[list[tuple[str, object]], list[float]]:
        """Straight up where the tool point is to the highest CLEAR_Z_M that solves the whole way, then across at
        that height (waypoints CROSS_STEP_M apart, the gripper tilting where it must) to above to_xy. Nothing held
        or hanging from the jaws sweeps low over the mat. reach_only: to_xy may be out of reach (the hand-over,
        ~35 cm out): stop as far across as solves. The steps and the angles they end at; StopMove if none works."""
        now = list(start) if start is not None else self.mover.current()
        x, y, z = self.mover.tcp(now)
        yaw = self._wrist_yaw(now)
        dx, dy = to_xy[0] - x, to_xy[1] - y
        n = max(1, math.ceil(math.hypot(dx, dy) / CROSS_STEP_M - 1e-9))
        problems = []
        sideways = not self.mover.points_down(now)
        for top in CLEAR_Z_M:
            ups = [(x, y, h) for h in list(reversed(_line(top, z)))[1:]] if z < top - 1e-6 else []
            if sideways and z < TURN_Z_M - 1e-6 and not any(abs(p[2] - TURN_Z_M) < 1e-6 for p in ups):
                ups = sorted(ups + [(x, y, TURN_Z_M)], key=lambda p: p[2])
            across = [(x + dx * i / n, y + dy * i / n, top) for i in range(1, n + 1)]
            poses, seed, why = [], now, None
            for k, p in enumerate(ups + across):
                if sideways and p in ups and p[2] <= TURN_Z_M + 1e-6:
                    angles, why = self.mover.solve_like(p, now, seed)      # up as it lies, no turning yet
                else:
                    first_turn = sideways and not poses        # from upright/hand-over the first one turns the wrist
                    # the jaws turn with the base on the way across (the wrist stays as it is): keeping them pointing
                    # one way over the mat twisted the wrist into its limit when the base turned ~100 deg
                    turn = wrap_pi(math.atan2(p[1], p[0]) - math.atan2(y, x)) if math.hypot(x, y) > 0.03 else 0.0
                    angles, why = self.mover.solve_high(p, wrap_pi(yaw + turn), seed,
                                                        None if first_turn else MAX_SWING_RAD)
                    if first_turn and p not in ups and angles is not None and why is None \
                            and self._lowest_on(now, angles) < min(z, top) - 0.03:
                        angles, why = None, "the first move across dips"
                    if first_turn and p not in ups and (angles is None or why is not None) and p != across[-1]:
                        # upright stands above the base, where the gripper can't point down: skip ahead (Sun 6 Dec)
                        why = None
                        continue
                if angles is None or why is not None:
                    break
                poses.append(angles)
                seed = angles
            if why is not None and not (reach_only and len(poses) > len(ups)):
                problems.append(f"{top * 1000:.0f} mm: {why}")
                continue
            names = [f"{tag}{i}" for i in range(len(poses))]
            self.poses.update(zip(names, poses))
            return [("pose", nm) for nm in names], (list(poses[-1]) if poses else now)
        raise StopMove("can't cross over the mat high enough: " + "; ".join(problems))

    def _upright_steps(self) -> list[tuple[str, object]]:
        """To straight up: from low (below SAFE_Z_M) straight up where it is first (_rise), then one move, if
        from there it doesn't go lower. Sun 6 Dec 08:17: the one move from home pushed the jaws 14 mm down into
        the mat, though on the model's straight joint path they never go lower than at home; the real motors
        stray from that path a little, and near the mat a little is enough."""
        if "upright" not in self.poses or self._near("upright"):
            return [("pose", "upright")]              # (not taught: fails at once, as before)
        steps, start = self._rise()                   # nothing when already high
        goal = self.poses["upright"]
        z0 = self.mover.tcp(start)[2]
        if self._lowest_on(start, goal) < min(z0, TIP_FLOOR_M) - 0.002 or self.mover.segment_problem(start, goal):
            raise StopMove("upright: no way up from here that keeps the jaws off the mat")
        return steps + [("pose", "upright")]

    def _rise(self) -> tuple[list[tuple[str, object]], list[float]]:
        """If the tool point is lower than SAFE_Z_M: straight up where it is (waypoints <= LINE_STEP_M apart,
        gripper pointing down) to the highest of LIFT_Z_M that solves. The steps, and the angles the arm will
        start from after them. Nothing then sweeps low over the mat."""
        now = self.mover.current()
        x, y, z = self.mover.tcp(now)
        if z >= SAFE_Z_M:
            return [], now
        problems = []
        for top in LIFT_Z_M:
            seed, poses, why = now, [], None
            for h in list(reversed(_line(top, z)))[1:]:      # from here up
                angles, why = self.mover.solve_tcp((x, y, h), self._wrist_yaw(now), seed)
                if angles is not None and why is None:
                    why = swing_problem(seed, angles, MAX_SWING_RAD)
                if angles is None or why is not None:
                    break
                poses.append(angles)
                seed = angles
            else:
                names = [f"_rise{i}" for i in range(len(poses))]
                self.poses.update(zip(names, poses))
                return [("pose", n) for n in names], list(poses[-1])
            problems.append(f"{top * 1000:.0f} mm: {why}")
        raise StopMove("can't rise straight up from here: " + "; ".join(problems))

    def _wrist_yaw(self, angles: list[float]) -> float:
        """The jaw direction (arm frame, rad) of a gripper-down pose, so the rise doesn't twist the wrist."""
        if hasattr(self.mover, "jaw_yaw"):
            return self.mover.jaw_yaw(angles)
        return 0.0

    def _solve_down(self, name: str, xy: tuple[float, float], z_low: float,
                    yaws: list[float], start: list[float], rises=APPROACH_M) -> None:
        """Solve the way down (gripper pointing down) into self.poses before anything moves: <name>_high as
        high above the spot as the arm reaches (TRANSIT_Z_M), waypoints every LINE_STEP_M straight down to
        <name>_above (APPROACH_M over the grip), more to <name>_down. self.lines[name] = (high part, slow part).
        Tries each approach height (highest first), jaw direction and crossing height. StopMove if none works."""
        dist = math.hypot(*xy)
        if dist > MAX_REACH_M:
            raise StopMove(f"{dist * 100:.0f} cm from the arm base: out of reach (about {MAX_REACH_M * 100:.0f} cm)")
        problems = []
        # the jaws are symmetric (yaw and yaw + 180 deg grip alike): try first the one nearer the jaws' direction
        # now, so the wrist turns at most ~90 deg on the way down (it took the one nearer 0 until Sun 6 Dec 08:00
        # and swung motor 7 up to 240 deg in one move)
        now_yaw = self._wrist_yaw(start)
        yaws = sorted(yaws, key=lambda y: abs(wrap_pi(y - now_yaw)))
        # straight down first (every pick until Sun 6 Dec 10:20 went this way); only if that fails, tilted
        for tilt in (0.0,) + tuple(s * t for t in FAR_TILTS_RAD for s in (1.0, -1.0)):
          for rise in rises:
            above_z = z_low + rise
            if above_z < FLOOR_Z_M - 1e-9:      # never wait lower than this over the mat
                continue
            for yaw in yaws:
                for top in [t for t in TRANSIT_Z_M if t > above_z + 1e-6] + [above_z]:
                    heights = _line(top, above_z) + _line(above_z, z_low)[1:]
                    poses, seed, why = [], start, None
                    for z in heights:
                        if tilt:
                            angles, why = self.mover.solve_tilted((xy[0], xy[1], z), yaw, tilt, seed)
                        else:
                            angles, why = self.mover.solve_tcp((xy[0], xy[1], z), yaw, seed)
                        if angles is not None and why is None and poses:      # the first one may turn the wrist
                            why = swing_problem(seed, angles, MAX_SWING_RAD)
                        if angles is None or why is not None:
                            break
                        poses.append(angles)
                        seed = angles
                    if len(poses) == len(heights):
                        n_high = len(_line(top, above_z))
                        names = [f"{name}_high"] + [f"{name}_line{i}" for i in range(1, n_high - 1)] + [f"{name}_above"]
                        names = names[-n_high:]          # no crossing above: _high is _above itself
                        names += [f"{name}_line{i}" for i in range(n_high, len(heights) - 1)] + [f"{name}_down"]
                        self.poses.update(zip(names, poses))
                        self.lines[name] = (names[:n_high], names[n_high:])
                        self.line_top[name] = top
                        self.line_at[name] = (xy[0], xy[1], z_low, rise, yaw)
                        self.line_tilt[name] = tilt
                        return
                    problems.append(f"{z * 1000:.0f} mm up (from {top * 1000:.0f}), jaws {math.degrees(yaw):.0f} deg"
                                    + (f", tilt {math.degrees(tilt):.0f} deg" if tilt else "") + f": {why}")
        raise StopMove(f"can't reach ({xy[0] * 1000:.0f}, {xy[1] * 1000:.0f}) mm: " + "; ".join(problems[:6]))

    def _down_steps(self, name: str) -> list[tuple[str, object]]:
        high, low = self.lines[name]
        return [("pose", n) for n in high] + [("approach", n) for n in low]

    def _up_steps(self, name: str) -> list[tuple[str, object]]:
        high, low = self.lines[name]
        return [("pose", n) for n in reversed(high + low[:-1])]

    def _pick_steps(self, cmd: dict, hover: bool = False) -> list[tuple[str, object]]:
        """pick_at: up, jaws open, across high, straight down, close (one retry), straight back up.
        hover: stop at _pick_above with the jaws open."""
        if self.base is None:
            raise StopMove("common/arm_base.json not measured yet (A7)")
        try:
            x, y, z, yaw = (float(cmd[k]) for k in ("x_mm", "y_mm", "z_mm", "yaw_deg"))
        except (KeyError, TypeError, ValueError):
            raise StopMove("pick_at needs x_mm, y_mm, z_mm and yaw_deg")
        xa, ya, za = mat_to_arm(x, y, z, self.base)
        self.pick_dist = math.hypot(xa, ya)
        self.line_tilt.pop("_pick", None)     # a fail before the line is solved logs no tilt from the last pick
        grip_z = min(max(za - GRIP_BELOW_TOP_M, MIN_GRIP_Z_M), MAX_GRIP_Z_M)
        route, start = self._high_route((xa, ya), tag="_xp")
        self._solve_down("_pick", (xa, ya), grip_z, jaw_yaws(yaw, self.base), start)
        self.delicate = bool(cmd.get("delicate")) or cmd.get("tool") in self.delicate_tools
        self.pick_tool = cmd.get("tool")
        high, low = self.lines["_pick"]
        print(f"  pick_at mat ({x:.0f}, {y:.0f}) mm, yaw {yaw:.0f} deg -> arm ({xa * 1000:.0f}, {ya * 1000:.0f}) mm, "
              f"grip at z {grip_z * 1000:.0f} mm, jaws {math.degrees(self.line_at['_pick'][4]):.0f} deg, "
              f"straight down from {self.line_top['_pick'] * 1000:.0f} mm ({len(high + low)} waypoints)", flush=True)
        steps = route + [("grip", GRIP_OPEN)] + [("pose", n) for n in high]
        self.aim_one_arm = False
        tilt = self.line_tilt.get("_pick", 0.0)
        if tilt:     # the gripper camera looks askew: aiming by it would move the jaws the wrong way
            print(f"  far pick: gripper tilted {math.degrees(tilt):.0f} deg, no gripper-camera aim: going down where vision said", flush=True)
        if cmd.get("aim", True) and not tilt:   # hover_at "aim": false = stop where asked (measuring the arm itself)
            if cmd.get("tool") in TWO_ARMED:
                self.arm_tool = cmd.get("tool")
                steps.append(("find_arm", "_pick"))
            steps.append(("aim", "_pick"))
        if hover:
            return steps
        return steps + [("descend", "_pick"), ("close", "_pick"), ("ascend", "_pick"), ("held", "_pick")]

    def _place_steps(self) -> list[tuple[str, object]]:
        """place_in_holder (no holders): put the tool held down at the drop spot, then home."""
        if self.drop_spot is None:
            raise StopMove("common/drop_spot.json not measured yet")
        if self.base is None:
            raise StopMove("common/arm_base.json not measured yet (A7)")
        xa, ya, _ = mat_to_arm(self.drop_spot["x_mm"], self.drop_spot["y_mm"], 0.0, self.base)
        route, start = self._high_route((xa, ya), tag="_xd")
        self._solve_down("_place", (xa, ya), PLACE_Z_M, [0.0, math.pi / 2, -math.pi / 2], start)
        steps = route + self._down_steps("_place") + [("grip", GRIP_OPEN)] + self._up_steps("_place")
        return steps + self._home_steps(after=self.poses[self._up_steps("_place")[-1][1]])

    def _spin_steps(self) -> list[tuple[str, object]]:
        """The wrist turn (motor 7) to one end of its range, to the other, and back. From home the jaws rest
        on the table, so it lifts to upright first (and stays there)."""
        home = "home" if "home" in self.poses else "rest"
        steps: list[tuple[str, object]] = []
        start = self.mover.current()
        if "upright" in self.poses and self._near(home):
            steps.append(("pose", "upright"))
            start = list(self.poses["upright"])
        low, high = self.mover.joint_range(7)
        for name, angle in (("_spin_a", low + SPIN_MARGIN_RAD), ("_spin_b", high - SPIN_MARGIN_RAD),
                            ("_spin_back", start[6])):
            pose = list(start)
            pose[6] = angle
            self.poses[name] = pose
            steps.append(("pose", name))
        return steps

    def _home_steps(self, after: list[float] | None = None) -> list[tuple[str, object]]:
        """Up to CLEAR_Z_M where it is, across that high to above the home spot (beside the arm, off the mat),
        turn the wrist up there, then straight down as the arm lies at home. Already at home: just the slow last
        bit. after: the angles the moves planned before this end at (the put-down). If no high way solves: rise
        where it is, then over to the top of that same line; failing that through upright."""
        home = "home" if "home" in self.poses else "rest"
        home = self._lifted(home)
        if self._near(home) and after is None:
            return [("slow_pose", home)]
        hx, hy, _ = self.mover.tcp(self.poses[home])
        try:
            route, end = self._high_route((hx, hy), start=after, tag="_xr")
            down = self._home_line(home, self.mover.tcp(end)[2], end)
            return route + down + [("slow_pose", home)]
        except StopMove as e:
            print(f"  home: {e}: the lower way", flush=True)
        try:
            route, start = ([], list(after)) if after is not None else self._rise()
        except StopMove as e:
            # lying where nothing solves (on its side at the mat's far edge after the jaws touched down, Sun 6 Dec
            # 06:22): straight to upright in joint space, if that way only lifts the jaws, then down the old way
            if "upright" in self.poses and self._lifts_to("upright"):
                print(f"  home: {e}: straight up to upright instead", flush=True)
                return [("pose", "upright"), ("slow_pose", home)]
            raise
        try:
            return route + self._home_line(home, LIFT_Z_M[0], start) + [("slow_pose", home)]
        except StopMove as e:
            print(f"  home: {e}: through upright", flush=True)
        return route + ([("pose", "upright")] if "upright" in self.poses else []) + [("slow_pose", home)]

    def _lifted(self, home: str) -> str:
        """HOME_LIFT_M above the taught home, turned the same way ("_home_up"), if it solves; else home itself."""
        if not getattr(self.mover, "lift_home", True):
            return home
        hx, hy, hz = self.mover.tcp(self.poses[home])
        angles, why = self.mover.solve_like((hx, hy, hz + HOME_LIFT_M), self.poses[home], self.poses[home])
        if angles is None or why is not None:
            print(f"  home: can't stop {HOME_LIFT_M * 1000:.0f} mm above {home} ({why}): all the way down", flush=True)
            return home
        angles[7] = self.poses[home][7]
        self.poses["_home_up"] = angles
        return "_home_up"

    def _home_line(self, home: str, top: float, start: list[float]) -> list[tuple[str, object]]:
        """Straight down onto home as the arm lies there, from as near top as solves (waypoints LINE_STEP_M apart,
        solved from home upwards so they end in the taught arrangement): the wrist turns up high, in the one move
        from start to the line's top, never near the table (Sun 6 Dec 06:35 the jaws touched the mat turning low).
        StopMove if that first move would dip the jaw tips below FLOOR_Z_M or hit something."""
        hx, hy, hz = self.mover.tcp(self.poses[home])
        seed, ups = self.poses[home], []
        for h in list(reversed(_line(max(top, hz), hz)))[1:]:        # from home up, as the arm lies there
            angles, why = self.mover.solve_like((hx, hy, h), self.poses[home], seed)
            if angles is not None and why is None:
                why = swing_problem(seed, angles, MAX_SWING_RAD)
            if angles is None or why is not None:
                break                            # as high as it solves
            angles[7] = self.poses[home][7]
            ups.append(angles)
            seed = angles
        first = ups[-1] if ups else self.poses[home]
        floor = min(self.mover.tcp(start)[2], FLOOR_Z_M) - 0.002
        if self._lowest_on(start, first) < floor:
            raise StopMove(f"the way over to home dips below {floor * 1000:.0f} mm")
        why = self.mover.segment_problem(list(start), list(first))
        if why is not None:
            raise StopMove(f"the way over to home: {why}")
        if ups and swing_problem(start, ups[-1], math.radians(2)) is None:
            ups.pop()                            # already there (the way across ended right at its top)
        down = []
        for i, angles in enumerate(reversed(ups)):              # then down that line, slowly near the table
            self.poses[f"_xrd{i}"] = angles
            z = self.mover.tcp(angles)[2]
            down.append(("pose" if z > TURN_Z_M + 1e-6 else "slow_pose", f"_xrd{i}"))
        return down

    def _lowest_on(self, a: list[float], b: list[float], n: int = 40) -> float:
        """The lowest the tool point goes on the straight joint path a -> b (what a synced move follows)."""
        return min(self.mover.tcp([p + (q - p) * t / n for p, q in zip(a, b)])[2] for t in range(n + 1))

    def _lifts_to(self, name: str) -> bool:
        """The straight joint path from here to the pose never takes the jaw tips lower than they are, and is clear."""
        now, goal = self.mover.current(), self.poses[name]
        start = self.mover.tcp(now)[2]
        for t in range(1, 21):
            if self.mover.tcp([p + (q - p) * t / 20 for p, q in zip(now, goal)])[2] < min(start, TIP_FLOOR_M) - 0.002:
                return False
        return self.mover.segment_problem(now, goal) is None

    def _at_home(self, home: str) -> bool:
        """At home: the joints within HOME_TOLERANCE_RAD of it, or the jaw tips within HOME_NEAR_M of where they
        are there. Home stops HOME_LIFT_M above the taught pose, 6 deg off it on motors 3 and 4, and the wrist
        settles a few deg off that: by joints alone every dance after a home failed (Sun 6 Dec 08:39-08:41)."""
        if self._near(home):
            return True
        x, y, z = self.mover.tcp(self.mover.current())
        hx, hy, hz = self.mover.tcp(self.poses[home])
        if math.dist((x, y, z), (hx, hy, hz)) <= HOME_NEAR_M:
            return True
        # home ends HOME_LIFT_M above rest and settles higher still (jaws at z 35 mm after the 08:58 home)
        return home in ("home", "rest") and math.dist((x, y, z), (hx, hy, hz + HOME_LIFT_M)) <= HOME_NEAR_M

    def _near(self, name: str, tol_rad: float = HOME_TOLERANCE_RAD) -> bool:
        if name not in self.poses:
            return False
        now, goal = self.mover.current(), self.poses[name]
        return all(abs(now[m - 1] - goal[m - 1]) < tol_rad for m in ARM_MOTORS)

    async def _run(self, cmd: dict) -> None:
        try:
            self.delicate = False             # _pick_steps sets it for a delicate pick_at
            self.pick_dist = None
            self.moved = False                # a move went out for this command (a fail then holds the arm)
            self.timing = []
            planned_from = time.monotonic()
            # the arm is still while it plans: plan from one reading. The solves block the loop, so the motor
            # state goes stale part way (home from the mat failed on it, Sun 6 Dec 06:22)
            self.mover.planning_from = self.mover.current()
            try:
                steps = self._plan(cmd)
            finally:
                self.mover.planning_from = None
            self.timing.append(f"plan {time.monotonic() - planned_from:.1f}")
            missing = [n for kind, n in steps if kind in ("pose", "slow_pose", "approach", "dance_pose", "dance_climb")
                       and n not in self.poses]
            if cmd.get("action") in ("pick_at", "hover_at", "place_in_holder") or time.monotonic() - planned_from > 0.05:
                await asyncio.sleep(0.15)  # the IK solves blocked the loop: let the newest safety/state arrive
            if missing:
                raise StopMove(f"positions not taught yet: {', '.join(missing)}")
            slow_asked = cmd.get("speed") == "slow"
            here = math.hypot(*self.mover.tcp(self.mover.current())[:2])
            far = max(here, self.pick_dist or 0.0) if cmd.get("action") in ("pick_at", "hover_at") else here
            await self._m2_torque(m2_torque_for(far))
            await self._steps(steps, slow_asked)
            self.result = "ok"
        except StopMove as e:
            self.result, self.reason = "fail", str(e)
        except Exception as e:  # never leave the node busy forever
            self.result, self.reason = "fail", f"error: {e!r}" + (f" {e.extra}" if getattr(e, "extra", None) else "")
        finally:
            if self.result == "fail" and getattr(self, "moved", False):
                try:                          # stay where it failed (KD's note: 08:05 a failed home kept sinking)
                    await self.mover.hold()
                except Exception:
                    pass
            if self.result == "fail" and self.pick_dist is not None:
                self._log_pick_fail(cmd)      # before the torque comes down: log what the pick had
            try:                              # back to normal once the tip is in close again
                here = math.hypot(*self.mover.tcp(self.mover.current())[:2])
                if m2_torque_for(here) < (self.m2_torque or M2_TORQUE_NORMAL):
                    await self._m2_torque(m2_torque_for(here))
            except Exception as e:
                print(f"  m2-m5 torque: couldn't set it back ({e!r})", flush=True)
            self.busy = False
            print(f"{time.strftime('%H:%M:%S')} {self.action}: {self.result}" + (f" ({self.reason})" if self.reason else ""), flush=True)
            if self.timing:      # where the time went, s per step (~ = passed through)
                print(f"  took {time.monotonic() - planned_from:.1f} s: " + ", ".join(self.timing), flush=True)
            self.publish("arm/status", self.status())

    async def _dance_flow(self, slow_asked: bool) -> None:
        """Stream DANCE_KEYS on the beat: each keyframe's goals go out before the arm arrives at the last."""
        base = self.poses["_dance_up"]
        prev, frames = base, []
        for i, (beat, offsets, grip) in enumerate(DANCE_KEYS):     # check everything before moving
            target = [a + offsets.get(m + 1, 0.0) for m, a in enumerate(base)]
            problem = self.mover.segment_problem(prev, target)
            if problem:
                print(f"  dance: leaving out keyframe {i} ({problem})", flush=True)
                continue
            frames.append((beat, target, grip))
            prev = target
        await asyncio.sleep(0.15)          # the checks block the loop: let the newest safety/state arrive
        for beat, target, grip in frames:
            if not self.gate.allows(self.clock()):
                raise StopMove(f"safety: {self.gate.why_not(self.clock())}")
            factor = min(self.gate.speed_factor(), SLOW_FACTOR if slow_asked else 1.0)
            goals = {m: target[m - 1] for m in ARM_MOTORS}
            if grip is not None:
                goals[8] = self.mover.gripper_angle(grip)
            await self.mover.stream(goals, max(1, int(DANCE_SPEED * factor)), DANCE_ACCEL)
            end = self.clock() + beat * self.dance_tempo / factor     # SLOW: same moves, stretched beats
            while self.clock() < end:
                await asyncio.sleep(WATCH_PERIOD_S)
                if not self.gate.allows(self.clock()):
                    await self.mover.hold()
                    raise StopMove(f"safety: {self.gate.why_not(self.clock())} mid-dance")

    def _speed(self, slow_asked: bool, factor_asked: float = 1.0, base: int = NORMAL_SPEED) -> int:
        factor = min(self.gate.speed_factor(), SLOW_FACTOR if slow_asked else 1.0, factor_asked)
        return max(1, int(base * factor))

    async def _steps(self, steps: list[tuple[str, object]], slow_asked: bool) -> None:
        """Run steps in order. A planned waypoint (not a taught pose) followed by another pose is only passed
        through (VIA_TOL_STEPS): the arm flows along a route and settles at its end. Each run of planned
        waypoints is first thinned (_thin) from where it starts."""
        steps = self._thinned(list(steps))     # before anything moves: thinning blocks the loop ~1 s
        checked = self._prechecked(steps)      # the collision checks too (14 ms a sample): none between waypoints
        await self._fresh_gate()               # ...so the last safety/state went stale meanwhile: wait for a new one
        for i in range(len(steps)):
            kind, arg = steps[i]
            nxt = steps[i + 1][0] if i + 1 < len(steps) else None
            via = ((FLOW or FLOW_HIGH) and isinstance(arg, str) and arg not in self.taught
                   and ((kind in ("pose", "slow_pose") and nxt in ("pose", "slow_pose"))
                        or (FLOW and kind == "approach" and nxt == "approach")))
            t0 = self.clock()
            await self._step(kind, arg, slow_asked, via=via, checked=i in checked)
            self.timing.append(f"{arg if isinstance(arg, str) else kind}{'~' if via else ''} {self.clock() - t0:.1f}")

    def _prechecked(self, steps: list[tuple[str, object]]) -> set[int]:
        """Indices of pose moves whose straight joint path from the pose before them (a planned or taught pose
        right before, jaw-only steps between) checks clear now, while the arm is still. One that doesn't: StopMove
        before anything moves. The rest (first move, after an aim) are checked live from where the arm is."""
        out, prev = set(), None
        for i, (kind, arg) in enumerate(steps):
            if kind in ("grip", "jaw"):
                continue
            if kind in POSE_KINDS and isinstance(arg, str) and arg in self.poses:
                if prev is not None:
                    target = list(self.poses[arg])
                    target[7] = prev[7]
                    problem = self.mover.segment_problem(prev, target)
                    if problem:
                        raise StopMove(f"{arg}: {problem}")
                    out.add(i)
                prev = list(self.poses[arg])
            else:
                prev = None
        return out

    async def _fresh_gate(self, timeout_s: float = FRESH_GATE_WAIT_S) -> None:
        """Wait (still) up to timeout_s for a fresh RUN/SLOW. After a computation that blocked the loop, the
        messages queued meanwhile are stale (they count as STOP) and the next one, 100 ms on, is fresh. The
        gate is not loosened: the moves that follow still check it themselves and refuse if it stays closed."""
        end = self.clock() + timeout_s
        while not self.gate.allows(self.clock()) and self.clock() < end:
            await asyncio.sleep(WATCH_PERIOD_S)

    def _thinned(self, steps: list[tuple[str, object]]) -> list[tuple[str, object]]:
        """Each run of planned waypoints of one kind, thinned from the pose before it (from where the arm is,
        for a run first in the list; a run after a non-move step, say "aim", stays as it is: its start is not
        known yet). Runs while the arm stands still: the safety watch can't run while this computes."""
        if not getattr(self.mover, "thin_routes", True):
            return steps
        out, i = [], 0
        while i < len(steps):
            k = i
            if self._planned(*steps[i]):
                while k + 1 < len(steps) and steps[k + 1][0] == steps[i][0] and self._planned(*steps[k + 1]):
                    k += 1
                moves = [st for st in out if st[0] not in ("grip", "jaw")]     # the jaws alone don't move the arm
                prev = moves[-1] if moves else None
                if prev is None:
                    anchor = self.mover.current()
                elif prev[0] in POSE_KINDS and prev[1] in self.poses:
                    anchor = list(self.poses[prev[1]])
                else:
                    anchor = None
                if anchor is not None:
                    out += self._thin(anchor, steps[i:k + 1])
                    i = k + 1
                    continue
            out += steps[i:k + 1]
            i = k + 1
        return out

    def _planned(self, kind: str, arg) -> bool:
        return (kind in ("pose", "slow_pose", "approach") and isinstance(arg, str) and arg.startswith("_")
                and arg not in self.taught and arg in self.poses)

    def _thin(self, anchor: list[float], run: list[tuple[str, object]]) -> list[tuple[str, object]]:
        """Drop waypoints of a run (same kind, planned) where the straight joint move from the last one kept
        (anchor first) to a later one stays within THIN_TOL_M of the route through the ones between, and is
        clear (limits, collisions). The last one always stays."""
        pts = [self.mover.tcp(self.poses[a]) for _, a in run]
        out, a, p = [], anchor, 0
        while p < len(run):
            q = len(run) - 1
            while q > p and not self._follows(a, run, pts, p, q):
                q -= 1
            out.append(run[q])
            a, p = self.poses[run[q][1]], q + 1
        return out

    def _follows(self, a: list[float], run, pts, p: int, q: int) -> bool:
        route = [self.mover.tcp(a)] + pts[p:q + 1]
        if min(r[2] for r in route) < THIN_LOW_Z_M:
            # near the table: keep every waypoint. This follows the tool point, not the jaw tips: rising from
            # rest (on its side) without them, the tips dipped into the mat (07:05, 07:08 Sun: "_xp1 below the table")
            return q == p
        tol = THIN_TOL_M
        b = self.poses[run[q][1]]
        for t in range(1, 20):
            x = self.mover.tcp([u + (v - u) * t / 20 for u, v in zip(a, b)])
            if min(_dist_to_segment(x, s, e) for s, e in zip(route, route[1:])) > tol:
                return False
        return self.mover.segment_problem(a, b) is None

    async def _step(self, kind: str, arg, slow_asked: bool, via: bool = False, checked: bool = False) -> None:
        if not self.gate.allows(self.clock()):
            raise StopMove(f"safety: {self.gate.why_not(self.clock())}")
        if hasattr(self.mover, "fresh"):
            await self.mover.fresh()
        factor_asked = {"slow_pose": HOME_DOWN_FACTOR, "approach": APPROACH_FACTOR}.get(kind, 1.0)
        if kind == "dance_flow":
            await self._dance_flow(slow_asked)
            return
        if kind == "close":
            await self._close(arg, slow_asked)
            return
        if kind == "aim":
            await self._aim(arg, slow_asked)
            return
        if kind == "find_arm":
            await self._find_arm(arg, slow_asked)
            return
        if kind == "held":
            await self._check_held()
            return
        if kind == "descend":      # the slow part of the line, as (re)solved by the aim
            await self._steps([("approach", n) for n in self.lines[arg][1]], slow_asked)
            return
        if kind == "ascend":
            await self._steps(self._up_steps(arg), slow_asked)
            return
        base = {"dance_pose": DANCE_SPEED, "dance_climb": DANCE_CLIMB_SPEED}.get(kind, NORMAL_SPEED)
        accel = DANCE_ACCEL if kind.startswith("dance") else ACCEL
        if kind in ("pose", "slow_pose", "approach", "dance_pose", "dance_climb"):
            target = list(self.poses[arg])
            target[7] = self.mover.current()[7]  # the jaws keep their opening while the arm moves
            problem = None if checked else self.mover.path_problem(target)
            if problem and kind == "dance_pose":
                print(f"  dance: skipping {arg} ({problem})", flush=True)
                return
            if problem:
                raise StopMove(f"{arg}: {problem}")
            goals = {m: target[m - 1] for m in ARM_MOTORS}
        elif kind == "jaw":
            goals = {8: float(arg)}
        else:
            goals = {8: self.mover.gripper_angle(arg)}
        # the dance stays high above the table (from upright); the rest pose lies on the table by design (its jaw
        # tips read -0.1 to -0.5 mm there: home failed 4 times on that, Sun 6 Dec 05:57)
        # the home route: the rest spot lies beside the mat, nothing to grab there, so a tip below the table is
        # logged, not a fail (KD's note, user Sun 6 Dec 09:45; failed homes landed at -6 to -13 mm)
        home_route = self.action == "home" or (isinstance(arg, str) and (arg.startswith("_xr") or arg == "_home_up"))
        guard = not kind.startswith("dance") and arg not in ("rest", "home") and not home_route
        via_tol = VIA_TOL_STEPS
        low = min(self.mover.tcp(self.mover.current())[2], self.mover.tcp(target)[2]) if via else 0.0
        if via and not FLOW and low <= FLOW_HIGH_Z_M:
            via = False                       # FLOW_HIGH: only high up; lower down stop and settle at each one
        elif via and low > THIN_LOW_Z_M:
            via_tol = VIA_TOL_HIGH_STEPS
        # the settle-and-nudge (servos stop short under load) only where it counts: the bottom of the way down
        nudge = kind == "approach"
        status = await self._drive(goals, slow_asked, factor_asked, base, accel, tip_guard=guard, via=via,
                                   via_tol=via_tol, nudge=nudge)
        if status == "floor":                 # held: the tips were sinking into the table
            await self._tip_above_table(arg, goals, slow_asked)
            status = await self._drive(goals, slow_asked, factor_asked, base, accel)
            if status == "floor":
                raise StopMove(f"{kind} {arg}: would push the jaw tips into the table")
        if status not in ("reached", "stalled", "timeout"):  # timeout: still finishing a long move
            raise StopMove(f"{kind} {arg}: {status}")
        if home_route and set(goals) & set(ARM_MOTORS):
            tip = self.mover.tcp(self.mover.current())[2]
            if tip < TIP_FLOOR_M:
                print(f"  home route: {arg}: jaw tips {tip * 1000:.1f} mm, below the table (logged, not a fail)", flush=True)
        if kind in ("pose", "slow_pose", "approach") and not via and guard:
            short = self.mover.current()[1] - goals[2]          # > 0: the shoulder leans further forward
            whole = self.mover.current()
            for m, a in goals.items():
                whole[m - 1] = a
            if short > SHOULDER_SETTLE_RAD and self.mover.tcp(whole)[2] < SHOULDER_FIX_BELOW_M:
                fix = dict(goals)
                fix[2] = goals[2] - min(short, SHOULDER_FIX_MAX_RAD)   # aim back by what it overshot: only up
                await self._drive(fix, slow_asked, factor_asked, base, accel)
                left = self.mover.current()[1] - goals[2]
                print(f"  {arg}: shoulder {math.degrees(short):.1f} deg forward of its goal, corrected to "
                      f"{math.degrees(left):+.1f} deg", flush=True)
        if kind in ("pose", "slow_pose", "approach") and guard and not via:
            await self._tip_above_table(arg, goals, slow_asked)

    async def _tip_above_table(self, arg, goals: dict[int, float], slow_asked: bool) -> None:
        """Jaw tips below the table (TIP_FLOOR_M) after a move: ease the shoulder back, 1 deg at a time from where
        it is (a small change from its goal alone it sometimes ignores), until they're above. Can't: fail."""
        tip = self.mover.tcp(self.mover.current())[2]
        if tip >= TIP_FLOOR_M:
            return
        start = tip
        for i in range(1, TIP_NUDGES + 1):
            fix = {m: self.mover.current()[m - 1] for m in ARM_MOTORS}
            fix[2] = fix[2] - TIP_NUDGE_RAD
            await self._drive(fix, slow_asked, APPROACH_FACTOR)
            tip = self.mover.tcp(self.mover.current())[2]
            if tip >= TIP_FLOOR_M:
                print(f"  {arg}: jaw tips {start * 1000:.1f} mm, below the table: shoulder eased back {i} deg, "
                      f"now {tip * 1000:.1f} mm", flush=True)
                return
        raise StopMove(f"{arg}: the jaw tips stay {tip * 1000:.1f} mm below the table")

    async def _drive(self, goals: dict[int, float], slow_asked: bool, factor_asked: float = 1.0,
                     base: int = NORMAL_SPEED, accel: int = ACCEL, stop_when=None, tip_guard: bool = True,
                     via: bool = False, via_tol: int = VIA_TOL_STEPS, nudge: bool = True) -> str:
        """One move, watched every 50 ms: the safety gate closing holds the arm and fails the action.
        stop_when() turning true holds everything where it is and returns "contact" (the piezo)."""
        if not self.gate.allows(self.clock()):
            raise StopMove(f"safety: {self.gate.why_not(self.clock())}")
        speed = self._speed(slow_asked, factor_asked, base)
        goal_tip = start_tip = None
        if tip_guard and set(goals) & set(ARM_MOTORS):
            start_tip = self.mover.tcp(self.mover.current())[2]
            whole = self.mover.current()
            for m, a in goals.items():
                whole[m - 1] = a
            goal_tip = self.mover.tcp(whole)[2]
            if goal_tip < TIP_FLOOR_M - 1e-9 and goal_tip < start_tip - 1e-9:   # lower, and below the table
                raise StopMove(f"refused: that move puts the jaw tips {goal_tip * 1000:.0f} mm below the table")
        self.moved = True
        move = asyncio.ensure_future(self.mover.move(goals, speed, accel, via=True, via_tol=via_tol) if via
                                     else self.mover.move(goals, speed, accel, nudge=nudge))
        while not move.done():
            await asyncio.wait({move}, timeout=WATCH_PERIOD_S)
            if move.done():
                break
            if not self.gate.allows(self.clock()):
                await self.mover.hold()
                await move
                raise StopMove(f"safety: {self.gate.why_not(self.clock())} mid-move")
            if goal_tip is not None:
                tip = self.mover.tcp(self.mover.current())[2]
                if tip < TIP_FLOOR_M and (goal_tip <= tip + 0.002 or tip < start_tip - 0.002):   # sinking into the table
                    await self.mover.hold()
                    await move
                    return "floor"
            if stop_when is not None and stop_when():
                await self.mover.hold()
                await move
                return "contact"
            new_speed = self._speed(slow_asked, factor_asked, base)
            if new_speed != speed:  # RUN <-> SLOW mid-move
                speed = new_speed
                await self.mover.set_speed(speed)
        return move.result()

    async def _close(self, name: str, slow_asked: bool) -> None:
        """Close the jaws on the tool. They stop short ("stalled") on a tool; closing all the way means they
        missed: open, go back up, come down again and try once more (A13), then fail."""
        await self._jaw_torque(self.jaw_torques.get(self.pick_tool or "", DELICATE_TORQUE) if self.delicate
                               else JAW_TORQUE_NORMAL)
        for attempt in (1, 2):
            if self.delicate and self.use_piezo and self.piezo_alive():
                status = None
                for _ in range(2):
                    status = await self._close_delicate(slow_asked)
                    opening = self.mover.gripper_fraction()
                    if status != "contact" or opening < GRIP_EMPTY_BELOW:
                        break
                    if await self._contact_holds(opening, slow_asked):
                        # the pad felt it and the jaws stop on it: hold it just firmly enough, no stall
                        print(f"  gripped gently on piezo contact (jaws at {opening:.2f})", flush=True)
                        self.hold_ref = await self._fresh_near(self.clock())
                        return
                    # Sun 6 Dec 06:35: contact with the jaws at 0.75 on a pencil (~0.3): the pad fired on
                    # nothing, the pick lifted empty jaws
                    print(f"  piezo contact at {opening:.2f} but the jaws close freely past it: not the tool,"
                          " closing on", flush=True)
                    status = None
                if status is None:   # the pad keeps firing on nothing: close until the jaws stall on the tool
                    status = await self._drive({8: self.mover.gripper_angle(GRIP_CLOSE_TARGET)}, slow_asked,
                                               DELICATE_CLOSE_FACTOR)
            else:
                if self.delicate:
                    # the force is capped (_jaw_torque): close slowly until the jaws stall on it (KD's note, 09:10)
                    print(f"  delicate: closing slowly with the jaw torque capped at {self.jaw_torque / 10:.0f}%", flush=True)
                status = await self._drive({8: self.mover.gripper_angle(GRIP_CLOSE_TARGET)}, slow_asked,
                                           DELICATE_CLOSE_FACTOR if self.delicate else 1.0)
            opening = self.mover.gripper_fraction()
            if status in ("stalled", "timeout") and opening >= GRIP_EMPTY_BELOW:
                # holding: ease off a little so the servo doesn't strain against the handle. "timeout": the servo
                # stopped on the handle without reporting a stall (Sun 6 Dec 02:50: jaws at 0.47 on the screwdriver)
                await self._drive({8: self.mover.gripper_angle(min(opening + GRIP_RELIEVE, GRIP_OPEN))}, slow_asked)
                print(f"  gripped (jaws at {opening:.2f})", flush=True)
                self.hold_ref = await self._fresh_near(self.clock())
                return
            print(f"  close {attempt}: nothing in the jaws ({status}, jaws at {opening:.2f})", flush=True)
            if attempt == 2:
                # the close was aimed at fully shut: leave it there and the jaws strain against each other
                await self._step("grip", GRIP_CLOSED_DEFAULT, slow_asked)
                raise StopMove("nothing in the jaws after 2 tries")
            await self._step("grip", GRIP_OPEN, slow_asked)
            low = self.lines[name][1]
            await self._steps([("pose", n) for n in reversed([f"{name}_above"] + low[:-1])], slow_asked)
            await self._aim(name, slow_asked)                    # look again: the close may have nudged it
            await self._steps([("approach", n) for n in self.lines[name][1]], slow_asked)   # straight down again

    async def _m2_torque(self, limit: int) -> None:
        if limit != self.m2_torque:
            for m in REACH_TORQUE_MOTORS:
                await self.mover.set_torque(m, limit)
            print(f"  m2-m5 torque limit {limit / 10:.0f}%" + (f" (pick {self.pick_dist * 100:.0f} cm out)" if self.pick_dist else ""), flush=True)
            self.m2_torque = limit

    def _log_pick_fail(self, cmd: dict) -> None:
        """One line per failed pick_at/hover_at in PICK_FAILS_FILE: how far out, with what m2 torque, and why."""
        row = {"time": time.strftime("%a %H:%M:%S"), "action": self.action, "tool": cmd.get("tool"),
               "dist_cm": round(self.pick_dist * 100, 1), "x_mm": cmd.get("x_mm"), "y_mm": cmd.get("y_mm"),
               "m2_m5_torque_pct": (self.m2_torque or M2_TORQUE_NORMAL) / 10,
               "tilt_deg": round(math.degrees(self.line_tilt.get("_pick", 0.0))), "moved": bool(getattr(self, "moved", False)),
               "reason": self.reason}
        print(f"  pick fail {row['dist_cm']} cm out, m2-m5 torque {row['m2_m5_torque_pct']:.0f}%: {self.reason}", flush=True)
        try:
            with open(PICK_FAILS_FILE, "a") as f:
                f.write(json.dumps(row) + "\n")
        except OSError as e:
            print(f"  pick fail: couldn't write {PICK_FAILS_FILE.name} ({e})", flush=True)

    async def _jaw_torque(self, limit: int) -> None:
        """Set motor 8's torque limit before a close: low for delicate tools, normal for the rest. A low one left
        on after a delicate pick only makes the jaws weaker; the next normal close sets it back."""
        if limit != self.jaw_torque:
            await self.mover.set_jaw_torque(limit)
            self.jaw_torque = limit

    async def _contact_holds(self, opening: float, slow_asked: bool) -> bool:
        """After a piezo contact, before lifting: ask the jaws SQUEEZE_TEST tighter. A tool stops them at once;
        closing freely past SQUEEZE_FREE = the pad fired on nothing. Held: settle just DELICATE_SQUEEZE in."""
        await self._drive({8: self.mover.gripper_angle(max(opening - SQUEEZE_TEST, GRIP_SHUT))},
                          slow_asked, DELICATE_CLOSE_FACTOR)
        if opening - self.mover.gripper_fraction() >= SQUEEZE_FREE:
            return False
        await self._drive({8: self.mover.gripper_angle(max(opening - DELICATE_SQUEEZE, GRIP_SHUT))},
                          slow_asked, DELICATE_CLOSE_FACTOR)
        return True

    async def _fresh_near(self, arrived: float) -> int | None:
        """gripper/aim near_px from a frame at least AIM_SETTLE_S after arriving; None if there's none."""
        seen, _ = await self._fresh_aim(arrived)
        near = self.aim.get("near_px") if seen and self.aim else None
        return int(near) if isinstance(near, (int, float)) else None

    def _groups(self) -> list[tuple[float, float]]:
        out = []
        for g in (self.aim or {}).get("groups") or []:
            try:
                out.append((float(g[0]), float(g[1])))
            except (TypeError, ValueError, IndexError):
                pass
        return sorted(out)

    async def _find_arm(self, name: str, slow_asked: bool) -> None:
        """Pliers, cutters: vision gives the middle of the tool and its axis, not which end the handles are. Look
        ARM_SHIFT_FRAC of its length along it each way from above (the middle of a handle); where the gripper camera sees two strips well apart
        (the handles), stay there and let the aim centre the jaws on the one nearest the middle: one handle in
        the jaws. Neither end: back over the middle and grip there as for any tool."""
        x0, y0, z_low, rise, yaw = self.line_at[name]
        ax, ay = -math.sin(yaw), math.cos(yaw)              # along the tool (the jaws close across it)
        shifts = [f * TOOL_LENGTH_M.get(self.arm_tool or "", 0.128) for f in ARM_SHIFT_FRAC]
        looks = [(sign, shifts[0]) for sign in (1.0, -1.0)]
        while looks:
            sign, shift = looks.pop(0)
            d = sign * shift
            try:
                self._solve_down(name, (x0 + d * ax, y0 + d * ay), z_low, [yaw], self.mover.current(), rises=(rise,))
            except StopMove as e:
                print(f"  one handle: can't look {d * 1000:+.0f} mm along the tool ({e})", flush=True)
                continue
            await asyncio.sleep(0.15)    # the solve blocked the loop: let the newest safety/state arrive
            await self._steps([("pose", n) for n in self.lines[name][0]], slow_asked)   # up, across, down to _above
            seen, _ = await self._fresh_aim(self.clock())
            if not seen:
                print("  one handle: no gripper camera: gripping the middle", flush=True)
                break
            groups = [g for g in self._groups() if g[1] >= 6]
            gap = max((b[0] - a[0] for a, b in zip(groups, groups[1:])), default=0.0)
            print(f"  one handle: {d * 1000:+.0f} mm along the tool the camera sees strips "
                  f"{[round(g[0]) for g in groups]} px", flush=True)
            if gap >= ARM_GAP_PX:
                self.aim_one_arm = True
                return
            if len(groups) >= 2:          # the handle end, but they're still close: further out, this end only
                looks = [(sign, s) for s in shifts if s > shift][:1]
        print("  one handle: no end with two handles apart: gripping the middle", flush=True)
        self._solve_down(name, (x0, y0), z_low, [yaw], self.mover.current(), rises=(rise,))
        await asyncio.sleep(0.15)
        await self._steps([("pose", n) for n in self.lines[name][0]], slow_asked)

    async def _check_held(self) -> None:
        """Up from a pick: is the tool still in the jaws? (Sun 6 Dec 03:00: the cutter fell out on the way up and
        the pick still said ok.) First the squeeze: the jaws closing freely further = empty, fail. They stop on
        something = held, ease off again. Then the gripper camera, as a cross check in the log: is the tool as wide
        between the jaws as right after the close (a fallen one far below looks narrower; one lying just under
        the jaws can look as wide, so the squeeze decides)."""
        before = self.mover.gripper_fraction()
        factor = DELICATE_CLOSE_FACTOR if self.delicate else 1.0
        await self._drive({8: self.mover.gripper_angle(max(before - SQUEEZE_TEST, GRIP_SHUT))}, False, factor)
        after = self.mover.gripper_fraction()
        if before - after >= SQUEEZE_FREE:
            self.hold_ref = None
            raise StopMove(f"dropped: the jaws closed freely from {before:.2f} to {after:.2f} after the lift")
        await self._drive({8: self.mover.gripper_angle(min(before, GRIP_OPEN))}, False)   # back to as it held it
        print(f"  holding: the jaws stopped on it ({before:.2f} -> {after:.2f})", flush=True)
        await self._camera_hold_check()

    async def _camera_hold_check(self) -> None:
        ref, self.hold_ref = self.hold_ref, None
        if ref is None or ref < HOLD_MIN_REF_PX:
            print(f"  hold check skipped (gripper camera after the close: {ref})", flush=True)
            return
        now = await self._fresh_near(self.clock())
        if now is None:
            print("  hold check skipped (no fresh gripper camera frame)", flush=True)
            return
        if now < HOLD_KEEP_FRAC * ref:
            print(f"  camera disagrees: the tool looks {now} px wide after the lift, {ref} px after the close "
                  "(the jaws stopped on it: going on)", flush=True)
        else:
            print(f"  camera agrees: the tool is {now} px wide between the jaws ({ref} px after the close)", flush=True)

    async def _fresh_aim(self, arrived: float) -> tuple[bool, float | None]:
        """(seen, offset_px) from a gripper/aim that came at least AIM_SETTLE_S after arriving; (False, None) if
        jaw_aim isn't running or nothing fresh comes within AIM_WAIT_S."""
        if self.aim_at is None or self.clock() - self.aim_at > AIM_ALIVE_S:
            return False, None
        deadline = arrived + AIM_SETTLE_S + AIM_WAIT_S
        while self.clock() < deadline:
            if self.aim_at is not None and self.aim_at >= arrived + AIM_SETTLE_S:
                off = self.aim.get("offset_px")
                groups = self._groups()
                if groups:     # the strip nearest the jaws' middle (where vision put the tool), not the biggest one
                    off = min((g[0] for g in groups), key=abs)    # (07:00-07:02 Sun: 3 picks aimed 40+ mm off at a bigger strip)
                return True, (float(off) if isinstance(off, (int, float)) else None)
            await asyncio.sleep(WATCH_PERIOD_S)
        return False, None

    async def _aim(self, name: str, slow_asked: bool) -> None:
        """At <name>_above, jaws open: move across the jaws until the gripper camera sees the tool midway between
        them, re-solving the straight line down from the new spot. No camera: go down where vision said. A tool
        that drifts off the middle as the jaws move, or more than AIM_MAX_M away: StopMove, nothing goes down."""
        x0, y0, z_low, rise, yaw = self.line_at[name]
        x, y = x0, y0
        arrived, last = self.clock(), None
        for _ in range(AIM_TRIES):
            seen, off = await self._fresh_aim(arrived)
            if not seen:
                print("  aim: no gripper camera (jaw_aim): going down where vision said", flush=True)
                return
            if off is None:
                if last is None:
                    print("  aim: the gripper camera sees no tool between the jaws: going down where vision said", flush=True)
                    return
                raise StopMove("aim: lost sight of the tool")
            if abs(off) <= AIM_OK_PX:
                break
            if last is not None and abs(off) > abs(last) + AIM_OK_PX:
                raise StopMove(f"aim: the tool moved off the jaws' middle ({last:+.0f} -> {off:+.0f} px)")
            d = off * AIM_MM_PER_PX / 1000.0
            x, y = x + d * math.cos(yaw), y + d * math.sin(yaw)
            if math.hypot(x - x0, y - y0) > AIM_MAX_M:
                raise StopMove(f"aim: the tool is over {AIM_MAX_M * 1000:.0f} mm from where vision saw it "
                               f"(strips at {[round(g[0]) for g in self._groups()]} px)")
            print(f"  aim: tool {off:+.0f} px off the jaws' middle: moving {d * 1000:+.0f} mm across", flush=True)
            self._solve_down(name, (x, y), z_low, [yaw], self.mover.current(), rises=(rise,))   # the whole line, so the way up is high again
            await asyncio.sleep(0.15)    # the solves blocked the loop: let the newest safety/state arrive
            await self._step("pose", f"{name}_above", slow_asked)
            arrived, last = self.clock(), off
        print(f"  aim: {off:+.0f} px off the middle after moving ({(x - x0) * 1000:+.0f}, {(y - y0) * 1000:+.0f}) mm: going down", flush=True)


    async def _close_delicate(self, slow_asked: bool) -> str:
        """Close slowly; "contact" as soon as the piezo pad feels the tool (not in the first PIEZO_IGNORE_S)."""
        started = self.clock()
        touched = lambda: (self.piezo_contact_at is not None
                           and self.piezo_contact_at > started + PIEZO_IGNORE_S)
        return await self._drive({8: self.mover.gripper_angle(GRIP_CLOSE_TARGET)}, slow_asked,
                                 DELICATE_CLOSE_FACTOR, stop_when=touched)


async def watchdog(node: ArmNode) -> None:
    """Idle check: report once when the safety signal is lost (moves check it themselves)."""
    was = None
    while True:
        ok = node.gate.allows(node.clock())
        if ok != was:
            print(time.strftime('%H:%M:%S'), "safety: arm may move" if ok else f"safety: HOLD ({node.gate.why_not(node.clock())})")
            was = ok
        await asyncio.sleep(WATCH_PERIOD_S)


async def main() -> None:
    import paho.mqtt.client as mqtt

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost", help="MQTT broker (the Mac hub)")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--station", default="ws://localhost:8889/api")
    ap.add_argument("--arm", default=ARM_ID)
    ap.add_argument("--fake-arm", action="store_true", help="no arm: print the moves instead")
    ap.add_argument("--allow-goto", action="store_true",
                    help='bench testing only: accept {"action": "goto", "pose": <name>} (not in the contract)')
    args = ap.parse_args()

    mover = FakeMover(move_time_s=1.0, verbose=True) if args.fake_arm else await StationMover.connect(args.station, args.arm)
    loop = asyncio.get_running_loop()
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)

    def publish(topic: str, payload: dict) -> None:
        client.publish(topic, json.dumps(payload))

    base, drop = load_arm_base(), load_drop_spot()
    node = ArmNode(mover, load_poses(), publish, allow_goto=args.allow_goto, base=base, drop_spot=drop,
                   delicate_tools=load_delicate_tools())
    print("delicate tools (stop on piezo contact):", ", ".join(sorted(node.delicate_tools)) or "none",
          "" if node.use_piezo else "(piezo ignored: USE_PIEZO off, they close until the jaws stall)")
    print("arm base on the mat:", base or "NOT MEASURED (A7): pick_at will fail",
          "| drop spot:", drop or "not measured: place_in_holder will fail")
    client.on_connect = lambda c, *_: c.subscribe([("safety/state", 0), ("arm/cmd", 1), ("gripper/piezo", 0), ("gripper/aim", 0)])
    client.on_message = lambda c, u, m: loop.call_soon_threadsafe(node.on_message, m.topic, m.payload)
    client.connect(args.host, args.port)
    client.loop_start()
    print(f"arm node up ({'fake arm' if args.fake_arm else args.arm}); poses: {', '.join(node.poses)}")
    try:
        await asyncio.gather(node.status_loop(), watchdog(node))
    finally:
        client.loop_stop()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
