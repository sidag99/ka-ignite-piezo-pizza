"""A: the arm's MQTT node (tasks A9 and A10).

Listens on `arm/cmd`, reports on `arm/status` (10 Hz + on done), and moves the arm only while the
latest `safety/state` is RUN or SLOW and younger than 300 ms (common/topics.md, fail-safe rule A).
If the signal turns STOP, goes stale or stops arriving mid-move, the arm holds where it is
(torque stays on: it may be holding a tool) and the action reports `result: fail`.

Named positions come from arm/poses.json (joint angles, taught by hand or with the leader arm):
    home (falls back to rest), handover, above_<tool>, in_<tool>, upright (dance)
An action whose positions are not taught yet fails at once without moving.

dance (A15): fast climb to straight up facing forward (nothing sweeps over the bench), then a flowing
groove streamed on the beat, several joints at once (DANCE_KEYS): body sway, snake wave, nod-and-clap,
big spin, a pose; then home. The moves are small offsets from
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

POSES_FILE = Path(__file__).with_name("poses.json")
ARM_ID = "5B61034636"
ARM_MOTORS = (1, 2, 3, 4, 5, 6, 7)  # 8 is the gripper
SAFETY_MAX_AGE_S = 0.3
SLOW_FACTOR = 0.3  # SLOW = at most 30% speed
NORMAL_SPEED = 300  # servo steps/s
ACCEL = 10
GRIP_OPEN = 0.95  # 1.0 strains the gripper against its end stop
GRIP_CLOSED_DEFAULT = 0.2  # until B's close_gentle takes over
WATCH_PERIOD_S = 0.05
# arm/joints (for the status screen's 3D arm): positions of these model frames, base to tool point.
SKELETON = ["base_link", "Joint_01_1", "Joint_02_1", "Joint_03_v1_1", "Joint_04_v1_1", "Joint_05_v1_1",
            "Joint_06_v1_1", "Gripper_Base_v1_1", "tcp"]


def skeleton_points(model, angles: list[float]) -> list[list[float]]:
    """[x, y, z] in metres (arm frame: base axis at table level, x forward, y left, z up) for SKELETON."""
    from elrobot_ik.kinematics.transforms import urdf_to_world
    model.set_angles(angles)
    return [[round(float(v), 4) for v in urdf_to_world(model.frame_urdf(f))[:3, 3]] for f in SKELETON]
HOME_DOWN_FACTOR = 0.9    # the last bit down to home: 90% of normal speed (was 30%, too slow; Sat 5 Dec)
HOME_TOLERANCE_RAD = 0.05  # ~3 deg: already at home, skip the trip up to upright

# The dance: keyframes (beat seconds, joint offsets in rad from straight-up-facing-forward, jaws or None).
# Every keyframe moves several joints at once and is sent on the beat, before the arm arrives, so the
# motion flows instead of stopping between moves. Motors: 1 base turn, 2 shoulder lean, 4 elbow,
# 5 forearm turn, 6 wrist bend, 7 wrist turn. All keyframes and the paths between them are checked
# against joint limits and collisions before the dance starts; one that fails is left out.
DANCE_SPEED = 1500        # servo steps/s, the driver's maximum (normal moves: NORMAL_SPEED)
DANCE_ACCEL = 80          # snappy (driver max 100; normal moves: ACCEL)
DANCE_CLIMB_SPEED = 800   # the trip up to straight-up before the groove
DANCE_BASE_TURN = 0.0     # the groove faces forward: upright's own base turn (-1.5) sits near the -1.55 stop
_SWAY_R = (0.55, {1: 0.7, 2: 0.2, 4: -0.45, 6: 0.6, 7: -1.2}, None)
_SWAY_L = (0.55, {1: -0.7, 2: -0.2, 4: 0.45, 6: -0.6, 7: 1.2}, None)
_SNAKE_A = (0.5, {1: 0.25, 4: 0.8, 5: 1.0, 6: -0.9}, None)
_SNAKE_B = (0.5, {1: -0.25, 4: -0.8, 5: -1.0, 6: 0.9}, None)
_CLAP_OPEN = (0.3, {2: 0.15, 4: 0.3, 6: 0.7}, 0.95)
_CLAP_SHUT = (0.3, {2: -0.1, 4: -0.2, 6: -0.3}, 0.3)
DANCE_KEYS: list[tuple[float, dict[int, float], float | None]] = [
    _SWAY_R, _SWAY_L, _SWAY_R, _SWAY_L,                                # body sway, wrist counter-twist
    _SNAKE_A, _SNAKE_B, _SNAKE_A, _SNAKE_B,                            # snake wave through the arm
    _CLAP_OPEN, _CLAP_SHUT, _CLAP_OPEN, _CLAP_SHUT, _CLAP_OPEN, _CLAP_SHUT,   # nod and clap on the beat
    (0.7, {1: 1.0, 5: 0.8, 6: 0.4, 7: 2.4}, None),                     # big spin one way...
    (0.7, {1: -1.0, 5: -0.8, 6: -0.4, 7: -2.4}, None),                 # ...and the other
    (0.9, {1: 0.4, 2: 0.3, 4: 0.7, 6: 1.0, 7: 0.0}, 0.95),             # strike a pose
]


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


class StationMover:
    """Moves the real arm through Station, reusing the elrobot-ik package (calibration, collisions)."""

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
        if getattr(settings, "stop_mirroring", None) is not False:
            # Unpatched IK API (or STOP_MIRRORING=1): every move would torque off the whole arm first.
            raise SystemExit("Apply arm/patches/elrobot-ik-api-no-mirroring-stop.patch to the IK API "
                             "and leave STOP_MIRRORING unset (see arm/README.md).")
        client = StationClient(settings.station_url)
        await client.start()
        if not await client.wait_frame(10):
            raise SystemExit(f"No motor state from Station at {station_url}")
        model = await asyncio.to_thread(ElrobotModel)  # keep the Station link alive while it loads
        return cls(ArmService.build(client, settings, model), client, serial)

    def _bus(self):
        bus = self.svc.resolve(self.serial)
        self.svc._require_movable(bus)
        return bus

    def current(self) -> list[float]:
        return self.svc._current_angles(self._bus())

    def points(self) -> list[list[float]]:
        return skeleton_points(self.svc.model, self.current())

    def gripper_angle(self, fraction: float) -> float:
        return self.svc._gripper_angle(fraction)

    def path_problem(self, target: list[float]) -> str | None:
        return self.segment_problem(self.current(), target)

    def segment_problem(self, start: list[float], target: list[float]) -> str | None:
        """Why the straight joint path start -> target is not allowed (limits, collisions), or None."""
        for i, (a, lim) in enumerate(zip(target, self.svc.mapper.limits)):
            if not lim.lower <= a <= lim.upper:
                return f"motor {i + 1} outside its limits"
        if self.svc.model.collisions(target).any:
            return "collides at the target"
        self_pairs, table_pairs = self.svc._check_path(start, target)
        if self_pairs or table_pairs:
            return f"collides on the way {self_pairs + table_pairs}"
        return None

    async def move(self, angles: dict[int, float], speed: int, accel: int = ACCEL) -> str:
        bus = self._bus()
        self._goals = {m: self.svc.mapper.angle_to_steps(m - 1, a, bus.motor(m)) for m, a in angles.items()}
        async with self.svc._exclusive(self.serial) as ticket:
            result = await self.svc._execute(bus, self._goals, speed, accel, ticket)
        return result.status

    async def stream(self, angles: dict[int, float], speed: int, accel: int) -> None:
        """Send new goals and return at once (no waiting to arrive): the dance flows from one to the next.
        Takes a ticket like every move, so it supersedes the move in flight; hold() still stops it."""
        from elrobot_ik.station.commands import drive_commands
        async with self.svc._exclusive(self.serial):
            bus = self._bus()
            self._goals = {m: self.svc.mapper.angle_to_steps(m - 1, a, bus.motor(m)) for m, a in angles.items()}
            *setup, goal = drive_commands(self.serial, self._goals, speed, accel)
            await self.svc._send(setup)
            await self.svc._send([goal])

    async def set_speed(self, speed: int) -> None:
        """Change the speed of the move in flight (servos take it on the next goal write)."""
        from elrobot_ik.station.commands import goal_command, speed_command
        if self._goals:
            await self.client.send_commands([speed_command(self.serial, list(self._goals), speed),
                                             goal_command(self.serial, self._goals)])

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

    def __init__(self, move_time_s: float = 0.5, verbose: bool = False):
        self.angles = [0.0] * 8
        self.move_time_s, self.verbose = move_time_s, verbose
        self.log: list[tuple] = []
        self._held = asyncio.Event()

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

    def gripper_angle(self, fraction: float) -> float:
        return fraction * 2.2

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

    async def move(self, angles: dict[int, float], speed: int, accel: int = ACCEL) -> str:
        self.log.append(("move", dict(angles), speed))
        if self.verbose:
            print(f"  [fake arm] move {sorted(angles)} at speed {speed}")
        self._held.clear()
        try:
            await asyncio.wait_for(self._held.wait(), self.move_time_s)
            return "unknown"  # superseded by hold()
        except asyncio.TimeoutError:
            for m, a in angles.items():
                self.angles[m - 1] = a
            return "reached"

    async def set_speed(self, speed: int) -> None:
        self.log.append(("speed", speed))

    async def hold(self) -> None:
        self.log.append(("hold",))
        if self.verbose:
            print("  [fake arm] HOLD")
        self._held.set()


def load_poses(path: Path = POSES_FILE) -> dict[str, list[float]]:
    data = json.loads(path.read_text())
    if data.get("arm_id") not in (None, ARM_ID):
        raise SystemExit(f"{path.name} was recorded for arm {data['arm_id']}, not {ARM_ID}")
    return {name: [float(a) for a in p["joints_rad"]] for name, p in data["poses"].items()}


class ArmNode:
    def __init__(self, mover, poses: dict[str, list[float]], publish, clock=time.monotonic, allow_goto: bool = False):
        self.mover, self.poses, self.publish, self.clock = mover, poses, publish, clock
        self.allow_goto = allow_goto  # bench testing only: {"action": "goto", "pose": name}
        self.dance_tempo = 1.0        # beat length multiplier (tests make it tiny)
        self.gate = SafetyGate()
        self.busy = False
        self.action: str | None = None
        self.result: str | None = None
        self.reason: str | None = None  # for the log; not part of arm/status
        self._task: asyncio.Task | None = None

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
        if action == "go_handover":
            # lift high first (upright), then over to the hand-over spot: the tool never sweeps low
            if "upright" not in self.poses or self._near("handover"):
                return [("pose", "handover")]
            return [("pose", "upright"), ("pose", "handover")]
        if action == "pick_from_holder":
            return [("grip", GRIP_OPEN), ("pose", f"above_{tool}"), ("pose", f"in_{tool}"),
                    ("grip", GRIP_CLOSED_DEFAULT), ("pose", f"above_{tool}")]
        if action == "place_in_holder":
            return [("pose", f"above_{tool}"), ("pose", f"in_{tool}"), ("grip", GRIP_OPEN),
                    ("pose", f"above_{tool}")] + self._home_steps()
        if action == "dance":
            if "upright" not in self.poses:
                return [("pose", "upright")]          # fails at once: not taught
            home = "home" if "home" in self.poses else "rest"
            if not self._near(home):
                raise StopMove("the dance starts only from home")   # A15 rule
            base = list(self.poses["upright"])
            base[0] = DANCE_BASE_TURN                 # straight up, facing forward: turns sweep nothing
            self.poses["_dance_up"] = base
            steps: list[tuple[str, object]] = [] if self._near("_dance_up") else [("dance_climb", "_dance_up")]
            steps += [("dance_flow", None), ("dance_pose", "_dance_up"),       # the groove, then settle
                      ("jaw", self.mover.current()[7])] + self._home_steps()   # jaws back as they were
            return steps
        if action == "goto" and self.allow_goto:
            return [("pose", str(cmd.get("pose")))]
        raise StopMove(f"action {action!r} not implemented yet")

    def _home_steps(self) -> list[tuple[str, object]]:
        """Up to upright first, then slowly down to home: going straight there drags the gripper on the table.
        Already at home: just the slow last bit."""
        home = "home" if "home" in self.poses else "rest"
        if "upright" not in self.poses or self._near(home):
            return [("slow_pose", home)]
        return [("pose", "upright"), ("slow_pose", home)]

    def _near(self, name: str, tol_rad: float = HOME_TOLERANCE_RAD) -> bool:
        if name not in self.poses:
            return False
        now, goal = self.mover.current(), self.poses[name]
        return all(abs(now[m - 1] - goal[m - 1]) < tol_rad for m in ARM_MOTORS)

    async def _run(self, cmd: dict) -> None:
        try:
            steps = self._plan(cmd)
            missing = [n for kind, n in steps if kind in ("pose", "slow_pose", "dance_pose", "dance_climb")
                       and n not in self.poses]
            if missing:
                raise StopMove(f"positions not taught yet: {', '.join(missing)}")
            slow_asked = cmd.get("speed") == "slow"
            for kind, arg in steps:
                await self._step(kind, arg, slow_asked)
            self.result = "ok"
        except StopMove as e:
            self.result, self.reason = "fail", str(e)
        except Exception as e:  # never leave the node busy forever
            self.result, self.reason = "fail", f"error: {e!r}"
        finally:
            self.busy = False
            print(f"{time.strftime('%H:%M:%S')} {self.action}: {self.result}" + (f" ({self.reason})" if self.reason else ""), flush=True)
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

    async def _step(self, kind: str, arg, slow_asked: bool) -> None:
        if not self.gate.allows(self.clock()):
            raise StopMove(f"safety: {self.gate.why_not(self.clock())}")
        factor_asked = HOME_DOWN_FACTOR if kind == "slow_pose" else 1.0  # the last bit down to home: a bit slower
        if kind == "dance_flow":
            await self._dance_flow(slow_asked)
            return
        base = {"dance_pose": DANCE_SPEED, "dance_climb": DANCE_CLIMB_SPEED}.get(kind, NORMAL_SPEED)
        accel = DANCE_ACCEL if kind.startswith("dance") else ACCEL
        if kind in ("pose", "slow_pose", "dance_pose", "dance_climb"):
            target = list(self.poses[arg])
            target[7] = self.mover.current()[7]  # the jaws keep their opening while the arm moves
            problem = self.mover.path_problem(target)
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

        speed = self._speed(slow_asked, factor_asked, base)
        move = asyncio.ensure_future(self.mover.move(goals, speed, accel))
        while not move.done():
            await asyncio.wait({move}, timeout=WATCH_PERIOD_S)
            if move.done():
                break
            if not self.gate.allows(self.clock()):
                await self.mover.hold()
                await move
                raise StopMove(f"safety: {self.gate.why_not(self.clock())} mid-move")
            new_speed = self._speed(slow_asked, factor_asked, base)
            if new_speed != speed:  # RUN <-> SLOW mid-move
                speed = new_speed
                await self.mover.set_speed(speed)
        status = move.result()
        if status not in ("reached", "stalled", "timeout"):  # timeout: still finishing a long move
            raise StopMove(f"{kind} {arg}: {status}")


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

    node = ArmNode(mover, load_poses(), publish, allow_goto=args.allow_goto)
    client.on_connect = lambda c, *_: c.subscribe([("safety/state", 0), ("arm/cmd", 1)])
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
