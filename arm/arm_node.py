"""A: the arm's MQTT node (tasks A9 and A10).

Listens on `arm/cmd`, reports on `arm/status` (10 Hz + on done), and moves the arm only while the
latest `safety/state` is RUN or SLOW and younger than 300 ms (common/topics.md, fail-safe rule A).
If the signal turns STOP, goes stale or stops arriving mid-move, the arm holds where it is
(torque stays on: it may be holding a tool) and the action reports `result: fail`.

Named positions come from arm/poses.json (joint angles, taught by hand or with the leader arm):
    home (falls back to rest), handover, above_<tool>, in_<tool>
An action whose positions are not taught yet fails at once without moving.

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

    def gripper_angle(self, fraction: float) -> float:
        return self.svc._gripper_angle(fraction)

    def path_problem(self, target: list[float]) -> str | None:
        start = self.current()
        for i, (a, lim) in enumerate(zip(target, self.svc.mapper.limits)):
            if not lim.lower <= a <= lim.upper:
                return f"motor {i + 1} outside its limits"
        if self.svc.model.collisions(target).any:
            return "collides at the target"
        self_pairs, table_pairs = self.svc._check_path(start, target)
        if self_pairs or table_pairs:
            return f"collides on the way {self_pairs + table_pairs}"
        return None

    async def move(self, angles: dict[int, float], speed: int) -> str:
        bus = self._bus()
        self._goals = {m: self.svc.mapper.angle_to_steps(m - 1, a, bus.motor(m)) for m, a in angles.items()}
        async with self.svc._exclusive(self.serial) as ticket:
            result = await self.svc._execute(bus, self._goals, speed, ACCEL, ticket)
        return result.status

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

    def gripper_angle(self, fraction: float) -> float:
        return fraction * 2.2

    def path_problem(self, target: list[float]) -> str | None:
        return None

    async def move(self, angles: dict[int, float], speed: int) -> str:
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
            await asyncio.sleep(0.1)

    # ---- actions ----
    def _plan(self, cmd: dict) -> list[tuple[str, object]]:
        """The action as steps: ("pose", name) moves the arm, ("grip", fraction) the jaws."""
        action, tool = cmd.get("action"), cmd.get("tool")
        if action == "home":
            return [("pose", "home" if "home" in self.poses else "rest")]
        if action == "go_handover":
            return [("pose", "handover")]
        if action == "pick_from_holder":
            return [("grip", GRIP_OPEN), ("pose", f"above_{tool}"), ("pose", f"in_{tool}"),
                    ("grip", GRIP_CLOSED_DEFAULT), ("pose", f"above_{tool}")]
        if action == "place_in_holder":
            return [("pose", f"above_{tool}"), ("pose", f"in_{tool}"), ("grip", GRIP_OPEN),
                    ("pose", f"above_{tool}"), ("pose", "home" if "home" in self.poses else "rest")]
        if action == "goto" and self.allow_goto:
            return [("pose", str(cmd.get("pose")))]
        raise StopMove(f"action {action!r} not implemented yet")

    async def _run(self, cmd: dict) -> None:
        try:
            steps = self._plan(cmd)
            missing = [n for kind, n in steps if kind == "pose" and n not in self.poses]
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

    def _speed(self, slow_asked: bool) -> int:
        factor = min(self.gate.speed_factor(), SLOW_FACTOR if slow_asked else 1.0)
        return max(1, int(NORMAL_SPEED * factor))

    async def _step(self, kind: str, arg, slow_asked: bool) -> None:
        if not self.gate.allows(self.clock()):
            raise StopMove(f"safety: {self.gate.why_not(self.clock())}")
        if kind == "pose":
            target = list(self.poses[arg])
            target[7] = self.mover.current()[7]  # the jaws keep their opening while the arm moves
            problem = self.mover.path_problem(target)
            if problem:
                raise StopMove(f"{arg}: {problem}")
            goals = {m: target[m - 1] for m in ARM_MOTORS}
        else:
            goals = {8: self.mover.gripper_angle(arg)}

        speed = self._speed(slow_asked)
        move = asyncio.ensure_future(self.mover.move(goals, speed))
        while not move.done():
            await asyncio.wait({move}, timeout=WATCH_PERIOD_S)
            if move.done():
                break
            if not self.gate.allows(self.clock()):
                await self.mover.hold()
                await move
                raise StopMove(f"safety: {self.gate.why_not(self.clock())} mid-move")
            new_speed = self._speed(slow_asked)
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
