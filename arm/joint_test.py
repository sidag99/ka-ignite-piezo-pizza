"""A4: move every joint of the ElRobot a little, slowly, one at a time.

Reuses the elrobot-ik package (same calibration mapping and collision checks as the IK API).

The arm first goes to the tucked `rest` pose from arm/poses.json, tests each joint from
there (out by --deg and back), and ends at rest again. Never end stretched out: holding a
stretched pose loads the shoulder enough for the servos' over-current protection to cut
torque and drop the arm. Joints 1-7 by default; the gripper (8) only with --gripper.

Dry run (default): prints the plan and the collision checks, moves nothing.
    uv run --project <path to elrobot-ik-api> python arm/joint_test.py
Move for real:
    uv run --project <path to elrobot-ik-api> python arm/joint_test.py --execute
One joint only:
    ... --joint 3 --execute

Before --execute: nobody within reach, hand on the 12 V switch. Torque stays on afterwards:
the arm holds rest.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys
from pathlib import Path

from elrobot_ik.config import Settings
from elrobot_ik.kinematics.model import ElrobotModel
from elrobot_ik.service import ArmService, ServiceError
from elrobot_ik.station.arms import ELROBOT_MOTOR_IDS, role
from elrobot_ik.station.client import StationClient

MARGIN_RAD = math.radians(5)  # stay this far inside each joint's calibrated limits
POSES_FILE = Path(__file__).with_name("poses.json")
ARM_MOTORS = (1, 2, 3, 4, 5, 6, 7)  # everything but the gripper


def deg(r: float) -> float:
    return math.degrees(r)


def path_problem(svc: ArmService, start: list[float], target: list[float]) -> str | None:
    """Why moving start -> target is unsafe in the model, or None if it is clear."""
    for i, (a, lim) in enumerate(zip(target, svc.mapper.limits)):
        if not lim.lower <= a <= lim.upper:
            return f"motor {i + 1} outside its limits"
    if svc.model.collisions(target).any:
        return "collides at the target"
    self_pairs, table_pairs = svc._check_path(start, target)
    if self_pairs or table_pairs:
        return f"collides on the way {self_pairs + table_pairs}"
    return None


def plan_joint(svc: ArmService, start: list[float], index: int, delta: float) -> tuple[list[float] | None, str]:
    """Target angles moving only joint `index` by delta (or -delta if that side is blocked)."""
    lim = svc.mapper.limits[index]
    reasons = []
    for d in (delta, -delta):
        target = list(start)
        target[index] = start[index] + d
        if not (lim.lower + MARGIN_RAD <= target[index] <= lim.upper - MARGIN_RAD):
            reasons.append(f"{deg(d):+.0f} deg leaves the joint limits")
            continue
        problem = path_problem(svc, start, target)
        if problem:
            reasons.append(f"{deg(d):+.0f} deg {problem}")
            continue
        return target, f"{deg(d):+.0f} deg"
    return None, "; ".join(reasons)


async def drive(svc: ArmService, serial: str, angles_by_motor: dict[int, float], speed: int, accel: int) -> str:
    """Send these motors to these angles in one move and wait for it to finish."""
    bus = svc.resolve(serial)
    svc._require_movable(bus)
    goals = {m: svc.mapper.angle_to_steps(m - 1, a, bus.motor(m)) for m, a in angles_by_motor.items()}
    async with svc._exclusive(serial) as ticket:
        result = await svc._execute(bus, goals, speed, accel, ticket)
    return result.status


def load_rest(serial: str) -> list[float]:
    data = json.loads(POSES_FILE.read_text())
    if data.get("arm_id") not in (None, serial):
        raise SystemExit(f"{POSES_FILE.name} was recorded for arm {data['arm_id']}, not {serial}")
    return [float(a) for a in data["poses"]["rest"]["joints_rad"]]


async def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--station", default="ws://localhost:8889/api")
    ap.add_argument("--arm", help="arm id from GET /api/v1/arms (default: the only follower)")
    ap.add_argument("--joint", type=int, choices=range(1, 9), help="test only this motor (1-8)")
    ap.add_argument("--deg", type=float, default=10.0, help="how far to move each joint (default 10)")
    ap.add_argument("--gripper", action="store_true", help="also test motor 8 (the gripper)")
    ap.add_argument("--speed", type=int, default=200)
    ap.add_argument("--accel", type=int, default=10)
    ap.add_argument("--execute", action="store_true", help="actually move the arm")
    args = ap.parse_args()

    settings = Settings(station_url=args.station)
    client = StationClient(settings.station_url)
    await client.start()
    try:
        if not await client.wait_frame(10):
            print("No motor state from Station: is it running at", args.station, "?")
            return 1
        print("Loading the robot model...")
        model = await asyncio.to_thread(ElrobotModel)  # keep the Station link alive while it loads
        svc = ArmService.build(client, settings, model)
        for _ in range(50):  # wait for a fresh motor frame
            age = client.frame_age_ms()
            if age is not None and age < settings.stale_after_ms / 2:
                break
            await asyncio.sleep(0.1)

        followers = [b for b in client.buses() if b.is_elrobot and role(b) == "follower"]
        if args.arm:
            serial = args.arm
        elif len(followers) == 1:
            serial = followers[0].serial
        else:
            print("Pass --arm; followers found:", [b.serial for b in followers])
            return 1

        bus = svc.resolve(serial)
        svc._require_movable(bus)
        now = svc._current_angles(bus)
        rest = load_rest(serial)
        rest[7] = now[7]  # the gripper keeps its opening on the way to rest

        problem = path_problem(svc, now, rest)
        if problem:
            print(f"Cannot go to rest from here: {problem}. Move the arm closer to rest by hand first.")
            return 1

        motors = [args.joint] if args.joint else [m for m in ELROBOT_MOTOR_IDS if m != 8 or args.gripper]

        print(f"\nArm {serial}  ({'EXECUTE' if args.execute else 'dry run: nothing moves'})")
        print("1. go to rest: path clear")
        print(f"2. test each joint from rest\n{'motor':>5} {'rest':>8} {'lower':>8} {'upper':>8}  plan")
        plans = []
        for m in motors:
            i = m - 1
            lim = svc.mapper.limits[i]
            target, note = plan_joint(svc, rest, i, math.radians(args.deg))
            plans.append((m, i, target))
            print(f"{m:>5} {deg(rest[i]):>7.1f}° {deg(lim.lower):>7.1f}° {deg(lim.upper):>7.1f}°  "
                  f"{note if target else 'SKIP: ' + note}")
        print("3. end at rest")

        if not args.execute:
            print("\nNothing moved. Add --execute to run it (clear the area, hand on the 12 V switch).")
            return 0

        rest_goal = {m: rest[m - 1] for m in ARM_MOTORS}
        print("\ngo to rest ... ", end="", flush=True)
        status = await drive(svc, serial, rest_goal, args.speed, args.accel)
        print(status)
        if status not in ("reached", "stalled"):
            print("Stopping: could not reach rest. Check the arm and GET /api/v1/arms.")
            return 1

        failed = False
        for m, i, target in plans:
            if target is None:
                continue
            print(f"motor {m}: out ... ", end="", flush=True)
            out = await drive(svc, serial, {m: target[i]}, args.speed, args.accel)
            print(out, "... back ... ", end="", flush=True)
            back = await drive(svc, serial, {m: rest[i]}, args.speed, args.accel)
            print(back)
            if out not in ("reached", "stalled") or back not in ("reached", "stalled"):
                print("Unexpected status: stopping the test.")
                failed = True
                break
            await asyncio.sleep(0.5)

        print("end at rest ... ", end="", flush=True)
        print(await drive(svc, serial, rest_goal, args.speed, args.accel))
        print("\nDone. Torque is on: the arm holds rest." if not failed else "\nCheck the arm and GET /api/v1/arms.")
        return 1 if failed else 0
    except ServiceError as e:
        print(f"Error {e.code}: {e.detail} {e.extra or ''}")
        return 1
    finally:
        await client.stop()


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
