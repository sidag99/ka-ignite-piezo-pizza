"""A8: teach a named position by hand and save it in arm/poses.json.

    release        torque off on motors 1-7 (the jaws keep theirs) so you can move the arm by hand.
                   Only from a pose where the arm rests on something (e.g. rest): it goes limp.
    record NAME    while you hold the arm in place: save its joints as NAME, then torque back on,
                   holding exactly where it is (the goal is set to the present position first,
                   so nothing jumps).
    hold           torque back on, holding exactly where the arm is now (goal = present first, nothing jumps).
    show           print the current joints and tool position, change nothing.

    uv run --project norma-core/software/station/examples/elrobot-ik-api python arm/teach_pose.py release
    uv run --project norma-core/software/station/examples/elrobot-ik-api python arm/teach_pose.py record handover

No motor is driven anywhere: this only switches torque and records.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import time
from pathlib import Path

from elrobot_ik.config import Settings
from elrobot_ik.kinematics.model import ElrobotModel
from elrobot_ik.service import ArmService
from elrobot_ik.station.client import StationClient
from elrobot_ik.station.commands import goal_command, torque_command

POSES_FILE = Path(__file__).with_name("poses.json")
ARM_ID = "5B61034636"
ARM_MOTORS = (1, 2, 3, 4, 5, 6, 7)


async def fresh_bus(svc, client, settings):
    for _ in range(50):
        age = client.frame_age_ms()
        if age is not None and age < settings.stale_after_ms / 2:
            break
        await asyncio.sleep(0.1)
    return svc.resolve(ARM_ID)


async def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["release", "record", "hold", "show"])
    ap.add_argument("name", nargs="?")
    ap.add_argument("--note", default="")
    args = ap.parse_args()
    if args.cmd == "record" and not args.name:
        ap.error("record needs a NAME")

    settings = Settings()
    client = StationClient(settings.station_url)
    await client.start()
    try:
        if not await client.wait_frame(10):
            print("No motor state from Station.")
            return 1
        model = await asyncio.to_thread(ElrobotModel)
        svc = ArmService.build(client, settings, model)
        bus = await fresh_bus(svc, client, settings)
        here = {m: bus.motor(m).steps for m in ARM_MOTORS}

        if args.cmd == "release":
            # Goal = present first, so a later torque-on (by anyone) holds instead of jumping back.
            await client.send_commands([goal_command(ARM_ID, here), torque_command(ARM_ID, ARM_MOTORS, False)])
            await asyncio.sleep(0.5)
            bus = await fresh_bus(svc, client, settings)
            print("torque on motors 1-7:", [bus.motor(m).torque_enabled for m in ARM_MOTORS], "(should be all False)")
            return 0

        if args.cmd == "hold":
            await client.send_commands([goal_command(ARM_ID, here), torque_command(ARM_ID, ARM_MOTORS, True)])
            await asyncio.sleep(0.5)
            bus = await fresh_bus(svc, client, settings)
            print("torque on motors 1-7:", [bus.motor(m).torque_enabled for m in ARM_MOTORS], "(should be all True)")
            return 0

        angles = svc._current_angles(bus)
        T = model.fk(angles)
        pos = [round(float(v), 4) for v in T[:3, 3]]
        print("joints deg:", [round(math.degrees(a), 1) for a in angles])
        print("tool position m (x fwd, y left, z up):", pos)
        hits = model.collisions(angles)
        if args.cmd == "show":
            return 0

        # Hold exactly here: goal = present, then torque on.
        await client.send_commands([goal_command(ARM_ID, here), torque_command(ARM_ID, ARM_MOTORS, True)])
        data = json.loads(POSES_FILE.read_text())
        data["poses"][args.name] = {
            "note": args.note or f"Taught by hand {time.strftime('%Y-%m-%d %H:%M')}.",
            "joints_rad": angles,
            "steps": bus.steps(),
            "tool_position_m": {"x": pos[0], "y": pos[1], "z": pos[2]},
        }
        POSES_FILE.write_text(json.dumps(data, indent=2) + "\n")
        await asyncio.sleep(0.5)
        bus = await fresh_bus(svc, client, settings)
        print(f"saved '{args.name}'. torque on motors 1-7:", all(bus.motor(m).torque_enabled for m in ARM_MOTORS))
        if hits.table_pairs:
            print("note: the model thinks it touches the table here:", hits.table_pairs)
        return 0
    finally:
        await client.stop()


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
