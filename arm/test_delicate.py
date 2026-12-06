"""Delicate tools (branch delicate-grip): the jaws close slowly under a very low motor 8 torque cap and stay
where they stall: no ease-off, no squeeze test after the lift. Fake arm, no Station, no broker:
    uvx --with paho-mqtt pytest arm/"""
import asyncio
import json
import time

import pytest

from arm_node import (DELICATE_TORQUE, GRIP_RELIEVE, JAW_TORQUE_NORMAL, NORMAL_SPEED, ArmNode, FakeMover,
                      load_jaw_torques)

BASE = {"x_mm": 300.0, "y_mm": -50.0, "yaw_deg": 90.0}
POSES = {"rest": [0.1] * 8, "upright": [0.5] * 8, "handover": [0.2] * 8}


class StuckJawMover(FakeMover):
    """Motor 8 too weak to move: every close stalls where the jaws are."""
    async def move(self, angles, speed, accel=None, via=False, via_tol=None, nudge=True):
        if set(angles) == {8} and angles[8] < self.angles[7]:
            self.log.append(("move", dict(angles), speed))
            return "stalled"
        return await super().move(angles, speed, via=via, nudge=nudge)


def make(mover_cls=FakeMover, delicate=("clay_ball",)):
    mover = mover_cls(move_time_s=0.02)
    mover.angles = [0.0, 0.0, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0]
    node = ArmNode(mover, dict(POSES), lambda *a: None, clock=time.monotonic, base=BASE,
                   delicate_tools=set(delicate))
    node.jaw_torques = {}            # not the real limits.json
    return node, mover


async def run(node, cmd):
    node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
    node.on_message("arm/cmd", json.dumps(cmd).encode())
    while node.busy:
        node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
        await asyncio.sleep(0.01)


def pick(tool):
    return {"action": "pick_at", "tool": tool, "x_mm": 300.0, "y_mm": 100.0, "z_mm": 12.0, "yaw_deg": 0.0,
            "speed": "normal"}


def jaw_moves(mover):
    return [m for m in mover.log if m[0] == "move" and sorted(m[1]) == [8]]


def test_default_delicate_cap_is_5_percent():
    assert DELICATE_TORQUE == 50                     # 5 % (0-1000 = 0-100 %); --delicate-pct 4, 3, 2


def test_delicate_pick_closes_slowly_at_the_low_cap_and_stays_put():
    async def go():
        node, mover = make()
        await run(node, pick("clay_ball"))
        assert node.result == "ok", node.reason
        assert ("jaw_torque", DELICATE_TORQUE) in mover.log
        close = next(m for m in jaw_moves(mover) if m[1][8] == 0.0)
        assert close[2] < NORMAL_SPEED                                  # slower than a normal close
        assert mover.gripper_fraction() == pytest.approx(0.25)          # where it stalled: no ease-off
        after = jaw_moves(mover)[jaw_moves(mover).index(close) + 1:]
        assert all(mover.fraction_of(m[1][8]) >= 0.25 for m in after)   # no squeeze test after the lift
    asyncio.run(go())


def test_normal_pick_keeps_the_ease_off_and_squeeze_test():
    async def go():
        node, mover = make()
        await run(node, pick("screwdriver"))
        assert node.result == "ok", node.reason
        assert ("jaw_torque", JAW_TORQUE_NORMAL) in mover.log
        grips = [m[1][8] for m in jaw_moves(mover)]
        assert grips[-2] < grips[-1]                                    # squeezed, then eased off
        assert mover.gripper_fraction() == pytest.approx(0.25 + GRIP_RELIEVE)
    asyncio.run(go())


def test_per_tool_torque_pct_replaces_the_default():
    async def go():
        node, mover = make()
        node.jaw_torques = {"clay_ball": 120}
        await run(node, pick("clay_ball"))
        assert ("jaw_torque", 120) in mover.log
    asyncio.run(go())


def test_torque_pct_from_limits_json(tmp_path):
    f = tmp_path / "limits.json"
    f.write_text(json.dumps({"tools": {"clay_ball": {"torque_pct": 1.5}, "cutter": {"limit_pct": 25}}}))
    assert load_jaw_torques(f) == {"clay_ball": 15}


def test_cap_too_low_to_move_the_jaws_fails_and_says_so():
    async def go():
        node, mover = make(StuckJawMover)
        await run(node, pick("clay_ball"))
        assert node.result == "fail"
        assert "didn't move" in node.reason and "torque_pct" in node.reason
    asyncio.run(go())
