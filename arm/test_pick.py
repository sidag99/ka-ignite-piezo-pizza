"""Tests for pick_at (A11, A13), the drop-spot put-down (A12) and the mat <-> arm geometry (A7).
Fake arm, no Station, no broker:  uvx --with paho-mqtt pytest arm/"""
import asyncio
import json
import math
import time

import pytest

from arm_node import APPROACH_FACTOR, GRIP_RELIEVE, MIN_GRIP_Z_M, NORMAL_SPEED, ArmNode, FakeMover
from mat_frame import arm_to_mat, fit_base, jaw_yaws, mat_to_arm

# Arm base 300 mm along the mat's near edge, 50 mm in from it, facing mat +y (into the mat).
BASE = {"x_mm": 300.0, "y_mm": -50.0, "yaw_deg": 90.0}
DROP = {"x_mm": 150.0, "y_mm": 50.0}
POSES = {"rest": [0.1] * 8, "upright": [0.5] * 8, "handover": [0.2] * 8}
ARM = [1, 2, 3, 4, 5, 6, 7]


def make(closes=None, base=BASE, drop=DROP):
    mover = FakeMover(move_time_s=0.02)
    mover.closes = list(closes or [])
    node = ArmNode(mover, dict(POSES), lambda *a: None, clock=time.monotonic, base=base, drop_spot=drop)
    return node, mover


async def run(node, cmd):
    """Run one command while a fresh RUN keeps arriving, as the supervisor sends it."""
    node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
    node.on_message("arm/cmd", json.dumps(cmd).encode())
    while node.busy:
        node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
        await asyncio.sleep(0.01)


def pick(x=300.0, y=100.0, z=12.0, yaw=0.0):
    return {"action": "pick_at", "tool": "screwdriver", "x_mm": x, "y_mm": y, "z_mm": z, "yaw_deg": yaw, "speed": "normal"}


# ---- geometry ----
def test_mat_arm_round_trip():
    for p in [(300, 100, 12), (0, 0, 0), (554, 400, 30)]:
        back = arm_to_mat(*mat_to_arm(*p, BASE), BASE)
        assert all(abs(a - b) < 1e-9 for a, b in zip(back, p))


def test_mat_to_arm_axes():
    # 150 mm into the mat from the base = straight ahead of the arm; mat -x = arm's left (+y)
    assert mat_to_arm(300, 100, 0, BASE) == pytest.approx((0.15, 0.0, 0.0))
    assert mat_to_arm(250, -50, 0, BASE) == pytest.approx((0.0, 0.05, 0.0))


def test_jaws_open_across_the_tool():
    # tool along mat x = across the arm's forward direction (arm y): jaws open forward (0 deg)
    assert math.degrees(jaw_yaws(0.0, BASE)[0]) == pytest.approx(0.0, abs=1e-9)
    # tool along mat y = along the arm's forward direction: jaws open sideways
    assert abs(math.degrees(jaw_yaws(90.0, BASE)[0])) == pytest.approx(90.0)
    a, b = jaw_yaws(30.0, BASE)
    assert abs(a) <= abs(b) and abs(abs(a - b) - math.pi) < 1e-9


def test_fit_base_recovers_the_base():
    marks = [(0.0, 0.0), (554.0, 0.0), (554.0, 400.0), (0.0, 400.0)]
    pairs = [(m, mat_to_arm(*m, 0.0, BASE)[:2]) for m in marks]
    base, res = fit_base(pairs)
    assert base["x_mm"] == pytest.approx(300.0) and base["y_mm"] == pytest.approx(-50.0)
    assert base["yaw_deg"] == pytest.approx(90.0) and max(res) < 1e-6


def test_fit_base_needs_two_points():
    with pytest.raises(ValueError):
        fit_base([((0, 0), (0.1, 0.1))])


# ---- pick_at ----
def test_pick_sequence():
    async def go():
        node, mover = make()
        await run(node, pick())
        assert node.result == "ok", node.reason
        moves = [e for e in mover.log if e[0] == "move"]
        # up, open, above, down (slow), close (stalls on the tool), ease off, back up
        assert [sorted(m[1]) for m in moves] == [ARM, [8], ARM, ARM, [8], [8], ARM]
        assert moves[3][2] == int(NORMAL_SPEED * APPROACH_FACTOR)
        above, down = node.poses["_pick_above"], node.poses["_pick_down"]
        assert above[:2] == pytest.approx([0.15, 0.0]) and down[2] == pytest.approx(MIN_GRIP_Z_M)
        assert above[2] - down[2] == pytest.approx(0.05)
        assert mover.gripper_fraction() == pytest.approx(0.25 + GRIP_RELIEVE)   # eased off from 0.25
    asyncio.run(go())


def test_pick_retries_once_then_succeeds():
    async def go():
        node, mover = make(closes=["nothing", "tool"])
        await run(node, pick())
        assert node.result == "ok"
        closes = [e for e in mover.log if e[0] == "move" and e[1] == {8: 0.0}]
        assert len(closes) == 2
    asyncio.run(go())


def test_pick_fails_after_two_misses():
    async def go():
        node, mover = make(closes=["nothing", "nothing"])
        await run(node, pick())
        assert node.result == "fail" and "nothing in the jaws" in node.reason
    asyncio.run(go())


def test_out_of_reach_fails_before_moving():
    async def go():
        node, mover = make()
        await run(node, pick(x=300.0, y=350.0))   # 40 cm in front of the base
        assert node.result == "fail" and "out of reach" in node.reason
        assert not [e for e in mover.log if e[0] == "move"]
    asyncio.run(go())


def test_pick_without_base_fails_without_moving():
    async def go():
        node, mover = make(base=None)
        await run(node, pick())
        assert node.result == "fail" and "arm_base" in node.reason and mover.log == []
    asyncio.run(go())


def test_pick_with_missing_fields_fails():
    async def go():
        node, mover = make()
        await run(node, {"action": "pick_at", "x_mm": 1})
        assert node.result == "fail" and mover.log == []
    asyncio.run(go())


def test_stop_during_approach_holds():
    async def go():
        node, mover = make()
        mover.move_time_s = 0.3
        node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
        node.on_message("arm/cmd", json.dumps(pick()).encode())
        # keep RUN coming until the slow approach starts, then STOP
        while not any(e[0] == "move" and e[2] == int(NORMAL_SPEED * APPROACH_FACTOR) for e in mover.log):
            node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
            await asyncio.sleep(0.01)
        node.on_message("safety/state", json.dumps({"state": "STOP", "ts": time.time()}).encode())
        await node._task
        assert node.result == "fail" and ("hold",) in mover.log
    asyncio.run(go())


# ---- place_in_holder = put down at the drop spot ----
def test_place_at_drop_spot():
    async def go():
        node, mover = make()
        await run(node, {"action": "place_in_holder", "tool": "screwdriver"})
        assert node.result == "ok", node.reason
        moves = [e for e in mover.log if e[0] == "move"]
        # up, above the drop spot, down (slow), open, up, up to upright, home
        assert [sorted(m[1]) for m in moves] == [ARM, ARM, ARM, [8], ARM, ARM, ARM]
        assert node.poses["_place_down"][:2] == pytest.approx(list(mat_to_arm(150, 50, 0, BASE)[:2]))
    asyncio.run(go())


def test_place_without_drop_spot_fails():
    async def go():
        node, mover = make(drop=None)
        await run(node, {"action": "place_in_holder", "tool": "screwdriver"})
        assert node.result == "fail" and "drop_spot" in node.reason and mover.log == []
    asyncio.run(go())


def test_lower_approach_at_the_edge_of_reach():
    async def go():
        node, mover = make()
        real = mover.solve_tcp

        def no_high_hover(xyz, yaw, seed):   # like the real arm 24 cm out: can't hover above 40 mm
            return (None, "out of reach") if xyz[2] > 0.04 else real(xyz, yaw, seed)
        mover.solve_tcp = no_high_hover
        await run(node, pick())
        assert node.result == "ok", node.reason
        assert node.poses["_pick_above"][2] - node.poses["_pick_down"][2] == pytest.approx(0.025)
    asyncio.run(go())
