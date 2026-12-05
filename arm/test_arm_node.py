"""Tests for arm_node.py with a fake arm (no Station, no broker): python -m pytest arm/"""
import asyncio
import json
import time

import pytest

from arm_node import SLOW_FACTOR, NORMAL_SPEED, ArmNode, FakeMover, SafetyGate

POSES = {"rest": [0.1] * 8, "handover": [0.2] * 8, "above_screwdriver": [0.3] * 8, "in_screwdriver": [0.4] * 8}


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def make(move_time_s=0.2):
    published = []
    mover = FakeMover(move_time_s=move_time_s)
    node = ArmNode(mover, dict(POSES), lambda topic, p: published.append((topic, p)), clock=time.monotonic)
    return node, mover, published


def safety(node, state, ts=None):
    node.on_message("safety/state", json.dumps({"state": state, "ts": time.time() if ts is None else ts}).encode())


async def run_cmd(node, cmd):
    node.on_message("arm/cmd", json.dumps(cmd).encode())
    await node._task


# ---- the gate ----
def test_gate_closed_without_signal():
    assert not SafetyGate().allows(0.0)


@pytest.mark.parametrize("state,ok", [("RUN", True), ("SLOW", True), ("STOP", False), ("bogus", False)])
def test_gate_states(state, ok):
    g = SafetyGate()
    g.update({"state": state, "ts": 100.0}, now=1.0, wall_now=100.0)
    assert g.allows(1.1) is ok


def test_gate_goes_stale_after_300ms():
    g = SafetyGate()
    g.update({"state": "RUN", "ts": 100.0}, now=1.0, wall_now=100.0)
    assert g.allows(1.29)
    assert not g.allows(1.3)


def test_old_message_counts_as_stop():
    g = SafetyGate()
    g.update({"state": "RUN", "ts": 99.0}, now=1.0, wall_now=100.0)
    assert not g.allows(1.0)


def test_slow_factor():
    g = SafetyGate()
    g.update({"state": "SLOW", "ts": 1.0}, now=0, wall_now=1.0)
    assert g.speed_factor() == SLOW_FACTOR


# ---- the node ----
def test_no_move_without_safety():
    async def go():
        node, mover, pub = make()
        await run_cmd(node, {"action": "home"})
        assert node.result == "fail" and mover.log == []
        assert pub[-1][1]["result"] == "fail" and pub[-1][1]["busy"] is False
    asyncio.run(go())


def test_home_moves_to_rest():
    async def go():
        node, mover, _ = make()
        safety(node, "RUN")
        await run_cmd(node, {"action": "home"})
        assert node.result == "ok"
        kind, goals, speed = mover.log[0]
        assert kind == "move" and sorted(goals) == [1, 2, 3, 4, 5, 6, 7] and speed == NORMAL_SPEED
        assert goals[1] == POSES["rest"][0]
    asyncio.run(go())


def test_untaught_pose_fails_without_moving():
    async def go():
        node, mover, _ = make()
        safety(node, "RUN")
        await run_cmd(node, {"action": "pick_from_holder", "tool": "cutter"})
        assert node.result == "fail" and "above_cutter" in node.reason and mover.log == []
    asyncio.run(go())


def test_unknown_action_fails():
    async def go():
        node, mover, _ = make()
        safety(node, "RUN")
        await run_cmd(node, {"action": "pick_at", "x_mm": 1})
        assert node.result == "fail" and mover.log == []
    asyncio.run(go())


def test_stop_mid_move_holds_and_fails():
    async def go():
        node, mover, _ = make(move_time_s=1.0)
        safety(node, "RUN")
        node.on_message("arm/cmd", b'{"action": "go_handover"}')
        await asyncio.sleep(0.1)
        safety(node, "STOP")
        t0 = time.monotonic()
        await node._task
        assert time.monotonic() - t0 < 0.3
        assert ("hold",) in mover.log and node.result == "fail"
    asyncio.run(go())


def test_lost_signal_mid_move_holds():
    async def go():
        node, mover, _ = make(move_time_s=2.0)
        safety(node, "RUN")  # then nothing more: the signal stops arriving
        node.on_message("arm/cmd", b'{"action": "go_handover"}')
        t0 = time.monotonic()
        await node._task
        assert time.monotonic() - t0 < 0.5  # 300 ms stale + one watch period
        assert ("hold",) in mover.log and node.result == "fail"
    asyncio.run(go())


def test_slow_and_slow_request():
    async def go():
        node, mover, _ = make()
        safety(node, "SLOW")
        await run_cmd(node, {"action": "home"})
        assert mover.log[0][2] == int(NORMAL_SPEED * SLOW_FACTOR)
        safety(node, "RUN")
        await run_cmd(node, {"action": "home", "speed": "slow"})
        assert mover.log[-1][2] == int(NORMAL_SPEED * SLOW_FACTOR)
    asyncio.run(go())


def test_run_to_slow_mid_move_slows_down():
    async def go():
        node, mover, _ = make(move_time_s=0.25)
        safety(node, "RUN")
        node.on_message("arm/cmd", b'{"action": "home"}')
        await asyncio.sleep(0.1)
        safety(node, "SLOW")
        await node._task
        assert ("speed", int(NORMAL_SPEED * SLOW_FACTOR)) in mover.log and node.result == "ok"
    asyncio.run(go())


def test_pick_sequence_and_busy():
    async def go():
        node, mover, _ = make(move_time_s=0.05)
        safety(node, "RUN")
        node.on_message("arm/cmd", b'{"action": "pick_from_holder", "tool": "screwdriver"}')
        node.on_message("arm/cmd", b'{"action": "home"}')  # ignored while busy
        assert node.action == "pick_from_holder"
        while node.busy:
            safety(node, "RUN")
            await asyncio.sleep(0.02)
        moves = [sorted(e[1]) for e in mover.log if e[0] == "move"]
        assert moves == [[8], [1, 2, 3, 4, 5, 6, 7], [1, 2, 3, 4, 5, 6, 7], [8], [1, 2, 3, 4, 5, 6, 7]]
        assert node.result == "ok"
    asyncio.run(go())


def test_goto_only_when_allowed():
    async def go():
        node, mover, _ = make()
        safety(node, "RUN")
        await run_cmd(node, {"action": "goto", "pose": "handover"})
        assert node.result == "fail" and mover.log == []
        node.allow_goto = True
        safety(node, "RUN")
        await run_cmd(node, {"action": "goto", "pose": "handover"})
        assert node.result == "ok" and mover.log[0][1][1] == POSES["handover"][0]
    asyncio.run(go())
