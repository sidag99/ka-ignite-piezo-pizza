"""ARCHIVED with arm/archive/piezo_close.py (Sun 6 Dec, delicate-grip): these test the piezo close, gone from arm_node.py. Not collected by pytest (file name).
pick_at with B's piezo pad (gripper/piezo): delicate tools stop closing on contact.
Fake arm, no Station, no broker:  uvx --with paho-mqtt pytest arm/"""
import asyncio
import json
import time

import pytest

from arm_node import NORMAL_SPEED, DELICATE_SQUEEZE, GRIP_OPEN, GRIP_RELIEVE, SQUEEZE_TEST, ArmNode, FakeMover, load_delicate_tools

BASE = {"x_mm": 300.0, "y_mm": -50.0, "yaw_deg": 90.0}
POSES = {"rest": [0.1] * 8, "upright": [0.5] * 8, "handover": [0.2] * 8}


def make(delicate=("lip_balm",), use_piezo=True):
    mover = FakeMover(move_time_s=0.4)       # slow enough to touch the jaws mid-close
    node = ArmNode(mover, dict(POSES), lambda *a: None, clock=time.monotonic, base=BASE,
                   delicate_tools=set(delicate), use_piezo=use_piezo)
    return node, mover


def pick(tool, **extra):
    return {"action": "pick_at", "tool": tool, "x_mm": 300.0, "y_mm": 100.0, "z_mm": 12.0, "yaw_deg": 0.0,
            "speed": "normal", **extra}


def is_close(e):
    return e[0] == "move" and e[1] == {8: 0.0}


async def run(node, mover, cmd, piezo=True, contact_after_s=None):
    """Run one command; RUN keeps arriving, gripper/piezo too (if piezo). contact_after_s: the pad
    reports contact that long after the jaws start closing."""
    send = lambda t, m: node.on_message(t, json.dumps({**m, "ts": time.time()}).encode())
    send("safety/state", {"state": "RUN"})
    node.on_message("arm/cmd", json.dumps(cmd).encode())
    close_seen = None
    while node.busy:
        send("safety/state", {"state": "RUN"})
        contact = False
        if close_seen is None and any(is_close(e) for e in mover.log):
            close_seen = time.monotonic()
        if contact_after_s is not None and close_seen is not None:
            contact = time.monotonic() - close_seen >= contact_after_s
        if piezo:
            send("gripper/piezo", {"level": 3000 if contact else 200, "contact": contact,
                                   "touch": False, "press": False})
        await asyncio.sleep(0.01)


def test_delicate_tool_stops_on_contact():
    async def go():
        node, mover = make()
        await run(node, mover, pick("lip_balm"), contact_after_s=0.25)
        assert node.result == "ok", node.reason
        i = next(i for i, e in enumerate(mover.log) if is_close(e))
        assert mover.log[i][2] < NORMAL_SPEED                # closes slower than normal
        assert mover.log[i + 1] == ("hold",)              # stopped on the contact
        squeeze = mover.log[i + 2]
        assert squeeze[0] == "move" and set(squeeze[1]) == {8}
        assert squeeze[1][8] == mover.gripper_angle(GRIP_OPEN - SQUEEZE_TEST)    # is it really the tool?
        settle = mover.log[i + 3]
        assert settle[1][8] == mover.gripper_angle(GRIP_OPEN - DELICATE_SQUEEZE)  # yes: a little in, no stall
        assert len([e for e in mover.log if is_close(e)]) == 1
    asyncio.run(go())


def test_contact_right_at_the_start_is_ignored():
    async def go():
        node, mover = make()
        node.on_message("gripper/piezo", json.dumps({"contact": True}).encode())   # e.g. from the way down
        await run(node, mover, pick("lip_balm"), contact_after_s=None)
        assert node.result == "ok"
        assert ("hold",) not in mover.log                 # no contact while closing: closed until it stalled
        assert mover.gripper_fraction() == pytest.approx(0.25 + GRIP_RELIEVE)   # stalled at 0.25, eased off as before
    asyncio.run(go())


def test_delicate_without_piezo_closes_as_before():
    async def go():
        node, mover = make()
        await run(node, mover, pick("lip_balm"), piezo=False)
        assert node.result == "ok"
        assert ("hold",) not in mover.log
        assert mover.gripper_fraction() == pytest.approx(0.25 + GRIP_RELIEVE)
    asyncio.run(go())


def test_normal_tool_ignores_the_piezo():
    async def go():
        node, mover = make()
        await run(node, mover, pick("screwdriver"), contact_after_s=0.25)
        assert node.result == "ok"
        assert ("hold",) not in mover.log
        assert mover.gripper_fraction() == pytest.approx(0.25 + GRIP_RELIEVE)
    asyncio.run(go())


def test_delicate_flag_in_the_command():
    async def go():
        node, mover = make(delicate=())
        await run(node, mover, pick("screwdriver", delicate=True), contact_after_s=0.25)
        assert node.result == "ok"
        assert ("hold",) in mover.log
    asyncio.run(go())


def test_delicate_tools_from_limits_json(tmp_path):
    f = tmp_path / "limits.json"
    f.write_text(json.dumps({"tools": {"lip_balm": {"stop_on_contact": True}, "cutter": {"limit_pct": 25}}}))
    assert load_delicate_tools(f) == {"lip_balm"}
    assert load_delicate_tools(tmp_path / "missing.json") == set()


def test_piezo_firing_on_nothing_is_caught():
    # the pad is a fail-safe, not a perfect sensor: a false contact stops the jaws on nothing. The squeeze right
    # after it closes freely, so the jaws close on; with nothing there at all the pick fails, never reports a tool
    async def go():
        node, mover = make()
        task = asyncio.ensure_future(run(node, mover, pick("lip_balm"), contact_after_s=0.25))
        while not task.done():
            if getattr(mover, "holding", False):
                mover.holding = False            # nothing really between the jaws
            await asyncio.sleep(0.005)
        await task
        assert node.result == "fail" and "closed freely" in node.reason
    asyncio.run(go())


def test_piezo_off_closes_delicate_tools_until_they_stall():
    async def go():
        node, mover = make(use_piezo=False)
        await run(node, mover, pick("lip_balm"), contact_after_s=0.25)
        assert node.result == "ok"
        assert ("hold",) not in mover.log
        assert mover.gripper_fraction() == pytest.approx(0.25 + GRIP_RELIEVE)
    asyncio.run(go())
