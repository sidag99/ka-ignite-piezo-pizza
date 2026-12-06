"""Tests for pick_at (A11, A13), the drop-spot put-down (A12) and the mat <-> arm geometry (A7).
Fake arm, no Station, no broker:  uvx --with paho-mqtt pytest arm/"""
import asyncio
import json
import math
import time

import pytest

from arm_node import APPROACH_FACTOR, GRIP_RELIEVE, LINE_STEP_M, MIN_GRIP_Z_M, NORMAL_SPEED, TRANSIT_Z_M, ArmNode, FakeMover
from mat_frame import arm_to_mat, fit_base, jaw_yaws, mat_to_arm

# Arm base 300 mm along the mat's near edge, 50 mm in from it, facing mat +y (into the mat).
BASE = {"x_mm": 300.0, "y_mm": -50.0, "yaw_deg": 90.0}
DROP = {"x_mm": 150.0, "y_mm": 50.0}
POSES = {"rest": [0.1] * 8, "upright": [0.5] * 8, "handover": [0.2] * 8}
ARM = [1, 2, 3, 4, 5, 6, 7]


def make(closes=None, base=BASE, drop=DROP):
    mover = FakeMover(move_time_s=0.02)
    mover.closes = list(closes or [])
    mover.angles = [0.0, 0.0, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0]   # the fake's tool point 200 mm up: no rise first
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


# ---- hover_at ----
def test_hover_stops_above_with_the_jaws_open():
    async def go():
        node, mover = make()
        await run(node, dict(pick(), action="hover_at"))
        assert node.result == "ok", node.reason
        moves = [e for e in mover.log if e[0] == "move"]
        # across at CLEAR_Z_M (4 steps from the start), open, down the line to above (no upright)
        assert [sorted(m[1]) for m in moves] == [ARM] * 4 + [[8]] + [ARM] * 6
        assert mover.current()[:7] == pytest.approx(node.poses["_pick_above"][:7])
    asyncio.run(go())


# ---- pick_at ----
def test_pick_sequence():
    async def go():
        node, mover = make()
        await run(node, pick())
        assert node.result == "ok", node.reason
        moves = [e for e in mover.log if e[0] == "move"]
        # across high (4), open, high, 5 down to above, 3 slowly down, close (stalls), ease off, 8 back up the line
        # ... then the squeeze test and easing off again
        assert [sorted(m[1]) for m in moves] == [ARM] * 4 + [[8]] + [ARM] * 9 + [[8], [8]] + [ARM] * 8 + [[8], [8]]
        assert {m[2] for m in moves[11:14]} == {int(NORMAL_SPEED * APPROACH_FACTOR)}
        above, down = node.poses["_pick_above"], node.poses["_pick_down"]
        assert above[:2] == pytest.approx([0.15, 0.0]) and down[2] == pytest.approx(MIN_GRIP_Z_M)
        assert above[2] - down[2] == pytest.approx(0.05)
        assert mover.current()[:3] == pytest.approx([0.15, 0.0, TRANSIT_Z_M[0]])   # ends high above the spot
        assert mover.gripper_fraction() == pytest.approx(0.25 + GRIP_RELIEVE)   # eased off from 0.25
    asyncio.run(go())


def test_way_down_is_a_vertical_line_from_high_up():
    async def go():
        node, mover = make()
        await run(node, pick())
        moves = [m for m in mover.log if m[0] == "move"]
        opened = next(i for i, m in enumerate(moves) if sorted(m[1]) == [8])
        arm_moves = [m[1] for m in moves[opened:] if sorted(m[1]) == ARM]          # after crossing over
        xs = {round(m[1], 6) for m in arm_moves}
        ys = {round(m[2], 6) for m in arm_moves}
        zs = [m[3] for m in arm_moves]
        assert xs == {0.15} and ys == {0.0}                       # never off the spot's vertical
        assert zs[0] == pytest.approx(TRANSIT_Z_M[0])             # crosses over high
        down = zs[:zs.index(min(zs)) + 1]
        assert all(0 < a - b <= LINE_STEP_M + 1e-9 for a, b in zip(down, down[1:]))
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
        # across high, down the line, open, back up, across high to above home, home
        kinds = [sorted(m[1]) for m in moves]
        assert kinds.count([8]) == 1 and all(k == ARM for k in kinds if k != [8])
        home = moves[kinds.index([8]) + 9:-1]      # after back up: across high to above home, then straight down
        top = next(i for i, m in enumerate(home) if [m[1][k] for k in (1, 2)] == pytest.approx([0.1, 0.1]))
        assert all(m[1][3] == pytest.approx(0.15) for m in home[:top + 1])                 # home crossing high
        assert [m[1][3] for m in home[top:]] == sorted((m[1][3] for m in home[top:]), reverse=True)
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
        mover.solve_high = lambda xyz, yaw, seed, *a: real(xyz, yaw, seed)   # crossing tilts the gripper: that still reaches
        await run(node, pick())
        assert node.result == "ok", node.reason
        assert node.poses["_pick_above"][2] - node.poses["_pick_down"][2] == pytest.approx(0.025)
    asyncio.run(go())


# ---- gripper-camera aim at _pick_above ----
async def run_with_camera(node, mover, cmd, tool_xy, sign=1.0):
    """Like run(), with a fake jaw_aim: the tool's offset across the jaws (jaw axis = arm x for tool yaw 0)."""
    node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
    node.on_message("arm/cmd", json.dumps(cmd).encode())
    while node.busy:
        now = mover.current()
        import arm_node
        off = sign * (tool_xy[0] - now[0]) * 1000.0 / arm_node.AIM_MM_PER_PX
        node.on_message("gripper/aim", json.dumps({"offset_px": off, "ts": time.time()}).encode())
        node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
        await asyncio.sleep(0.01)


def test_aim_moves_the_jaws_over_the_tool_before_going_down(monkeypatch):
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        await run_with_camera(node, mover, pick(), (0.168, 0.0))    # vision said 150 mm, tool really at 168
        assert node.result == "ok", node.reason
        down = node.poses["_pick_down"]
        assert down[0] == pytest.approx(0.168, abs=0.004) and down[1] == pytest.approx(0.0)
        downs = [m[1] for m in mover.log if m[0] == "move" and m[2] == int(NORMAL_SPEED * APPROACH_FACTOR)]
        assert all(abs(m[1] - down[0]) < 1e-9 for m in downs)         # the slow way down is on the new spot
        assert mover.current()[2] == pytest.approx(TRANSIT_Z_M[0])   # and back up high
    asyncio.run(go())


def test_aim_that_makes_it_worse_stops_before_going_down(monkeypatch):
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        await run_with_camera(node, mover, pick(), (0.160, 0.0), sign=-1.0)
        assert node.result == "fail" and "aim" in node.reason
        assert not [m for m in mover.log if m[0] == "move" and m[2] == int(NORMAL_SPEED * APPROACH_FACTOR)]
    asyncio.run(go())


def test_aim_refuses_a_tool_far_from_where_vision_saw_it(monkeypatch):
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        await run_with_camera(node, mover, pick(), (0.200, 0.0))
        assert node.result == "fail" and "40 mm" in node.reason
        assert not [m for m in mover.log if m[0] == "move" and m[2] == int(NORMAL_SPEED * APPROACH_FACTOR)]
    asyncio.run(go())


def test_aim_goes_for_the_strip_nearest_the_middle_not_the_biggest(monkeypatch):
    # 07:00-07:02 Sun: offset_px named a bigger strip 40+ mm off; the tool was the strip near the middle
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
        node.on_message("arm/cmd", json.dumps(pick()).encode())
        while node.busy:
            off = (0.156 - mover.current()[0]) * 1000.0 / arm_node.AIM_MM_PER_PX
            node.on_message("gripper/aim", json.dumps({"offset_px": 180.0, "groups": [[off, 30], [180.0, 90]],
                                                       "ts": time.time()}).encode())
            node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
            await asyncio.sleep(0.01)
        assert node.result == "ok", node.reason
        assert node.poses["_pick_down"][0] == pytest.approx(0.156, abs=0.004)
    asyncio.run(go())


def test_pick_from_low_rises_straight_up_then_crosses_high_never_upright():
    async def go():
        node, mover = make()
        mover.angles = [0.0, -0.15, 0.008, 0.0, 0.0, 0.0, 0.0, 0.0]   # resting beside the arm, jaws on the table
        await run(node, pick())
        assert node.result == "ok", node.reason
        arm = [m[1] for m in mover.log if m[0] == "move" and sorted(m[1]) == ARM]
        assert POSES["upright"][0] not in [m[1] for m in arm]
        rise = [m for m in arm if (m[1], m[2]) == (0.0, -0.15)]
        assert rise and [m[3] for m in rise] == sorted(m[3] for m in rise)        # straight up where it was
        assert rise[-1][3] == pytest.approx(0.15)
        over = arm[len(rise):arm.index(next(m for m in arm if (m[1], m[2]) == (0.15, 0.0)))]
        assert over and all(m[3] == pytest.approx(0.15) for m in over)              # across at 15 cm
    asyncio.run(go())


def test_jaws_stopped_on_the_tool_count_as_a_grip_even_on_timeout():
    async def go():
        node, mover = make()
        real = mover.move

        async def move(angles, speed, accel=10, via=False, **kw):
            r = await real(angles, speed, accel)
            return "timeout" if r == "stalled" else r
        mover.move = move
        await run(node, pick())
        assert node.result == "ok", node.reason
        assert len([e for e in mover.log if e[0] == "move" and e[1] == {8: 0.0}]) == 1
    asyncio.run(go())


# ---- gripper-camera hold check after the lift ----
async def run_with_hold_camera(node, mover, cmd, near_after_lift):
    """A fake jaw_aim that sees nothing to aim at, a 70 px wide tool between the jaws while they are low, and
    near_after_lift px once they are back up (the tool held: ~70; fell back to the mat: much narrower)."""
    node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
    node.on_message("arm/cmd", json.dumps(cmd).encode())
    while node.busy:
        z = mover.current()[2]
        near = 70 if z < 0.04 else near_after_lift
        node.on_message("gripper/aim", json.dumps({"offset_px": None, "near_px": near, "ts": time.time()}).encode())
        node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
        await asyncio.sleep(0.01)


def test_tool_still_seen_between_the_jaws_after_the_lift_is_ok(monkeypatch):
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        await run_with_hold_camera(node, mover, pick(), 66)
        assert node.result == "ok", node.reason
    asyncio.run(go())


def test_camera_alone_does_not_fail_a_pick_the_jaws_still_hold(monkeypatch):
    # the squeeze decides: a tool lying just under empty jaws can look as wide as one held, so the camera only logs
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        await run_with_hold_camera(node, mover, pick(), 30)
        assert node.result == "ok", node.reason
    asyncio.run(go())


def test_no_gripper_camera_trusts_the_jaws():
    async def go():
        node, mover = make()
        await run(node, pick())
        assert node.result == "ok", node.reason
    asyncio.run(go())


# ---- two-armed tools: grip one handle ----
def cutter(y_handles_from=None, side=1.0, half_gap=lambda d: 0.022):
    """A fake jaw_aim over a cutter whose middle vision saw at arm (150, 0) mm, lying along arm y. Where the jaws
    are more than 20 mm along it on `side`, the camera sees two handle strips half_gap(d) m either side; elsewhere one
    strip (the head). Strip offsets in px across the jaws (arm x)."""
    import arm_node

    def strips(now):
        d = side * now[1]
        xs = [0.150 - half_gap(d), 0.150 + half_gap(d)] if y_handles_from is not None and d > y_handles_from else [0.150]
        g = [[(x - now[0]) * 1000.0 / arm_node.AIM_MM_PER_PX, 40] for x in xs]
        return {"offset_px": min(g, key=lambda k: -k[1])[0], "groups": g, "near_px": 0}
    return strips


async def run_over(node, mover, cmd, view):
    node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
    node.on_message("arm/cmd", json.dumps(cmd).encode())
    while node.busy:
        msg = dict(view(mover.current()), ts=time.time())
        node.on_message("gripper/aim", json.dumps(msg).encode())
        node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
        await asyncio.sleep(0.01)


def pick_cutter():
    return dict(pick(), tool="cutter")


def test_cutter_is_gripped_by_one_handle_at_the_end_where_they_lie_apart(monkeypatch):
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        await run_over(node, mover, pick_cutter(), cutter(0.02))
        assert node.result == "ok", node.reason
        down = node.poses["_pick_down"]
        assert down[1] == pytest.approx(0.25 * 0.129)    # along the tool, toward the handles: the middle of one
        assert abs(down[0] - 0.150) == pytest.approx(0.022, abs=0.004)  # on one handle, not between them
    asyncio.run(go())


def test_cutter_handles_the_other_way_are_found_on_the_second_look(monkeypatch):
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        await run_over(node, mover, pick_cutter(), cutter(0.02, side=-1.0))
        assert node.result == "ok", node.reason
        down = node.poses["_pick_down"]
        assert down[1] == pytest.approx(-0.25 * 0.129)
        assert abs(down[0] - 0.150) == pytest.approx(0.022, abs=0.004)
    asyncio.run(go())


def test_handles_seen_too_close_look_further_out(monkeypatch):
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        await run_over(node, mover, pick_cutter(), cutter(0.02, half_gap=lambda d: 0.015 if d < 0.035 else 0.024))
        assert node.result == "ok", node.reason
        down = node.poses["_pick_down"]
        assert down[1] == pytest.approx(0.30 * 0.129)    # a little further, never the very end
        assert abs(down[0] - 0.150) == pytest.approx(0.024, abs=0.004)
    asyncio.run(go())


def test_no_two_handles_seen_grips_the_middle(monkeypatch):
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        await run_over(node, mover, pick_cutter(), cutter(None))
        assert node.result == "ok", node.reason
        down = node.poses["_pick_down"]
        assert down[0] == pytest.approx(0.150, abs=0.004) and down[1] == pytest.approx(0.0)
    asyncio.run(go())


def test_screwdriver_never_looks_for_handles(monkeypatch):
    import arm_node
    monkeypatch.setattr(arm_node, "AIM_SETTLE_S", 0.05)
    async def go():
        node, mover = make()
        await run_over(node, mover, pick(), cutter(0.02))
        assert node.result == "ok", node.reason
        assert node.poses["_pick_down"][1] == pytest.approx(0.0)
    asyncio.run(go())


# ---- 15 cm over the mat when crossing; never waiting below 3 cm ----
def test_hand_over_after_a_pick_crosses_at_15_cm():
    async def go():
        node, mover = make()
        real = mover.solve_tcp
        mover.solve_high = lambda xyz, yaw, seed, *a: real(xyz, yaw, seed)       # tilted: reaches 15 cm
        mover.solve_tcp = lambda xyz, yaw, seed: (None, "out of reach") if xyz[2] > 0.09 else real(xyz, yaw, seed)
        await run(node, pick())                                               # straight down only from 90 mm
        n = len(mover.log)
        await run(node, {"action": "go_handover"})
        assert node.result == "ok", node.reason
        arm = [m[1] for m in mover.log[n:] if m[0] == "move" and sorted(m[1]) == ARM]
        assert arm[-1] == {k: v for k, v in zip(range(1, 8), POSES["handover"][:7])}
        rise = [m for m in arm if abs(m[1] - 0.15) < 1e-9 and abs(m[2]) < 1e-9]
        assert len(rise) >= 2 and [m[3] for m in rise] == sorted(m[3] for m in rise) and rise[-1][3] == pytest.approx(0.15)
        assert all(m[3] == pytest.approx(0.15) for m in arm[len(rise):-1])          # across high
    asyncio.run(go())


def test_crossing_lower_only_when_15_cm_does_not_solve():
    async def go():
        node, mover = make()
        real = mover.solve_high
        mover.solve_high = lambda xyz, yaw, seed, *a: (None, "out of reach") if xyz[2] > 0.125 else real(xyz, yaw, seed)
        await run(node, pick())
        assert node.result == "ok", node.reason
        assert node.poses["_xp0"][2] == pytest.approx(0.12)
    asyncio.run(go())


def test_never_waits_lower_than_3_cm_over_the_mat():
    async def go():
        node, mover = make()
        real = mover.solve_tcp
        mover.solve_high = lambda xyz, yaw, seed, *a: real(xyz, yaw, seed)
        mover.solve_tcp = lambda xyz, yaw, seed: (None, "out of reach") if xyz[2] > 0.035 else real(xyz, yaw, seed)
        await run(node, pick(z=0.0))        # grip at 8 mm: 25 mm above it would be 33 mm, 35 mm above 43 (too high)
        assert node.result == "ok", node.reason
        assert node.poses["_pick_above"][2] >= 0.03
        mover.solve_tcp = lambda xyz, yaw, seed: (None, "out of reach") if xyz[2] > 0.029 else real(xyz, yaw, seed)
        await run(node, pick(z=0.0))
        assert node.result == "fail"                                   # rather than hover lower
    asyncio.run(go())


# ---- squeeze test after the lift ----
def test_tool_that_fell_on_the_way_up_fails_the_squeeze_test():
    async def go():
        node, mover = make()
        node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
        node.on_message("arm/cmd", json.dumps(pick()).encode())
        while node.busy:
            if getattr(mover, "holding", False) and mover.current()[2] > 0.1:
                mover.holding = False                       # slipped out on the way up
            node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
            await asyncio.sleep(0.01)
        assert node.result == "fail" and "closed freely" in node.reason
    asyncio.run(go())


def test_squeeze_stopped_by_the_tool_eases_off_and_goes_on():
    async def go():
        node, mover = make()
        await run(node, pick())
        assert node.result == "ok", node.reason
        grips = [m[1][8] for m in mover.log if m[0] == "move" and sorted(m[1]) == [8]]
        assert grips[-2] < grips[-1]                                   # squeezed, then eased off
        assert mover.gripper_fraction() == pytest.approx(0.25 + GRIP_RELIEVE)
    asyncio.run(go())


# ---- the jaw tips never below the table ----
class SaggingMover(FakeMover):
    """The shoulder (motor 2) stops 0.2 rad forward of its goal once, on the move down to the grip; leaning
    forward drops the tip 50 mm per rad."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.sagged = False

    def tcp(self, angles=None):
        a = angles if angles is not None else self.angles
        return [a[0], 0.0, a[2] - 0.05 * a[1]]

    async def move(self, angles, speed, accel=None, via=False, **kw):
        r = await super().move(angles, speed) if accel is None else await super().move(angles, speed, accel)
        if 2 in angles and angles.get(3, 1.0) < 0.009 and not self.sagged:
            self.sagged = True
            self.angles[1] += 0.2                  # tip 10 mm lower: 8 -> -2 mm
        return r


def test_tips_sunk_below_the_table_are_eased_back_up():
    import arm_node
    async def go():
        node, _ = make()
        mover = SaggingMover(move_time_s=0.02)
        mover.angles = [0.0, 0.0, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0]
        node.mover = mover
        node.SHOULDER_SETTLE_RAD = None
        old = arm_node.SHOULDER_SETTLE_RAD
        arm_node.SHOULDER_SETTLE_RAD = 10.0              # only the tip guard acts here
        try:
            await run(node, pick(y=100.0))
        finally:
            arm_node.SHOULDER_SETTLE_RAD = old
        assert node.result == "ok", node.reason
        assert mover.sagged
        nudges = [m for m in mover.log if m[0] == "move" and m[2] == int(NORMAL_SPEED * APPROACH_FACTOR)
                  and sorted(m[1]) == ARM and m[1][3] < 0.009]
        assert len(nudges) >= 4                          # 3 slow steps down + ease-backs of the shoulder
    asyncio.run(go())


def test_a_move_aiming_below_the_table_is_refused():
    async def go():
        node, mover = make()
        node.on_message("safety/state", json.dumps({"state": "RUN", "ts": time.time()}).encode())
        import arm_node
        with pytest.raises(arm_node.StopMove, match="below the table"):
            await node._drive({1: 0.15, 2: 0.0, 3: -0.002, 4: 0.0, 5: 0.0, 6: 0.0, 7: 0.0}, False)
        assert not [m for m in mover.log if m[0] == "move"]
    asyncio.run(go())


def test_a_gripper_lying_on_its_side_lifts_as_it_lies_before_it_turns():
    import arm_node
    async def go():
        node, mover = make()
        mover.sideways = True                                         # like rest: not pointing down
        mover.angles = [0.0, -0.15, 0.008, 0.0, 0.0, 0.0, 0.0, 0.0]
        await run(node, pick())
        assert node.result == "ok", node.reason
        likes = [e[1][2] for e in mover.log if e[0] == "solve_like"]
        assert likes and max(likes) == pytest.approx(arm_node.TURN_Z_M) and likes == sorted(likes)
    asyncio.run(go())
