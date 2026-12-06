"""Tests for arm_node.py with a fake arm (no Station, no broker): python -m pytest arm/"""
import asyncio
import json
import time

import pytest

from arm_node import GRIP_OPEN, JAW_CLOSE_TO, SPIN_MARGIN_RAD, DANCE_BASE_TURN, DANCE_CLIMB_SPEED, DANCE_KEYS, DANCE_SPEED, HOME_DOWN_FACTOR, SLOW_FACTOR, NORMAL_SPEED, ArmNode, FakeMover, SafetyGate

POSES = {"rest": [0.1] * 8, "handover": [0.2] * 8, "above_screwdriver": [0.3] * 8, "in_screwdriver": [0.4] * 8}


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def make(move_time_s=0.2):
    published = []
    mover = FakeMover(move_time_s=move_time_s)
    mover.angles = [0.0, 0.0, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0]   # the fake's tool point 200 mm up: no rise first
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
        assert node.result == "fail" and not [e for e in mover.log if not e[0].startswith("solve")]
        assert pub[-1][1]["result"] == "fail" and pub[-1][1]["busy"] is False
    asyncio.run(go())


def test_home_moves_to_rest():
    async def go():
        node, mover, _ = make(move_time_s=0.02)
        safety(node, "RUN")
        while True:
            safety(node, "RUN")
            if not node.busy and node.result:
                break
            if not node.busy:
                node.on_message("arm/cmd", b'{"action": "home"}')
            await asyncio.sleep(0.01)
        assert node.result == "ok", node.reason
        moves = [e for e in mover.log if e[0] == "move"]
        speeds = [m[2] for m in moves]
        assert speeds[-1] == int(NORMAL_SPEED * HOME_DOWN_FACTOR) and set(speeds[:-1]) == {NORMAL_SPEED}
        # across at 15 cm to above the rest spot, the wrist turns as at rest up there, then straight down
        top = next(i for i, m in enumerate(moves) if [m[1][k] for k in (1, 2)] == pytest.approx([0.1, 0.1]))
        assert all(m[1][3] == pytest.approx(0.15) for m in moves[:top + 1])
        assert moves[top + 1][1][3] == pytest.approx(0.15) and moves[top + 1][1][4] == POSES["rest"][3]
        down = [m[1][3] for m in moves[top + 1:-1]]
        assert down == sorted(down, reverse=True)
        assert all([m[1][k] for k in (1, 2)] == pytest.approx([0.1, 0.1]) for m in moves[top:-1])
        assert moves[-1][1][1] == POSES["rest"][0] and sorted(moves[-1][1]) == [1, 2, 3, 4, 5, 6, 7]
    asyncio.run(go())


def test_home_from_low_rises_straight_up_first_never_upright():
    async def go():
        node, mover, _ = make(move_time_s=0.02)
        node.poses["upright"] = [0.5] * 8
        mover.angles = [0.15, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0]   # tool point 10 mm up, out over the mat
        safety(node, "RUN")
        while True:
            safety(node, "RUN")
            if not node.busy and node.result:
                break
            if not node.busy:
                node.on_message("arm/cmd", b'{"action": "home"}')
            await asyncio.sleep(0.01)
        assert node.result == "ok", node.reason
        moves = [e[1] for e in mover.log if e[0] == "move"]
        assert 0.5 not in [m[1] for m in moves]                          # never upright
        rise = [m for m in moves if m[1] == pytest.approx(0.15)]
        assert len(rise) >= 2 and all(m[2] == 0.0 for m in rise)          # straight up where it was
        assert [m[3] for m in rise] == sorted(m[3] for m in rise)
    asyncio.run(go())


def test_home_skips_upright_when_already_home():
    async def go():
        node, mover, _ = make()
        node.poses["upright"] = [0.5] * 8
        mover.angles = list(POSES["rest"])
        safety(node, "RUN")
        await run_cmd(node, {"action": "home"})
        moves = [e[1][1] for e in mover.log if e[0] == "move"]
        assert node.result == "ok" and moves == [POSES["rest"][0]]
    asyncio.run(go())


def test_stop_on_the_way_up_holds_and_fails():
    async def go():
        node, mover, _ = make(move_time_s=0.3)
        node.poses["upright"] = [0.5] * 8
        safety(node, "RUN")
        node.on_message("arm/cmd", b'{"action": "home"}')
        await asyncio.sleep(0.1)
        safety(node, "STOP")
        await node._task
        assert ("hold",) in mover.log and node.result == "fail"
        assert len([e for e in mover.log if e[0] == "move"]) == 1   # never started down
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
        assert [e for e in mover.log if e[0] == "move"][0][2] == int(NORMAL_SPEED * SLOW_FACTOR)
        safety(node, "RUN")
        await run_cmd(node, {"action": "home", "speed": "slow"})
        assert [e for e in mover.log if e[0] == "move"][-1][2] == int(NORMAL_SPEED * SLOW_FACTOR)
    asyncio.run(go())


def test_run_to_slow_mid_move_slows_down():
    async def go():
        node, mover, _ = make(move_time_s=0.25)
        safety(node, "RUN")
        node.on_message("arm/cmd", b'{"action": "go_handover"}')   # (home is slow anyway)
        await asyncio.sleep(0.1)
        while node.busy:
            safety(node, "SLOW")
            await asyncio.sleep(0.05)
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


def test_upright_goes_straight_up_and_stays():
    async def go():
        node, mover, _ = make()
        node.poses["upright"] = [0.5] * 8
        safety(node, "RUN")
        await run_cmd(node, {"action": "upright"})
        assert node.result == "ok" and [e[1][1] for e in mover.log if e[0] == "move"] == [0.5]
    asyncio.run(go())


def test_upright_fails_when_not_taught():
    async def go():
        node, mover, _ = make()
        safety(node, "RUN")
        await run_cmd(node, {"action": "upright"})
        assert node.result == "fail" and "upright" in node.reason and mover.log == []
    asyncio.run(go())


def test_jaw_open_and_close():
    async def go():
        node, mover, _ = make()
        safety(node, "RUN")
        await run_cmd(node, {"action": "jaw_open"})
        safety(node, "RUN")
        await run_cmd(node, {"action": "jaw_close"})
        grips = [e[1][8] for e in mover.log if e[0] == "move"]
        assert node.result == "ok" and grips == [mover.gripper_angle(GRIP_OPEN), mover.gripper_angle(JAW_CLOSE_TO)]
    asyncio.run(go())


def test_wrist_spin_whole_range_and_back():
    async def go():
        node, mover, _ = make(move_time_s=0.05)
        mover.angles[6] = 0.3
        safety(node, "RUN")
        await run_cmd(node, {"action": "wrist_spin"})
        wrist = [e[1][7] for e in mover.log if e[0] == "move"]
        low, high = mover.joint_range(7)
        assert node.result == "ok" and wrist == [low + SPIN_MARGIN_RAD, high - SPIN_MARGIN_RAD, 0.3]
    asyncio.run(go())


def test_wrist_spin_from_home_lifts_first():
    async def go():
        node, mover, _ = make(move_time_s=0.05)
        node.poses["upright"] = [0.5] * 8
        mover.angles = list(POSES["rest"])
        safety(node, "RUN")
        await run_cmd(node, {"action": "wrist_spin"})
        moves = [e[1] for e in mover.log if e[0] == "move"]
        assert node.result == "ok" and moves[0][1] == 0.5 and moves[-1][7] == 0.5   # up, spin, back to upright's
    asyncio.run(go())


# ---- dance (A15) ----
UPRIGHT = [0.0, 0.0, -1.4, 0.0, 0.0, 0.0, 0.0, 1.0]


async def keep(node, stop, state="RUN"):
    while not stop.is_set():
        safety(node, state)
        await asyncio.sleep(0.02)


def dancer(move_time_s=0.01):
    node, mover, pub = make(move_time_s=move_time_s)
    node.poses["upright"] = list(UPRIGHT)
    node.dance_tempo = 0.02
    mover.angles = list(POSES["rest"])            # the dance starts only from home
    return node, mover, pub


async def dance(node, state="RUN"):
    stop = asyncio.Event()
    keeper = asyncio.ensure_future(keep(node, stop, state))
    await run_cmd(node, {"action": "dance"})
    stop.set(); await keeper


def streams(mover):
    return [(e[1], e[2]) for e in mover.log if e[0] == "stream"]


def test_dance_streams_every_keyframe_with_many_joints():
    async def go():
        node, mover, _ = dancer()
        mover.angles[7] = 0.7                     # jaws as they were before the dance
        await dance(node)
        assert node.result == "ok", node.reason
        st = streams(mover)
        assert len(st) == len(DANCE_KEYS)
        first_beat, first_off, _ = DANCE_KEYS[0]
        goals, speed = st[0]
        assert speed == DANCE_SPEED
        base = list(UPRIGHT); base[0] = DANCE_BASE_TURN
        assert all(abs(goals[m] - (base[m - 1] + first_off.get(m, 0.0))) < 1e-9 for m in range(1, 8))
        assert all(sum(1 for v in off.values() if v) >= 3 for _, off, _ in DANCE_KEYS)   # never one joint alone
        assert any(8 in g for g, _ in st)        # claps stream the jaws too
        moves = [e for e in mover.log if e[0] == "move"]
        assert moves[0][2] == DANCE_CLIMB_SPEED and moves[0][1][1] == DANCE_BASE_TURN    # climb, facing forward
        assert {8: 0.7} in [e[1] for e in moves]                                         # jaws restored
        assert moves[-1][1] == {i + 1: POSES["rest"][i] for i in range(7)}               # ends home
    asyncio.run(go())


def test_dance_needs_upright():
    async def go():
        node, mover, _ = make()
        safety(node, "RUN")
        await run_cmd(node, {"action": "dance"})
        assert node.result == "fail" and "upright" in node.reason and mover.log == []
    asyncio.run(go())


def test_dance_leaves_out_a_keyframe_that_collides():
    async def go():
        node, mover, _ = dancer()
        bad = DANCE_KEYS[-1][1]                   # the pose
        base = list(UPRIGHT); base[0] = DANCE_BASE_TURN
        bad_target = [a + bad.get(m + 1, 0.0) for m, a in enumerate(base)]
        mover.segment_problem = lambda a, b: "collides at the target" if b == bad_target else None
        await dance(node)
        assert node.result == "ok"
        assert len(streams(mover)) == len(DANCE_KEYS) - 1
    asyncio.run(go())


def test_stop_mid_dance_holds_and_fails():
    async def go():
        node, mover, _ = dancer()
        node.dance_tempo = 1.0                    # real beats, so we can stop it halfway
        stop = asyncio.Event()
        keeper = asyncio.ensure_future(keep(node, stop))
        node.on_message("arm/cmd", b'{"action": "dance"}')
        while len(streams(mover)) < 2:
            await asyncio.sleep(0.02)
        stop.set(); await keeper
        safety(node, "STOP")
        n = len(streams(mover))
        t0 = time.monotonic()
        await node._task
        assert time.monotonic() - t0 < 0.3
        assert ("hold",) in mover.log and node.result == "fail"
        assert len(streams(mover)) == n           # nothing more after the stop
    asyncio.run(go())


def test_dance_under_slow_streams_at_30_percent():
    async def go():
        node, mover, _ = dancer()
        await dance(node, "SLOW")
        assert node.result == "ok"
        assert {sp for _, sp in streams(mover)} == {int(DANCE_SPEED * SLOW_FACTOR)}
    asyncio.run(go())


# ---- arm/joints (status screen) ----
def test_joints_published_when_the_mover_has_points():
    async def go():
        node, mover, pub = make()
        mover.points = lambda: [[0.0, 0.0, 0.0], [0.0, 0.0, 0.05]]
        node.publish_joints()
        mover.points = lambda: (_ for _ in ()).throw(RuntimeError("station down"))
        node.publish_joints()                     # an error skips it, never raises
        mover.points = lambda: None
        node.publish_joints()
        joints = [p for t, p in pub if t == "arm/joints"]
        assert len(joints) == 1 and joints[0]["points"][1] == [0.0, 0.0, 0.05]
    asyncio.run(go())


def test_dance_only_from_home():
    async def go():
        node, mover, _ = dancer()
        mover.angles = list(POSES["handover"])
        await dance(node)
        assert node.result == "fail" and "home" in node.reason and mover.log == []
    asyncio.run(go())


# ---- release at the hand-over (orchestrator: a hand is under the tool) ----
def test_release_opens_the_jaws_only_at_the_handover_spot():
    async def go():
        node, mover, _ = make(move_time_s=0.02)
        safety(node, "RUN")
        await run_cmd(node, {"action": "go_handover", "release": True})      # at 0.0: not there
        assert node.result == "fail" and "hand-over" in node.reason and mover.log == []
        mover.angles = list(POSES["handover"])
        safety(node, "RUN")
        await run_cmd(node, {"action": "go_handover", "release": True})
        assert node.result == "ok"
        moves = [e for e in mover.log if e[0] == "move"]
        assert len(moves) == 1 and list(moves[0][1]) == [8]                  # the jaws only
        assert mover.gripper_fraction() == pytest.approx(GRIP_OPEN)
    asyncio.run(go())


def test_home_from_the_edge_of_reach_rises_as_high_as_it_can():
    async def go():
        node, mover, _ = make(move_time_s=0.02)
        mover.angles = [0.21, 0.0, 0.037, 0.0, 0.0, 0.0, 0.0, 0.0]
        real = mover.solve_tcp
        mover.solve_tcp = lambda xyz, yaw, seed: (None, "out of reach") if xyz[0] > 0.2 and xyz[2] > 0.06 else real(xyz, yaw, seed)
        steps = node._plan({"action": "home"})
        rise = [node.poses[n] for k, n in steps if n.startswith("_rise")]
        assert rise and rise[-1][2] == pytest.approx(0.06)
    asyncio.run(go())


def test_shoulder_that_stops_short_forward_gets_one_correction_back():
    async def go():
        node, mover, _ = make(move_time_s=0.02)
        real_move = mover.move
        sagged = {"n": 0}

        async def sagging_move(angles, speed, accel=10, via=False, **kw):
            r = await real_move(angles, speed, accel)
            if 2 in angles and sagged["n"] == 0:      # the first arm move: the shoulder leans 0.2 rad further
                sagged["n"] += 1
                mover.angles[1] += 0.2
            return r
        mover.move = sagging_move
        safety(node, "RUN")
        node.poses["p"] = [0.3, 0.5, 0.04, 0.3, 0.3, 0.3, 0.3, 0.0]      # fake tcp z = 40 mm: near the mat
        node.allow_goto = True
        await run_cmd(node, {"action": "goto", "pose": "p"})
        assert node.result == "ok", node.reason
        shoulder_goals = [e[1][2] for e in mover.log if e[0] == "move" and 2 in e[1]]
        assert shoulder_goals == [pytest.approx(0.5), pytest.approx(0.3)]   # goal, then back by the 0.2 it overshot
    asyncio.run(go())


def test_shoulder_overshoot_high_above_the_mat_is_left_alone():
    """Higher than SHOULDER_FIX_BELOW_M a few mm don't matter: no extra move (routes stuttered)."""
    async def go():
        node, mover, _ = make(move_time_s=0.02)
        real_move = mover.move

        async def sagging_move(angles, speed, accel=10, via=False, **kw):
            r = await real_move(angles, speed, accel)
            if 2 in angles:
                mover.angles[1] += 0.2
            return r
        mover.move = sagging_move
        safety(node, "RUN")
        node.poses["p"] = [0.3, 0.5, 0.3, 0.3, 0.3, 0.3, 0.3, 0.0]
        node.allow_goto = True
        await run_cmd(node, {"action": "goto", "pose": "p"})
        assert node.result == "ok", node.reason
        assert len([e for e in mover.log if e[0] == "move" and 2 in e[1]]) == 1
    asyncio.run(go())


def test_every_waypoint_is_a_full_stop_now():
    """FLOW off (Sun 6 Dec 07:40, the arm shook when new goals came mid-swing): every move stops and settles."""
    async def go():
        node, mover, _ = make(move_time_s=0.02)
        vias = []
        real_move = mover.move

        async def watch(angles, speed, accel=10, via=False, **kw):
            vias.append(via)
            return await real_move(angles, speed, accel)
        mover.move = watch
        safety(node, "RUN")
        for i in range(3):
            node.poses[f"_x{i}"] = [0.1 * i, 0.2, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0]
        node.busy = True
        await node._steps([("pose", "_x0"), ("pose", "_x1"), ("pose", "_x2"), ("slow_pose", "rest")], False)
        assert vias == [False, False, False, False]
    asyncio.run(go())


def test_route_waypoints_are_passed_through_and_the_end_settles(monkeypatch):
    """With FLOW on: planned waypoints followed by another pose go out as via moves; the last one settles."""
    import arm_node
    monkeypatch.setattr(arm_node, "FLOW", True)
    async def go():
        node, mover, _ = make(move_time_s=0.02)
        vias = []
        real_move = mover.move

        async def watch(angles, speed, accel=10, via=False, **kw):
            vias.append(via)
            return await real_move(angles, speed, accel)
        mover.move = watch
        safety(node, "RUN")
        for i in range(3):
            node.poses[f"_x{i}"] = [0.1 * i, 0.2, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0]
        node.busy = True
        await node._steps([("pose", "_x0"), ("pose", "_x1"), ("pose", "_x2"), ("slow_pose", "rest")], False)
        assert vias == [True, True, True, False]
    asyncio.run(go())


def test_every_motor_arrives_together():
    """Each motor's speed and acceleration scale with its turn, so the arm follows the planned joint path
    (one speed for all bent the way home down to the mat, Sun 6 Dec 06:22)."""
    import types
    pytest.importorskip("elrobot_ik")
    from elrobot_ik.station import registers as R
    steps = {1: 1000, 2: 2000, 3: 3000}
    bus = types.SimpleNamespace(motor=lambda m: types.SimpleNamespace(steps=steps[m]))
    import arm_node
    mover = arm_node.StationMover(types.SimpleNamespace(resolve=lambda s: bus), None, "X")
    cmds = mover.synced_drive_commands("X", {1: 1400, 2: 2100, 3: 3000}, 500, 40)
    speed = {w.motor_id: int.from_bytes(w.value, "little") for w in cmds[1].sync_write.motors}
    accel = {w.motor_id: w.value[0] for w in cmds[2].sync_write.motors}
    assert cmds[1].sync_write.address == R.ADDR_GOAL_SPEED and cmds[2].sync_write.address == R.ADDR_ACCEL
    assert speed == {1: 500, 2: 125, 3: arm_node.MIN_SYNC_SPEED}
    assert accel == {1: 40, 2: 10, 3: 1}


def test_thin_keeps_corners_and_drops_waypoints_on_a_straight_line():
    # a straight line up (5 waypoints) then across (3): one move up, one across; the corner stays
    node, mover, _ = make()
    mover.thin_routes = True
    up = [[0.15, 0.0, 0.08 + 0.02 * i] + [0.0] * 5 for i in range(1, 6)]          # 80 -> 180 mm
    across = [[0.15, 0.04 * i, 0.18] + [0.0] * 5 for i in range(1, 4)]
    for i, a in enumerate(up + across):
        node.poses[f"_w{i}"] = a
    steps = [("pose", f"_w{i}") for i in range(8)]
    out = node._thin([0.15, 0.0, 0.08] + [0.0] * 5, steps)
    assert out == [("pose", "_w4"), ("pose", "_w7")]


def test_thin_keeps_every_waypoint_near_the_table():
    # it follows the tool point, not the jaw tips: below THIN_LOW_Z_M nothing is dropped (07:05 Sun, tips in the mat)
    node, mover, _ = make()
    mover.thin_routes = True
    up = [[0.15, 0.0, 0.01 + 0.01 * i] + [0.0] * 5 for i in range(1, 6)]          # 10 -> 60 mm
    for i, a in enumerate(up):
        node.poses[f"_l{i}"] = a
    out = node._thin([0.15, 0.0, 0.01] + [0.0] * 5, [("pose", f"_l{i}") for i in range(5)])
    assert out == [("pose", f"_l{i}") for i in range(5)]


def test_thin_keeps_waypoints_where_one_move_would_bend_off_the_route():
    node, mover, _ = make()
    mover.tcp = lambda a: [a[0], a[1], a[2] - 1.0 * a[3] * (1 - a[3])]   # joint 4 halfway bends the tip down
    pts = [[0.15, 0.0, 0.08, t] + [0.0] * 4 for t in (0.25, 0.5, 0.75, 1.0)]
    for i, a in enumerate(pts):
        a[2] += 1.0 * a[3] * (1 - a[3])          # waypoints on the straight level line z = 80 mm
        node.poses[f"_b{i}"] = a
    out = node._thin([0.15, 0.0, 0.08, 0.0] + [0.0] * 4, [("pose", f"_b{i}") for i in range(4)])
    assert len(out) == 4                          # each joint move between them dips more than THIN_TOL_M


def test_a_safety_signal_gone_stale_while_planning_is_waited_for_not_refused():
    # 06:54 Sun: thinning blocked the loop ~1 s, the last RUN was stale at the first move: the fetch failed
    node, mover, _ = make()
    orig = node._thinned
    def slow_thinned(steps):
        time.sleep(0.4)                       # blocks the loop like the real thinning
        return orig(steps)
    node._thinned = slow_thinned
    async def go():
        safety(node, "RUN")
        async def keep_sending():
            while True:
                await asyncio.sleep(0.1)
                safety(node, "RUN")
        feeder = asyncio.create_task(keep_sending())
        await node._steps([("pose", "handover")], False)
        feeder.cancel()
    asyncio.run(go())
    assert mover.angles[:7] == POSES["handover"][:7]


def test_no_fresh_safety_signal_after_planning_still_refuses():
    from arm_node import StopMove
    node, mover, _ = make()
    async def go():
        safety(node, "RUN", ts=time.time())
        node.gate.received_at -= 1.0          # went stale, and no new message comes
        with pytest.raises(StopMove):
            await node._steps([("pose", "handover")], False)
    asyncio.run(go())
    assert mover.angles[:7] != POSES["handover"][:7]


def test_home_stops_just_above_the_taught_rest():
    # rest lies on the mat: going all the way pressed the jaws in and overloaded motor 4 (07:15 Sun)
    import arm_node
    node, mover, _ = make()
    mover.lift_home = True
    steps = node._home_steps()
    assert steps[-1] == ("slow_pose", "_home_up")
    up, rest = mover.tcp(node.poses["_home_up"]), mover.tcp(node.poses["rest"])
    assert up[2] - rest[2] == pytest.approx(arm_node.HOME_LIFT_M)
    assert up[:2] == pytest.approx(rest[:2])


def test_synced_speeds_keep_shoulder_and_elbow_at_the_old_pace():
    from arm_node import synced_speeds, HEAVY_SPEED_RATIO
    # shoulder turns the most: the whole move slows so it runs at the old share, others stay in proportion
    v = synced_speeds(975, {1: 0.5, 2: 1.0, 3: 0.2, 4: 0.1})
    assert v[2] == round(975 * HEAVY_SPEED_RATIO) and v[1] == round(975 * HEAVY_SPEED_RATIO * 0.5)
    # base and wrist only: full speed
    v = synced_speeds(975, {1: 1.0, 5: 0.4, 2: 0.0})
    assert v[1] == 975 and v[5] == 390
    # elbow turns a little: no slowdown needed
    v = synced_speeds(975, {6: 1.0, 3: 0.5})
    assert v[6] == 975 and v[3] == 488
