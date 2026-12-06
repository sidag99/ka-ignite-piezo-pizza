"""Tests for orchestrator.py with a fake arm, gripper and camera (no broker): pytest orchestrator/"""
import asyncio
import json
import time

from orchestrator import Orchestrator

CUTTER = {"id": "cutter", "x_mm": 320.0, "y_mm": 210.0, "z_mm": 8.0, "yaw_deg": 35.0, "conf": 0.9}


class World:
    """Answers arm/cmd like arm_node.py: busy, then a result. fail_on = actions that fail."""

    def __init__(self, fail_on=(), ignore=(), move_s=0.05, gripper=True, **orch_kw):
        self.fail_on, self.ignore, self.move_s = set(fail_on), set(ignore), move_s
        self.gripper = gripper  # B's node sends gripper/state
        self.holding = True
        self.sent = []      # (topic, payload) the orchestrator published
        kw = dict(start_timeout=0.3, step_timeout=1.0, remind_s=0.2, give_up_s=10.0)
        kw.update(orch_kw)
        self.orch = Orchestrator(self.publish, **kw)

    def publish(self, topic, payload):
        self.sent.append((topic, payload))
        if topic == "arm/cmd" and payload["action"] not in self.ignore:
            asyncio.get_running_loop().create_task(self.move(payload["action"]))

    async def move(self, action):
        self.status(True, action, None)
        await asyncio.sleep(self.move_s)
        self.status(False, action, "fail" if action in self.fail_on else "ok")

    def status(self, busy, action, result):
        self.msg("arm/status", busy=busy, action=action, result=result, ts=time.time())

    def msg(self, topic, **payload):
        self.orch.on_message(topic, json.dumps(payload).encode())

    def safe(self, state="RUN"):
        self.msg("safety/state", state=state, reason=None, ts=time.time())
        if self.gripper:
            self.msg("gripper/state", pos_pct=40.0, load_pct=30.0, holding=self.holding, tug=False, ts=time.time())

    def take(self):
        """The person pulls the tool out of the gripper."""
        self.holding = False
        self.msg("gripper/state", pos_pct=90.0, load_pct=0.0, holding=False, tug=True, ts=time.time())

    def see(self, *tools):
        self.msg("vision/tools", tools=list(tools), ts=time.time())

    def arm_cmds(self):
        return [p["action"] for t, p in self.sent if t == "arm/cmd"]

    def said(self):
        return [p["text"] for t, p in self.sent if t == "ui/say"]

    async def settle(self, s=0.3):
        """Let the job run for s seconds, keeping safety fresh."""
        end = time.monotonic() + s
        while time.monotonic() < end:
            self.safe()
            await asyncio.sleep(0.02)


def run(coro):
    return asyncio.run(coro)


def test_fetch_full_flow():
    async def go():
        w = World()
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.4)
        assert w.arm_cmds() == ["pick_at", "go_handover"]
        pick = next(p for t, p in w.sent if t == "arm/cmd")
        assert (pick["x_mm"], pick["y_mm"], pick["z_mm"], pick["yaw_deg"]) == (320.0, 210.0, 8.0, 35.0)
        assert ("gripper/cmd", {"action": "release_on_tug"}) in w.sent
        assert any("Please take the cutter" in s for s in w.said())   # reminder while nobody takes it
        w.take()
        await w.settle(0.3)
        assert w.arm_cmds() == ["pick_at", "go_handover", "home"]
        assert "Here you go." in w.said()
        assert not w.orch.busy()
    run(go())


def test_handover_trip_normal_speed():
    async def go():
        w = World()
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.3)
        hand = [p for t, p in w.sent if t == "arm/cmd" and p["action"] == "go_handover"]
        assert hand and hand[0]["speed"] == "normal"
    run(go())


def test_tool_not_seen():
    async def go():
        w = World()
        w.safe(); w.see()
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.3)
        assert "I can't see the cutter." in w.said()
        assert w.arm_cmds() == ["home"]
    run(go())


def test_old_camera_view_counts_as_not_seen():
    async def go():
        w = World()
        w.safe(); w.see(CUTTER)
        w.orch.tools_at -= 5
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.3)
        assert "pick_at" not in w.arm_cmds()
    run(go())


def test_pick_fails_then_home():
    async def go():
        w = World(fail_on={"pick_at"})
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.4)
        assert w.arm_cmds() == ["pick_at", "home"]
        assert "I couldn't pick up the cutter." in w.said()
    run(go())


def test_arm_does_not_answer():
    async def go():
        w = World(ignore={"pick_at"})
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.6)
        assert w.arm_cmds()[:2] == ["pick_at", "home"]
        assert "I couldn't pick up the cutter." in w.said()
    run(go())


def test_old_result_is_not_taken_for_new_one():
    async def go():
        w = World(ignore={"pick_at"})
        w.safe(); w.see(CUTTER)
        w.msg("arm/status", busy=False, action="pick_at", result="ok", ts=time.time() - 10)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.6)
        assert "go_handover" not in w.arm_cmds()
    run(go())


def test_no_fetch_while_stopped():
    async def go():
        w = World()
        w.safe("STOP"); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await asyncio.sleep(0.1)
        assert w.arm_cmds() == []
        assert "The stop is on. Press RESUME first." in w.said()
    run(go())


def test_no_fetch_when_safety_signal_old():
    async def go():
        w = World()
        w.safe(); w.see(CUTTER)
        w.orch.safety_at -= 1
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await asyncio.sleep(0.1)
        assert w.arm_cmds() == []
    run(go())


def test_home_cancels_job():
    async def go():
        w = World()
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.3)             # waiting at the hand-over
        w.msg("voice/intent", intent="home", tool=None)
        await w.settle(0.3)
        assert w.arm_cmds()[-1] == "home"
        assert not w.orch.busy()
        w.take()
        await w.settle(0.2)
        assert "Here you go." not in w.said()
    run(go())


def test_second_fetch_while_busy_is_refused():
    async def go():
        w = World()
        w.safe(); w.see(CUTTER, dict(CUTTER, id="screwdriver"))
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.1)
        w.msg("voice/intent", intent="fetch", tool="screwdriver")
        await w.settle(0.1)
        assert any(s.startswith("Busy with the fetch cutter") for s in w.said())
        assert sum(1 for t, p in w.sent if t == "arm/cmd" and p.get("tool") == "screwdriver") == 0
    run(go())


def test_home_waits_for_safety():
    async def go():
        w = World()
        w.safe("STOP")
        w.msg("voice/intent", intent="home", tool=None)
        await asyncio.sleep(0.2)
        assert w.arm_cmds() == []
        await w.settle(0.2)
        assert w.arm_cmds() == ["home"]
    run(go())


def test_not_ready_intents_and_unknown_tool():
    async def go():
        w = World()
        w.safe()
        w.msg("voice/intent", intent="tidy", tool=None)
        w.msg("voice/intent", intent="fetch", tool="hammer")
        await asyncio.sleep(0.05)
        assert w.arm_cmds() == []
        assert w.said() == ["I don't know where to put the tools yet.", "Sorry, which tool?"]
    run(go())


def test_pliers_name_for_tool3():
    async def go():
        w = World()
        w.safe(); w.see()
        w.msg("voice/intent", intent="fetch", tool="tool3")
        await w.settle(0.2)
        assert "I can't see the pliers." in w.said()
    run(go())


def test_new_items_are_known_and_spoken_by_name():
    async def go():
        w = World()
        w.safe(); w.see()
        w.msg("voice/intent", intent="fetch", tool="lip_balm")
        await w.settle(0.2)
        assert "I can't see the lip balm." in w.said()
    run(go())


# ---- gripper missing, nobody takes it ----

DROP = {"x_mm": 50.0, "y_mm": 50.0, "radius_mm": 60.0}
SCREWDRIVER = dict(CUTTER, id="screwdriver", x_mm=200.0, y_mm=100.0)
IN_DROP = dict(CUTTER, id="tool3", x_mm=60.0, y_mm=40.0)


def test_no_fetch_without_gripper():
    async def go():
        w = World(gripper=False)
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await asyncio.sleep(0.05)
        assert w.arm_cmds() == []
        assert "The gripper isn't connected, so I can't hand tools over." in w.said()
    run(go())


def test_no_gripper_flag_fetches_anyway_and_gives_up():
    async def go():
        w = World(gripper=False, require_gripper=False, give_up_s=0.3)
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.8)
        assert w.arm_cmds() == ["pick_at", "go_handover", "home"]
        assert "Nobody took the cutter. I'll keep hold of it." in w.said()
    run(go())


def test_gripper_goes_quiet_during_handover():
    async def go():
        w = World()
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.25)           # at the hand-over
        w.gripper = False              # B's node stops
        await w.settle(1.4)
        assert w.arm_cmds() == ["pick_at", "go_handover", "home"]
        assert "The gripper stopped answering. I'll keep hold of the cutter." in w.said()
        assert "Here you go." not in w.said()
    run(go())


def test_nobody_takes_it_puts_it_at_drop_spot():
    async def go():
        w = World(give_up_s=0.3, drop_spot=DROP)
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.8)
        assert w.arm_cmds() == ["pick_at", "go_handover", "place_in_holder", "home"]
        assert "Nobody took the cutter. I'll put it down." in w.said()
    run(go())


def test_tool_in_drop_spot_is_not_fetched():
    async def go():
        w = World(drop_spot=DROP)
        w.safe(); w.see(dict(CUTTER, x_mm=55.0, y_mm=45.0))
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.2)
        assert "I can't see the cutter." in w.said()
    run(go())


# ---- tidy ----

async def tidy_world(*tools, **kw):
    w = World(drop_spot=DROP, **kw)
    w.safe(); w.see(*tools)
    w.msg("voice/intent", intent="tidy", tool=None)
    end = time.monotonic() + 1.5
    while time.monotonic() < end and (w.orch.busy() or not w.arm_cmds()):
        w.safe(); w.see(*tools)        # the camera keeps seeing them (a fake camera doesn't move tools)
        await asyncio.sleep(0.02)
    return w


def test_tidy_puts_each_loose_tool_away_once():
    async def go():
        w = await tidy_world(CUTTER, SCREWDRIVER, IN_DROP)
        assert w.arm_cmds() == ["pick_at", "place_in_holder", "pick_at", "place_in_holder", "home"]
        tools = [p.get("tool") for t, p in w.sent if t == "arm/cmd" and p["action"] == "pick_at"]
        assert sorted(tools) == ["cutter", "screwdriver"]       # tool3 already lies in the drop spot
        assert "All tidy." in w.said()
    run(go())


def test_tidy_gives_up_after_two_failed_picks():
    async def go():
        w = await tidy_world(CUTTER, fail_on={"pick_at"})
        assert w.arm_cmds() == ["pick_at", "pick_at", "home"]
        assert "I couldn't pick up the cutter, please put it back." in w.said()
        assert "Nothing to tidy." in w.said()
    run(go())


def test_tidy_nothing_loose():
    async def go():
        w = await tidy_world(IN_DROP)
        assert w.arm_cmds() == ["home"]
        assert "Nothing to tidy." in w.said()
    run(go())


def test_no_tidy_while_stopped():
    async def go():
        w = World(drop_spot=DROP)
        w.safe("STOP"); w.see(CUTTER)
        w.msg("voice/intent", intent="tidy", tool=None)
        await asyncio.sleep(0.05)
        assert w.arm_cmds() == []
        assert "The stop is on. Press RESUME first." in w.said()
    run(go())


# ---- dance ----

def test_dance_then_home():
    async def go():
        w = World()
        w.safe()
        w.msg("voice/intent", intent="dance", tool=None)
        await w.settle(0.4)
        assert w.arm_cmds() == ["dance", "home"]
        assert "Let's dance!" in w.said()
        assert not w.orch.busy()
    run(go())


def test_dance_fails_says_so_and_goes_home():
    async def go():
        w = World(fail_on={"dance"})
        w.safe()
        w.msg("voice/intent", intent="dance", tool=None)
        await w.settle(0.4)
        assert w.arm_cmds() == ["dance", "home"]
        assert "I can't dance right now." in w.said()
    run(go())


def test_upright_stands_up_and_stays():
    async def go():
        w = World()
        w.safe()
        w.msg("voice/intent", intent="upright", tool=None)
        await w.settle(0.4)
        assert w.arm_cmds() == ["upright"]          # no home afterwards: it stays up
        assert "Standing up." in w.said() and not w.orch.busy()
    run(go())


def test_jaw_and_wrist_actions_pass_through():
    async def go():
        w = World()
        w.safe()
        for intent in ("jaw_open", "jaw_close", "wrist_spin"):
            w.msg("voice/intent", intent=intent, tool=None)
            await w.settle(0.3)
        assert w.arm_cmds() == ["jaw_open", "jaw_close", "wrist_spin"]
        assert "Turning the wrist." in w.said() and not w.orch.busy()
    run(go())


def test_no_upright_while_stopped():
    async def go():
        w = World()
        w.msg("voice/intent", intent="upright", tool=None)
        await w.settle(0.3)
        assert w.arm_cmds() == [] and "The stop is on. Press RESUME first." in w.said()
    run(go())


def test_no_dance_while_stopped_or_busy():
    async def go():
        w = World()
        w.safe("STOP")
        w.msg("voice/intent", intent="dance", tool=None)
        await asyncio.sleep(0.05)
        assert w.arm_cmds() == [] and "The stop is on. Press RESUME first." in w.said()
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.02)
        w.msg("voice/intent", intent="dance", tool=None)
        await w.settle(0.05)
        assert "dance" not in w.arm_cmds()
        assert any(t.startswith("Busy with the fetch cutter") for t in w.said())
    run(go())


def test_no_dance_while_holding_a_tool():
    async def go():
        w = World(gripper=False, require_gripper=False, give_up_s=0.2)
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.7)                       # nobody took it: home, still holding it
        assert "Nobody took the cutter. I'll keep hold of it." in w.said()
        w.msg("voice/intent", intent="dance", tool=None)
        await w.settle(0.05)
        assert "dance" not in w.arm_cmds() and "Put the tool back first." in w.said()
    run(go())


BASE = {"x_mm": 306.6, "y_mm": 491.0}   # the measured arm base (Sat 5 Dec)
NEAR = {"id": "screwdriver", "x_mm": 330.0, "y_mm": 330.0, "z_mm": 8.0, "yaw_deg": 0.0, "conf": 0.9}   # 16 cm out
FAR = {"id": "cutter", "x_mm": 372.0, "y_mm": 165.0, "z_mm": 8.0, "yaw_deg": 90.0, "conf": 0.9}      # 33 cm out


def test_fetch_too_far_asks_to_move_it():
    async def go():
        w = World(arm_base=BASE)
        w.safe(); w.see(FAR)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.3)
        assert "pick_at" not in w.arm_cmds()
        assert any("too far" in s for s in w.said())
    run(go())


def test_fetch_within_reach_picks():
    async def go():
        w = World(arm_base=BASE)
        w.safe(); w.see(NEAR)
        w.msg("voice/intent", intent="fetch", tool="screwdriver")
        await w.settle(0.3)
        assert w.arm_cmds()[:1] == ["pick_at"]
    run(go())


def test_tidy_skips_a_tool_out_of_reach():
    async def go():
        w = World(arm_base=BASE, drop_spot={"x_mm": 450.0, "y_mm": 400.0, "radius_mm": 40.0})
        w.safe(); w.see(FAR, NEAR)
        w.msg("voice/intent", intent="tidy")
        for _ in range(20):
            w.see(FAR, NEAR)
            await w.settle(0.1)
        picks = [p["tool"] for t, p in w.sent if t == "arm/cmd" and p["action"] == "pick_at"]
        assert picks == ["screwdriver"]
        assert any("cutter is too far" in s for s in w.said())
    run(go())


# ---- a hand under the tool at the hand-over (handover/hand) ----
async def hold_hand(w, s, present=True):
    end = time.monotonic() + s
    while time.monotonic() < end:
        w.safe()
        w.msg("handover/hand", present=present, cameras=["gripper"] if present else [], ts=time.time())
        await asyncio.sleep(0.05)


def test_hand_under_the_tool_lets_go():
    async def go():
        w = World(gripper=False, require_gripper=False)
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.25)                       # at the hand-over
        await hold_hand(w, 0.8)
        await w.settle(0.2)
        assert w.arm_cmds() == ["pick_at", "go_handover", "go_handover", "home"]
        release = [p for t, p in w.sent if t == "arm/cmd" and p.get("release")]
        assert release and release[0]["action"] == "go_handover"
        assert "Here you go." in w.said()
    run(go())


def test_hand_passing_by_does_not_let_go():
    async def go():
        w = World(gripper=False, require_gripper=False)
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.25)
        for _ in range(4):                         # in and out, never 0.5 s in a row
            await hold_hand(w, 0.3)
            await hold_hand(w, 0.1, present=False)
        assert w.arm_cmds() == ["pick_at", "go_handover"]
        assert "Here you go." not in w.said()
    run(go())


class SlowPickWorld(World):
    """The pick takes longer than PICK_TIMEOUT_S; the arm keeps saying busy at 10 Hz (heartbeat) or goes silent."""

    def __init__(self, pick_s, heartbeat=True, **kw):
        super().__init__(**kw)
        self.pick_s, self.heartbeat = pick_s, heartbeat

    async def move(self, action):
        if action != "pick_at":
            return await super().move(action)
        self.status(True, action, None)
        end = time.monotonic() + self.pick_s
        while time.monotonic() < end:
            await asyncio.sleep(0.05)
            if self.heartbeat:
                self.status(True, action, None)
        if self.heartbeat:
            self.status(False, action, "ok")


def test_a_pick_past_its_timeout_still_counts_while_the_arm_says_busy(monkeypatch):
    import orchestrator
    monkeypatch.setattr(orchestrator, "PICK_TIMEOUT_S", 0.3)
    async def go():
        w = SlowPickWorld(pick_s=0.8)
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(1.4)
        assert w.arm_cmds()[:2] == ["pick_at", "go_handover"]         # not "home" with the tool in the jaws
        assert not any("couldn't pick" in s for s in w.said())
    run(go())


def test_a_pick_whose_arm_goes_silent_fails(monkeypatch):
    import orchestrator
    monkeypatch.setattr(orchestrator, "PICK_TIMEOUT_S", 0.3)
    monkeypatch.setattr(orchestrator, "ARM_STATUS_MAX_AGE_S", 0.2)
    async def go():
        w = SlowPickWorld(pick_s=5.0, heartbeat=False)
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.8)
        assert any("couldn't pick" in s for s in w.said())
    run(go())
