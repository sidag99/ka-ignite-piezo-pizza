"""Tests for orchestrator.py with a fake arm, gripper and camera (no broker): pytest orchestrator/"""
import asyncio
import json
import time

from orchestrator import Orchestrator

CUTTER = {"id": "cutter", "x_mm": 320.0, "y_mm": 210.0, "z_mm": 8.0, "yaw_deg": 35.0, "conf": 0.9}


class World:
    """Answers arm/cmd like arm_node.py: busy, then a result. fail_on = actions that fail."""

    def __init__(self, fail_on=(), ignore=(), move_s=0.05):
        self.fail_on, self.ignore, self.move_s = set(fail_on), set(ignore), move_s
        self.sent = []      # (topic, payload) the orchestrator published
        self.orch = Orchestrator(self.publish, start_timeout=0.3, step_timeout=1.0, remind_s=0.2)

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
        w.msg("gripper/state", holding=False, tug=True)
        await w.settle(0.3)
        assert w.arm_cmds() == ["pick_at", "go_handover", "home"]
        assert "Here you go." in w.said()
        assert not w.orch.busy()
    run(go())


def test_handover_is_slow():
    async def go():
        w = World()
        w.safe(); w.see(CUTTER)
        w.msg("voice/intent", intent="fetch", tool="cutter")
        await w.settle(0.3)
        hand = [p for t, p in w.sent if t == "arm/cmd" and p["action"] == "go_handover"]
        assert hand and hand[0]["speed"] == "slow"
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
        w.msg("gripper/state", holding=False)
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
        for intent in ("tidy", "dance"):
            w.msg("voice/intent", intent=intent, tool=None)
        w.msg("voice/intent", intent="fetch", tool="hammer")
        await asyncio.sleep(0.05)
        assert w.arm_cmds() == []
        assert w.said() == ["Tidying isn't ready yet.", "Dancing isn't ready yet.", "Sorry, which tool?"]
    run(go())


def test_pliers_name_for_tool3():
    async def go():
        w = World()
        w.safe(); w.see()
        w.msg("voice/intent", intent="fetch", tool="tool3")
        await w.settle(0.2)
        assert "I can't see the pliers." in w.said()
    run(go())
