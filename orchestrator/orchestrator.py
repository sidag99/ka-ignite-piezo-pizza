"""E: the orchestrator, the team's "brain" (task E8; no tool holders since Sat 5 Dec).

Turns a request on `voice/intent` (voice, keyboard, or the stop box's GO / HOME) into steps, and sends
each step only after the last one is reported done. It is the only sender of `arm/cmd` and `gripper/cmd`.
Plain code decides every move; it never moves anything itself, and the arm still obeys only safety/state.

fetch <tool>:
    1. find the tool in vision/tools (seen in the last second), else say "I can't see the cutter"
    2. arm/cmd pick_at the tool's x/y/z/yaw (mat millimetres, as C reports them)
    3. arm/cmd go_handover, slow
    4. gripper/cmd release_on_tug, then wait for gripper/state holding=false
    5. ui/say "Here you go", arm/cmd home
    If nobody takes it, it reminds every 20 s and keeps holding (there is no drop spot yet).
home: ends the current job, then arm/cmd home once the arm is free.
stop (voice): ends the current job; the arm finishes its current step. The real stop is the stop box.
tidy, dance, resume: not built yet; it says so.

A step that fails (arm/status result fail, or no answer in time) ends the job: it says what failed, waits
for safety to allow moves, and sends the arm home.

    uvx --with paho-mqtt python orchestrator/orchestrator.py
    python common/fake_bus.py --fake vision gripper     # to try it without C and B
    uvx --with paho-mqtt pytest orchestrator/           # tests (fake arm, gripper, camera)
"""
from __future__ import annotations

import argparse
import asyncio
import json
import time

TOOL_NAMES = {"screwdriver": "screwdriver", "cutter": "cutter", "tool3": "pliers"}
SEEN_MAX_AGE_S = 1.0     # vision/tools older than this: we can't see the tool
SAFETY_MAX_AGE_S = 0.3   # same as the arm (rule A)
START_TIMEOUT_S = 3.0    # the arm must take a command within this
STEP_TIMEOUT_S = 30.0    # and finish it within this
REMIND_S = 20.0          # "please take the cutter" every 20 s


class StepFailed(Exception):
    pass


class Orchestrator:
    def __init__(self, publish, clock=time.monotonic, wall=time.time,
                 start_timeout=START_TIMEOUT_S, step_timeout=STEP_TIMEOUT_S, remind_s=REMIND_S):
        self.publish, self.clock, self.wall = publish, clock, wall
        self.start_timeout, self.step_timeout, self.remind_s = start_timeout, step_timeout, remind_s
        self.tools: list[dict] = []
        self.tools_at: float | None = None
        self.arm: dict = {}
        self.gripper: dict = {}
        self.safety: str | None = None
        self.safety_at: float | None = None
        self.job: asyncio.Task | None = None
        self.job_name: str | None = None
        self.changed = asyncio.Event()

    # ---- messages in ----
    def on_message(self, topic: str, payload: bytes) -> None:
        try:
            msg = json.loads(payload)
        except ValueError:
            return
        if not isinstance(msg, dict):
            return
        now = self.clock()
        if topic == "vision/tools":
            self.tools, self.tools_at = [t for t in msg.get("tools") or [] if isinstance(t, dict)], now
        elif topic == "arm/status":
            self.arm = msg
        elif topic == "gripper/state":
            self.gripper = msg
        elif topic == "safety/state":
            self.safety, self.safety_at = msg.get("state"), now
        elif topic == "voice/intent":
            self.on_intent(msg)
        self.changed.set()

    def on_intent(self, msg: dict) -> None:
        intent, tool = msg.get("intent"), msg.get("tool")
        print(time.strftime("%H:%M:%S"), "intent:", intent, tool or "")
        if intent in ("home", "stop"):
            self.cancel()
            if intent == "home":
                self.start("home", self.go_home())
            else:
                self.say("Stopping.")
        elif intent == "fetch":
            if tool not in TOOL_NAMES:
                self.say("Sorry, which tool?")
            elif self.busy():
                self.say(f"Busy with the {self.job_name}. Press HOME to cancel it.")
            elif not self.safety_ok():
                self.say("The stop is on. Press RESUME first.")
            else:
                self.start(f"fetch {TOOL_NAMES[tool]}", self.fetch(tool))
        elif intent in ("tidy", "dance", "resume"):
            self.say({"tidy": "Tidying isn't ready yet.", "dance": "Dancing isn't ready yet.",
                      "resume": "Press RESUME on the stop box."}[intent])

    # ---- jobs ----
    def busy(self) -> bool:
        return self.job is not None and not self.job.done()

    def start(self, name: str, coro) -> None:
        self.job_name = name
        self.job = asyncio.get_running_loop().create_task(self._run(name, coro))

    def cancel(self) -> None:
        if self.busy():
            print("cancel:", self.job_name)
            self.job.cancel()

    async def _run(self, name: str, coro) -> None:
        try:
            await coro
            print("done:", name)
        except asyncio.CancelledError:
            pass
        except StepFailed as e:
            print("failed:", name, "-", e)
            self.say(str(e))
            try:
                await self.go_home()
            except (StepFailed, asyncio.CancelledError):
                pass

    async def fetch(self, tool: str) -> None:
        name = TOOL_NAMES[tool]
        spot = self.find(tool)
        if spot is None:
            raise StepFailed(f"I can't see the {name}.")
        await self.arm_step({"action": "pick_at", "tool": tool, **spot, "speed": "normal"},
                            f"I couldn't pick up the {name}.")
        await self.arm_step({"action": "go_handover", "tool": tool, "speed": "slow"},
                            f"I couldn't bring you the {name}.")
        self.publish("gripper/cmd", {"action": "release_on_tug"})
        self.say(f"Here's the {name}. Take it when you're ready.")
        while not await self.wait_for(lambda: self.gripper.get("holding") is False, self.remind_s):
            self.say(f"Please take the {name}.")
        self.say("Here you go.")
        await self.go_home()

    async def go_home(self) -> None:
        await self.wait_for(self.arm_free, None)
        await self.wait_for(self.safety_ok, None)
        await self.arm_step({"action": "home", "speed": "normal"}, "I couldn't go home.")

    # ---- steps ----
    async def arm_step(self, cmd: dict, fail_text: str) -> None:
        """Send one arm/cmd and wait for its result. Raises StepFailed on fail or timeout."""
        action = cmd["action"]
        await self.wait_for(self.arm_free, None)
        sent = self.wall()
        self.publish("arm/cmd", cmd)
        print("arm/cmd", cmd)

        def started():
            a = self.arm
            return a.get("action") == action and (a.get("busy") or self._ended_since(sent))

        if not await self.wait_for(started, self.start_timeout):
            raise StepFailed(fail_text)
        if not await self.wait_for(lambda: self._ended_since(sent) and self.arm.get("action") == action,
                                   self.step_timeout):
            raise StepFailed(fail_text)
        if self.arm.get("result") != "ok":
            raise StepFailed(fail_text)

    def _ended_since(self, sent: float) -> bool:
        a = self.arm
        ts = a.get("ts")
        return (not a.get("busy") and a.get("result") in ("ok", "fail")
                and isinstance(ts, (int, float)) and ts >= sent)

    async def wait_for(self, cond, timeout: float | None) -> bool:
        """Wait until cond() is true (True) or the timeout passes (False)."""
        end = None if timeout is None else self.clock() + timeout
        while not cond():
            left = None if end is None else end - self.clock()
            if left is not None and left <= 0:
                return False
            self.changed.clear()
            try:
                await asyncio.wait_for(self.changed.wait(), timeout=0.1 if left is None else min(left, 0.1))
            except asyncio.TimeoutError:
                pass
        return True

    # ---- state ----
    def arm_free(self) -> bool:
        return not self.arm.get("busy")

    def safety_ok(self) -> bool:
        return (self.safety in ("RUN", "SLOW") and self.safety_at is not None
                and self.clock() - self.safety_at < SAFETY_MAX_AGE_S)

    def find(self, tool: str) -> dict | None:
        if self.tools_at is None or self.clock() - self.tools_at > SEEN_MAX_AGE_S:
            return None
        seen = [t for t in self.tools if t.get("id") == tool]
        if not seen:
            return None
        best = max(seen, key=lambda t: t.get("conf") or 0)
        try:
            return {k: float(best[k]) for k in ("x_mm", "y_mm", "z_mm", "yaw_deg")}
        except (KeyError, TypeError, ValueError):
            return None

    def say(self, text: str) -> None:
        print("say:", text)
        self.publish("ui/say", {"text": text, "ts": self.wall()})


async def main() -> None:
    import paho.mqtt.client as mqtt

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost", help="MQTT broker (the Mac hub)")
    ap.add_argument("--port", type=int, default=1883)
    args = ap.parse_args()

    loop = asyncio.get_running_loop()
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    orch = Orchestrator(lambda t, p: client.publish(t, json.dumps(p)))
    topics = ["voice/intent", "vision/tools", "arm/status", "gripper/state", "safety/state"]
    client.on_connect = lambda c, *_: c.subscribe([(t, 0) for t in topics])
    client.on_message = lambda c, u, m: loop.call_soon_threadsafe(orch.on_message, m.topic, m.payload)
    client.connect(args.host, args.port)
    client.loop_start()
    print("orchestrator up")
    try:
        await asyncio.Event().wait()
    finally:
        client.loop_stop()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
