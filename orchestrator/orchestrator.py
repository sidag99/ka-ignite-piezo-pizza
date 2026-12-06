"""E: the orchestrator, the team's "brain" (task E8; no tool holders since Sat 5 Dec).

Turns a request on `voice/intent` (voice, keyboard, or the stop box's GO / HOME) into steps, and sends
each step only after the last one is reported done. It is the only sender of `arm/cmd` and `gripper/cmd`.
Plain code decides every move; it never moves anything itself, and the arm still obeys only safety/state.

fetch <tool>:
    1. find the tool in vision/tools (seen in the last second), else say "I can't see the cutter"
    2. arm/cmd pick_at the tool's x/y/z/yaw (mat millimetres, as C reports them)
    3. arm/cmd go_handover, slow
    4. gripper/cmd release_on_tug, then wait for gripper/state holding=false, or for a hand under the tool:
       handover/hand present (gripper, overhead or side camera, vision/mac/handover_hand.py) for HAND_RELEASE_S
       -> arm/cmd go_handover with "release": true (the arm opens its jaws, only at the hand-over pose)
    5. ui/say "Here you go", arm/cmd home
    Starts only if B's gripper/state is coming in (else nobody could take the tool; --no-gripper skips this).
    If nobody takes it, it reminds every 20 s; after 60 s it puts the tool at the drop spot (if set) or goes
    home holding it. If gripper/state stops during the hand-over, it says so and goes home holding the tool.
tidy: every tool the camera sees outside the drop spot: arm/cmd pick_at, then place_in_holder (= put it at
    the drop spot, common/drop_spot.json), then home. A tool whose pick fails twice: "please put it back".
dance: arm/cmd dance (the arm plays its short dance, ~10-15 s, A15), then home. A hand in the work zone or
    STOP stops it like any move.
home: ends the current job, then arm/cmd home once the arm is free.
stop (voice): ends the current job; the arm finishes its current step. The real stop is the stop box.
resume: says to press RESUME on the stop box.

A step that fails (arm/status result fail, or no answer in time) ends the job: it says what failed, waits
for safety to allow moves, and sends the arm home.

    uvx --with paho-mqtt python orchestrator/orchestrator.py
    uvx --with paho-mqtt python orchestrator/orchestrator.py --no-gripper   # bench: no B yet; HOME to end a fetch
    uvx --with paho-mqtt python orchestrator/rehearse.py --help              # the whole demo with fake parts
    uvx --with paho-mqtt pytest orchestrator/           # tests (fake arm, gripper, camera)
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import time
from pathlib import Path

TOOL_NAMES = {"screwdriver": "screwdriver", "cutter": "cutter", "tool3": "pliers",
              "pencil": "pencil", "lip_balm": "lip balm", "forceps": "forceps",
              "clay_ball": "clay ball"}   # id -> spoken name
SEEN_MAX_AGE_S = 1.0     # vision/tools older than this: we can't see the tool
SAFETY_MAX_AGE_S = 0.3   # same as the arm (rule A)
START_TIMEOUT_S = 10.0   # the arm must take a command within this (3 until Sun 6 Dec 09:00: the arm plans the dance
                         # for 3.2 s before its status goes out, so every dance was called failed while it danced)
STEP_TIMEOUT_S = 180.0   # and finish it within this (120 until Sun 6 Dec 09:00)
PICK_TIMEOUT_S = 180.0   # (120 until Sun 6 Dec 09:00) pick_at: up, down slowly, close, and one retry (A13) if the jaws miss. Past it, keep waiting
                         # while the arm still reports busy with it (arm/status, 10 Hz), up to STEP_MAX_S: a pick
                         # of the cutter took 78 s (two looks for the handles, the aim, the squeeze test) and was
                         # called failed at 60 s while the arm went on and gripped it (Sun 6 Dec 03:49)
STEP_MAX_S = 300.0       # never wait longer than this for one arm step
ARM_STATUS_MAX_AGE_S = 8.0   # (3 until Sun 6 Dec 09:00) arm/status older than this: the arm node is gone, stop waiting (its IK solves can
                             # hold the 10 Hz status up for a second)
DANCE_TIMEOUT_S = 150.0  # (90 until Sun 6 Dec 09:00; it takes ~75 s now) the dance is one long arm step (up to upright, ~12 small moves, back to rest)
REMIND_S = 20.0          # "please take the cutter" every 20 s
GIVE_UP_S = 60.0         # nobody took it: put it down (drop spot) or go home holding it
GRIPPER_MAX_AGE_S = 1.0  # gripper/state older than this: the gripper isn't there
HAND_RELEASE_S = 0.5     # a hand under the tool this long (handover/hand) = let go: a hand passing by doesn't count
HAND_MAX_AGE_S = 0.6     # handover/hand older than this: no hand (its node stopped)
PICK_TRIES = 2           # tidy: give up on a tool after this many failed picks
DROP_SPOT_FILE = Path(__file__).resolve().parent.parent / "common" / "drop_spot.json"
ARM_BASE_FILE = Path(__file__).resolve().parent.parent / "common" / "arm_base.json"
REACH_MM = 350           # the arm picks up to about this far from its base axis: straight down to ~24 cm, tilted
                         # beyond (arm MAX_REACH_M, branch far-picks, Sun 6 Dec 10:30); 255 before (straight down only)


def load_drop_spot(path: Path = DROP_SPOT_FILE) -> dict | None:
    """{"x_mm", "y_mm", "radius_mm"} in the mat frame, or None while it isn't measured yet."""
    try:
        d = json.loads(path.read_text())
        return {"x_mm": float(d["x_mm"]), "y_mm": float(d["y_mm"]), "radius_mm": float(d.get("radius_mm") or 60)}
    except (OSError, ValueError, KeyError, TypeError):
        return None


def load_arm_base(path: Path = ARM_BASE_FILE) -> dict | None:
    """{"x_mm", "y_mm"}: the arm's base axis on the mat (A7), or None while it isn't measured."""
    try:
        d = json.loads(path.read_text())
        return {"x_mm": float(d["x_mm"]), "y_mm": float(d["y_mm"])}
    except (OSError, ValueError, KeyError, TypeError):
        return None


# One-step actions for trying the arm from the stop box menu: intent = arm action -> (said first, said on fail).
MANUAL = {
    "upright": ("Standing up.", "I couldn't stand up."),
    "jaw_open": ("Opening the jaws.", "I couldn't open the jaws."),
    "jaw_close": ("Closing the jaws.", "I couldn't close the jaws."),
    "wrist_spin": ("Turning the wrist.", "I couldn't turn the wrist."),
}


class StepFailed(Exception):
    pass


class Orchestrator:
    def __init__(self, publish, clock=time.monotonic, wall=time.time,
                 start_timeout=START_TIMEOUT_S, step_timeout=STEP_TIMEOUT_S, remind_s=REMIND_S,
                 give_up_s=GIVE_UP_S, drop_spot: dict | None = None, require_gripper: bool = True,
                 arm_base: dict | None = None):
        self.publish, self.clock, self.wall = publish, clock, wall
        self.start_timeout, self.step_timeout, self.remind_s = start_timeout, step_timeout, remind_s
        self.give_up_s, self.drop_spot, self.require_gripper = give_up_s, drop_spot, require_gripper
        self.arm_base = arm_base   # None: no reach check, the arm decides
        self.gripper_at: float | None = None
        self.holding: str | None = None   # the tool the arm picked and still holds (A15: no dance with a tool)
        self.tools: list[dict] = []
        self.tools_at: float | None = None
        self.arm: dict = {}
        self.arm_at: float | None = None
        self.gripper: dict = {}
        self.hand_since: float | None = None   # handover/hand present without a break since then
        self.hand_at: float | None = None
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
            self.arm, self.arm_at = msg, now
        elif topic == "gripper/state":
            self.gripper, self.gripper_at = msg, now
        elif topic == "safety/state":
            self.safety, self.safety_at = msg.get("state"), now
        elif topic == "handover/hand":
            if msg.get("present") is True:
                if self.hand_since is None or self.hand_at is None or now - self.hand_at > HAND_MAX_AGE_S:
                    self.hand_since = now
            else:
                self.hand_since = None
            self.hand_at = now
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
            elif self.require_gripper and not self.gripper_ok():
                self.say("The gripper isn't connected, so I can't hand tools over.")
            else:
                self.start(f"fetch {TOOL_NAMES[tool]}", self.fetch(tool))
        elif intent == "tidy":
            if self.busy():
                self.say(f"Busy with the {self.job_name}. Press HOME to cancel it.")
            elif not self.safety_ok():
                self.say("The stop is on. Press RESUME first.")
            elif self.drop_spot is None:
                self.say("I don't know where to put the tools yet.")
            else:
                self.start("tidy", self.tidy())
        elif intent == "dance":
            if self.busy():
                self.say(f"Busy with the {self.job_name}. Press HOME to cancel it.")
            elif not self.safety_ok():
                self.say("The stop is on. Press RESUME first.")
            elif self.holding:
                self.say("Put the tool back first.")
            else:
                self.start("dance", self.dance())
        elif intent in MANUAL:
            if self.busy():
                self.say(f"Busy with the {self.job_name}. Press HOME to cancel it.")
            elif not self.safety_ok():
                self.say("The stop is on. Press RESUME first.")
            else:
                self.start(intent, self.manual(intent))
        elif intent == "resume":
            self.say("Press RESUME on the stop box.")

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
        if self.too_far(spot):
            raise StepFailed(f"The {name} is too far away for me. Please put it closer to me.")
        await self.arm_step({"action": "pick_at", "tool": tool, **spot, "speed": "normal"},
                            f"I couldn't pick up the {name}.", PICK_TIMEOUT_S)
        self.holding = tool
        await self.arm_step({"action": "go_handover", "tool": tool, "speed": "normal"},
                            f"I couldn't bring you the {name}.")
        self.publish("gripper/cmd", {"action": "release_on_tug"})
        self.say(f"Here's the {name}. Take it when you're ready.")
        if await self.wait_taken(name):
            self.holding = None
            self.say("Here you go.")
        elif self.drop_spot is not None:
            self.say(f"Nobody took the {name}. I'll put it down.")
            await self.arm_step({"action": "place_in_holder", "tool": tool, "speed": "normal"},
                                f"I couldn't put the {name} down.")
            self.holding = None
        else:
            self.say(f"Nobody took the {name}. I'll keep hold of it.")
        await self.go_home()

    async def dance(self) -> None:
        self.say("Let's dance!")
        await self.arm_step({"action": "dance", "speed": "normal"}, "I can't dance right now.",
                            timeout=max(self.step_timeout, DANCE_TIMEOUT_S))
        await self.go_home()

    async def manual(self, intent: str) -> None:
        """One arm action from the stop box menu; the arm stays where it ends (HOME brings it back)."""
        start_text, fail_text = MANUAL[intent]
        self.say(start_text)
        await self.arm_step({"action": intent, "speed": "normal"}, fail_text)

    def hand_under(self) -> bool:
        """A camera has seen a hand under the tool held out, without a break, for HAND_RELEASE_S."""
        now = self.clock()
        return (self.hand_since is not None and self.hand_at is not None and now - self.hand_at < HAND_MAX_AGE_S
                and now - self.hand_since >= HAND_RELEASE_S)

    async def wait_taken(self, name: str) -> bool:
        """True once the person has taken the tool (pulled it: gripper/state, or held a hand under it: the arm
        lets go); False after give_up_s. StepFailed if the gripper goes quiet."""
        taken = lambda: self.gripper.get("holding") is False and self.gripper_ok()
        lost = lambda: self.require_gripper and not self.gripper_ok()
        end = self.clock() + self.give_up_s
        while self.clock() < end:
            if await self.wait_for(lambda: taken() or self.hand_under() or lost(), min(self.remind_s, end - self.clock())):
                if taken():
                    return True
                if self.hand_under():
                    print("hand under the tool: letting go", flush=True)
                    await self.arm_step({"action": "go_handover", "release": True, "speed": "slow"},
                                        f"I couldn't let go of the {name}.")
                    return True
                raise StepFailed(f"The gripper stopped answering. I'll keep hold of the {name}.")
            if self.clock() < end:
                self.say(f"Please take the {name}.")
        return False

    async def tidy(self) -> None:
        """Pick every tool outside the drop spot and put it there, one by one, then go home."""
        given_up: set[str] = set()
        moved = 0
        while True:
            fresh_after = self.clock()
            await self.wait_for(lambda: self.tools_at is not None and self.tools_at > fresh_after, 1.5)
            todo = [t for t in self.loose_tools() if t not in given_up]
            if not todo:
                break
            tool = todo[0]
            name = TOOL_NAMES[tool]
            picked = gone = False
            spot = self.find(tool)
            if spot is not None and self.too_far(spot):
                given_up.add(tool)
                self.say(f"The {name} is too far away for me. Please put it back yourself.")
                continue
            for _ in range(PICK_TRIES):
                spot = self.find(tool)
                if spot is None:
                    gone = True
                    break
                try:
                    await self.arm_step({"action": "pick_at", "tool": tool, **spot, "speed": "normal"}, "", PICK_TIMEOUT_S)
                    picked = True
                    self.holding = tool
                    break
                except StepFailed:
                    pass
            if not picked:
                given_up.add(tool)
                if not gone:
                    self.say(f"I couldn't pick up the {name}, please put it back.")
                continue
            await self.arm_step({"action": "place_in_holder", "tool": tool, "speed": "normal"},
                                f"I couldn't put the {name} away.")
            self.holding = None
            given_up.add(tool)   # never pick the same tool twice in one tidy, even if the camera still sees it
            moved += 1
        self.say("All tidy." if moved else "Nothing to tidy.")
        await self.go_home()

    async def go_home(self) -> None:
        await self.wait_for(self.arm_free, None)
        await self.wait_for(self.safety_ok, None)
        await self.arm_step({"action": "home", "speed": "normal"}, "I couldn't go home.")

    # ---- steps ----
    async def arm_step(self, cmd: dict, fail_text: str, timeout: float | None = None) -> None:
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
        done = lambda: self._ended_since(sent) and self.arm.get("action") == action
        if not await self.wait_for(done, timeout or self.step_timeout):
            # still at it? keep waiting while it says so (the arm fails a move itself if anything is wrong)
            still = lambda: (self.arm.get("busy") and self.arm.get("action") == action and self.arm_at is not None
                             and self.clock() - self.arm_at < ARM_STATUS_MAX_AGE_S)
            left = STEP_MAX_S - (timeout or self.step_timeout)
            if not still() or not await self.wait_for(lambda: done() or not still(), max(left, 0.0)) or not done():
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

    def gripper_ok(self) -> bool:
        return self.gripper_at is not None and self.clock() - self.gripper_at < GRIPPER_MAX_AGE_S

    def in_drop_spot(self, t: dict) -> bool:
        d = self.drop_spot
        try:
            return d is not None and math.hypot(float(t["x_mm"]) - d["x_mm"], float(t["y_mm"]) - d["y_mm"]) < d["radius_mm"]
        except (KeyError, TypeError, ValueError):
            return False

    def loose_tools(self) -> list[str]:
        """Tool ids the camera sees right now outside the drop spot, best seen first."""
        if self.tools_at is None or self.clock() - self.tools_at > SEEN_MAX_AGE_S:
            return []
        seen = sorted((t for t in self.tools if t.get("id") in TOOL_NAMES and not self.in_drop_spot(t)),
                      key=lambda t: -(t.get("conf") or 0))
        return list(dict.fromkeys(t["id"] for t in seen))

    def too_far(self, spot: dict) -> bool:
        """Further from the arm's base than it can reach (only once common/arm_base.json is measured)."""
        if self.arm_base is None:
            return False
        return math.hypot(spot["x_mm"] - self.arm_base["x_mm"], spot["y_mm"] - self.arm_base["y_mm"]) > REACH_MM

    def find(self, tool: str) -> dict | None:
        if self.tools_at is None or self.clock() - self.tools_at > SEEN_MAX_AGE_S:
            return None
        seen = [t for t in self.tools if t.get("id") == tool and not self.in_drop_spot(t)]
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
    ap.add_argument("--no-gripper", action="store_true",
                    help="fetch even without gripper/state (bench testing before B's node runs; not for the demo)")
    args = ap.parse_args()

    loop = asyncio.get_running_loop()
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    drop, base = load_drop_spot(), load_arm_base()
    print("arm base:", base or "not measured: no reach check", flush=True)
    orch = Orchestrator(lambda t, p: client.publish(t, json.dumps(p)), drop_spot=drop, arm_base=base,
                        require_gripper=not args.no_gripper)
    topics = ["voice/intent", "vision/tools", "arm/status", "gripper/state", "safety/state", "handover/hand"]
    client.on_connect = lambda c, *_: c.subscribe([(t, 0) for t in topics])
    client.on_message = lambda c, u, m: loop.call_soon_threadsafe(orch.on_message, m.topic, m.payload)
    client.connect(args.host, args.port)
    client.loop_start()
    print("orchestrator up;", f"drop spot {drop}" if drop else "no drop spot yet (common/drop_spot.json)",
          "; NO gripper check" if args.no_gripper else "")
    try:
        await asyncio.Event().wait()
    finally:
        client.loop_stop()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
