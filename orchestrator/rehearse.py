"""E: rehearse the demo end to end, faking whatever isn't built yet, and say PASS or FAIL for each check.

Runs against the REAL supervisor and orchestrator (start both first). Fakes, unless you say a part is real:
    vision   vision/tools (a cutter on the mat) + vision/hand (no hand)   --real-vision
    gripper  gripper/state; lets go 2 s after release_on_tug (a "tug")    --real-gripper
    arm      answers arm/cmd like arm_node.py, obeys safety/state         --real-arm
Voice is always played by this script (it sends voice/intent).

    uvx --with paho-mqtt python orchestrator/rehearse.py                    # all checks once, fake arm
    uvx --with paho-mqtt python orchestrator/rehearse.py --real-arm         # with the real arm moving!
    uvx --with paho-mqtt python orchestrator/rehearse.py --times 5          # G3: the demo 5 times in a row
    uvx --with paho-mqtt python orchestrator/rehearse.py --manual           # also press STOP / RESUME on the box
    uvx --with paho-mqtt python orchestrator/rehearse.py --only fetch hand

Checks: hand (a hand in the work zone stops the arm), vision_lost (silent vision stops it), not_seen,
fetch (pick -> hand-over -> tug -> home), tidy (if common/drop_spot.json is set), dance, stop_box (--manual).
The supervisor must run WITH vision for hand / vision_lost (they fail with --no-vision, as they should
for the demo). Faked vision positions are made up: with --real-arm keep the arm area clear.
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time

import paho.mqtt.client as mqtt

FAKE_CUTTER = {"id": "cutter", "x_mm": 140.0, "y_mm": 80.0, "z_mm": 8.0, "yaw_deg": 30.0, "conf": 0.95}
ARM_ACTIONS = ("home", "go_handover", "pick_at", "place_in_holder", "dance")


class Rig:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.log: list[tuple[float, str, dict]] = []          # (monotonic, topic, payload) of everything heard
        self.tools = [FAKE_CUTTER]
        self.hand = False
        self.vision_on = True
        self.holding = True
        self.release_at: float | None = None
        self.arm = {"busy": False, "action": None, "result": None}
        self.arm_job: tuple[float, str] | None = None         # (ends_at, action)
        self.safety: tuple[str, float] | None = None          # (state, monotonic arrival)
        self.stop = threading.Event()
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        self.c.on_connect = lambda c, *_: c.subscribe("#")
        self.c.on_message = self.on_message
        self.c.connect(args.host, args.port)
        self.c.loop_start()

    # ---- messages ----
    def pub(self, topic, payload):
        self.c.publish(topic, json.dumps(dict(payload, ts=time.time())))

    def on_message(self, c, u, m):
        try:
            msg = json.loads(m.payload)
        except ValueError:
            return
        if not isinstance(msg, dict):
            return
        now = time.monotonic()
        with self.lock:
            self.log.append((now, m.topic, msg))
            if len(self.log) > 20000:
                del self.log[:10000]
            if m.topic == "safety/state":
                self.safety = (msg.get("state"), now)
            elif m.topic == "arm/cmd" and not self.args.real_arm:
                self.arm_start(msg, now)
            elif m.topic == "gripper/cmd" and msg.get("action") == "release_on_tug":
                self.release_at = now + self.args.take_after
        if m.topic == "arm/cmd" and msg.get("action") == "pick_at":
            self.holding = True

    def seen(self, topic, since, cond=lambda p: True):
        with self.lock:
            return [p for t, tp, p in self.log if t >= since and tp == topic and cond(p)]

    def wait(self, topic, since, cond=lambda p: True, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            hit = self.seen(topic, since, cond)
            if hit:
                return hit[0]
            time.sleep(0.02)
        return None

    def heard(self, topic, seconds=1.5):
        return bool(self.seen(topic, time.monotonic() - seconds))

    # ---- fake arm (like arm_node.py: moves only while safety/state is RUN/SLOW and < 300 ms old) ----
    def safety_ok(self, now):
        return self.safety is not None and self.safety[0] in ("RUN", "SLOW") and now - self.safety[1] < 0.3

    def arm_start(self, cmd, now):
        action = cmd.get("action")
        if self.arm["busy"]:
            return
        if action not in ARM_ACTIONS or not self.safety_ok(now):
            self.arm = {"busy": False, "action": action, "result": "fail"}
        else:
            self.arm = {"busy": True, "action": action, "result": None}
            self.arm_job = (now + self.args.move_s, action)

    def arm_tick(self, now):
        with self.lock:
            if self.arm_job:
                ends, action = self.arm_job
                if not self.safety_ok(now):
                    self.arm, self.arm_job = {"busy": False, "action": action, "result": "fail"}, None
                elif now >= ends:
                    self.arm, self.arm_job = {"busy": False, "action": action, "result": "ok"}, None
            return dict(self.arm)

    # ---- fakes loop ----
    def run_fakes(self):
        tick = 0
        while not self.stop.is_set():
            now = time.monotonic()
            if not self.args.real_vision and self.vision_on:
                self.pub("vision/hand", {"present": self.hand, "zone": "work" if self.hand else None,
                                         "dist_mm": 150 if self.hand else None, "source": "depth"})
                if tick % 2 == 0:
                    self.pub("vision/tools", {"tools": list(self.tools)})
            if not self.args.real_gripper:
                tug = False
                if self.release_at is not None and now >= self.release_at:
                    self.holding, tug, self.release_at = False, True, None
                self.pub("gripper/state", {"pos_pct": 40.0 if self.holding else 90.0,
                                           "load_pct": 30.0 if self.holding else 0.0,
                                           "holding": self.holding, "tug": tug})
            if not self.args.real_arm:
                self.pub("arm/status", self.arm_tick(now))
            tick += 1
            self.stop.wait(0.1)

    def say_since(self, since):
        return [p.get("text", "") for p in self.seen("ui/say", since)]

    def safety_now(self):
        with self.lock:
            return self.safety

    def intent(self, intent, tool=None):
        self.pub("voice/intent", {"intent": intent, "tool": tool, "text": f"(rehearsal) {intent} {tool or ''}"})


# ---- checks: each returns (ok, detail) ----

def wait_idle(rig, timeout=60):
    """Wait until the arm isn't busy and safety is RUN (a job from the last check may still be finishing)."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        st = rig.safety_now()
        busy = rig.seen("arm/status", time.monotonic() - 0.5, lambda p: p.get("busy"))
        if st and st[0] in ("RUN", "SLOW") and not busy:
            return True
        time.sleep(0.1)
    return False


def check_hand(rig):
    if rig.args.real_vision:
        return None, "skipped: real vision (put your hand in the work area by hand to test it)"
    t0 = time.monotonic()
    rig.hand = True
    stop = rig.wait("safety/state", t0, lambda p: p.get("state") == "STOP", timeout=1.0)
    rig.hand = False
    if not stop:
        return False, "no STOP within 1 s: is the supervisor running WITHOUT --no-vision?"
    dt = next(t for t, tp, p in rig.log if t >= t0 and tp == "safety/state" and p.get("state") == "STOP") - t0
    t1 = time.monotonic()
    back = rig.wait("safety/state", t1, lambda p: p.get("state") in ("RUN", "SLOW"), timeout=2.0)
    ok = stop.get("reason") == "hand_in_work_zone" and dt <= 0.3 and back is not None
    return ok, f"STOP {stop.get('reason')} after {dt * 1000:.0f} ms (limit 300), {'back to RUN' if back else 'stayed STOP'}"


def check_vision_lost(rig):
    if rig.args.real_vision:
        return None, "skipped: real vision (unplug a camera on the Pi to test it)"
    t0 = time.monotonic()
    rig.vision_on = False
    stop = rig.wait("safety/state", t0, lambda p: p.get("state") == "STOP", timeout=1.5)
    rig.vision_on = True
    if not stop:
        return False, "no STOP within 1.5 s of vision going silent: supervisor running with --no-vision?"
    dt = next(t for t, tp, p in rig.log if t >= t0 and tp == "safety/state" and p.get("state") == "STOP") - t0
    back = rig.wait("safety/state", time.monotonic(), lambda p: p.get("state") in ("RUN", "SLOW"), timeout=2.0)
    return dt <= 0.8 and back is not None, f"STOP {stop.get('reason')} after {dt * 1000:.0f} ms (limit 800)"


def check_not_seen(rig):
    t0 = time.monotonic()
    rig.intent("fetch", "screwdriver")
    said = rig.wait("ui/say", t0, timeout=3.0)
    picks = rig.seen("arm/cmd", t0, lambda p: p.get("action") == "pick_at")
    text = said.get("text") if said else None
    if rig.args.real_vision:
        return None, f"real vision; orchestrator said {text!r}"
    return text == "I can't see the screwdriver." and not picks, f"said {text!r}" + (", but sent pick_at!" if picks else "")


def check_fetch(rig):
    t0 = time.monotonic()
    rig.intent("fetch", "cutter")
    steps = []
    for action in ("pick_at", "go_handover"):
        cmd = rig.wait("arm/cmd", t0, lambda p, a=action: p.get("action") == a, timeout=40)
        if not cmd:
            return False, f"no {action} sent; said {rig.say_since(t0)}"
        done = rig.wait("arm/status", t0, lambda p, a=action: p.get("action") == a and p.get("result"), timeout=40)
        if not done or done.get("result") != "ok":
            return False, f"{action} {done.get('result') if done else 'never finished'}; said {rig.say_since(t0)}"
        steps.append(action)
    if not rig.wait("gripper/cmd", t0, lambda p: p.get("action") == "release_on_tug", timeout=5):
        return False, "no gripper release_on_tug"
    if rig.args.real_gripper:
        print("    -> pull the tool out of the gripper now")
    if not rig.wait("ui/say", t0, lambda p: p.get("text") == "Here you go.", timeout=70):
        return False, f"never said 'Here you go.'; said {rig.say_since(t0)}"
    home = rig.wait("arm/status", t0, lambda p: p.get("action") == "home" and p.get("result") == "ok", timeout=40)
    took = time.monotonic() - t0
    return home is not None, f"pick_at -> go_handover -> released -> {'home' if home else 'NOT home'} in {took:.1f} s"


def check_tidy(rig):
    if not rig.args.real_vision:
        rig.tools = [FAKE_CUTTER]
    t0 = time.monotonic()
    rig.intent("tidy")
    said = rig.wait("ui/say", t0, timeout=3.0)
    if said and said.get("text") == "I don't know where to put the tools yet.":
        return None, "skipped: no drop spot in common/drop_spot.json (restart the orchestrator after filling it)"
    done = rig.wait("ui/say", t0, lambda p: p.get("text") in ("All tidy.", "Nothing to tidy."), timeout=90)
    home = rig.wait("arm/status", t0, lambda p: p.get("action") == "home" and p.get("result"), timeout=40)
    cmds = [p.get("action") for p in rig.seen("arm/cmd", t0)]
    return bool(done and done.get("text") == "All tidy." and home), f"arm/cmd {cmds}; said {rig.say_since(t0)}"


def check_dance(rig):
    t0 = time.monotonic()
    rig.intent("dance")
    done = rig.wait("arm/status", t0, lambda p: p.get("action") == "dance" and p.get("result"), timeout=40)
    if not done:
        return False, f"dance never finished; said {rig.say_since(t0)}"
    home = rig.wait("arm/status", t0, lambda p: p.get("action") == "home" and p.get("result") == "ok", timeout=40)
    return done.get("result") == "ok" and home is not None, f"dance {done.get('result')}, {'home' if home else 'NOT home'}; said {rig.say_since(t0)}"


def check_stop_box(rig):
    if not rig.args.manual:
        return None, "skipped (--manual to press the buttons)"
    t0 = time.monotonic()
    input("    press STOP on the stop box, then Enter here ")
    pressed = rig.wait("safety/estop", t0, lambda p: p.get("pressed") is True, timeout=2)
    stop = rig.wait("safety/state", t0, lambda p: p.get("reason") == "estop", timeout=2)
    t1 = time.monotonic()
    rig.intent("fetch", "cutter")
    refused = rig.wait("ui/say", t1, lambda p: "RESUME" in p.get("text", ""), timeout=3)
    t2 = time.monotonic()
    input("    press RESUME, then Enter ")
    run = rig.wait("safety/state", t2, lambda p: p.get("state") in ("RUN", "SLOW"), timeout=2)
    ok = bool(pressed and stop and refused and run)
    return ok, (f"estop {'seen' if pressed else 'MISSING'}, STOP {'yes' if stop else 'NO'}, "
                f"fetch {'refused' if refused else 'NOT refused'}, RUN after resume {'yes' if run else 'NO'}")


CHECKS = {"stop_box": check_stop_box, "hand": check_hand, "vision_lost": check_vision_lost,
          "not_seen": check_not_seen, "fetch": check_fetch, "tidy": check_tidy, "dance": check_dance}


def preflight(rig):
    """Refuse to fake a part that is already running for real, and check the supervisor is up."""
    time.sleep(1.5)
    problems = []
    for part, topic, flag in (("arm", "arm/status", "real_arm"), ("gripper", "gripper/state", "real_gripper"),
                              ("vision", "vision/hand", "real_vision")):
        if not getattr(rig.args, flag) and rig.heard(topic):
            problems.append(f"something already sends {topic}: pass --real-{part} (or stop it)")
    if not rig.heard("safety/state"):
        problems.append("no safety/state: start safety/supervisor.py first")
    if not rig.heard("safety/estop"):
        problems.append("no stop-box heartbeat (safety/estop): plug the box in")
    return problems


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost", help="MQTT broker (the Mac hub)")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--real-arm", action="store_true", help="the real arm_node.py answers arm/cmd (it MOVES)")
    ap.add_argument("--real-gripper", action="store_true", help="B's gripper node is running")
    ap.add_argument("--real-vision", action="store_true", help="C's vision is running on the Pi")
    ap.add_argument("--manual", action="store_true", help="also check the stop box (you press the buttons)")
    ap.add_argument("--only", nargs="*", choices=list(CHECKS), help="run only these checks")
    ap.add_argument("--times", type=int, default=1, help="run everything this many times (G3: 5)")
    ap.add_argument("--move-s", type=float, default=1.0, help="fake arm: seconds per move")
    ap.add_argument("--take-after", type=float, default=2.0, help="fake gripper: seconds until the person takes it")
    args = ap.parse_args()

    rig = Rig(args)
    problems = preflight(rig)          # before our fakes start, so it only hears real senders
    if problems:
        for p in problems:
            print("  !!", p)
        sys.exit(2)
    threading.Thread(target=rig.run_fakes, daemon=True).start()
    fakes = [p for p, f in (("vision", args.real_vision), ("gripper", args.real_gripper), ("arm", args.real_arm)) if not f]
    print(f"faking: {', '.join(fakes) or 'nothing'}; broker {args.host}:{args.port}")

    names = args.only or list(CHECKS)
    results = []
    for run in range(1, args.times + 1):
        print(f"\n== run {run}/{args.times} ==")
        for name in names:
            if not wait_idle(rig):
                results.append((run, name, False, "arm busy or safety not RUN for 60 s"))
                print(f"  FAIL {name}: arm busy or safety not RUN for 60 s")
                continue
            ok, detail = CHECKS[name](rig)
            results.append((run, name, ok, detail))
            print(f"  {'PASS' if ok else 'SKIP' if ok is None else 'FAIL'} {name}: {detail}")
            time.sleep(0.5)
    rig.stop.set()
    failed = [r for r in results if r[2] is False]
    passed = sum(1 for r in results if r[2])
    print(f"\n{passed} passed, {len(failed)} failed, {len(results) - passed - len(failed)} skipped")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
