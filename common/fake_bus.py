"""Fake the other workstreams' MQTT messages so you can build and test yours alone.

Examples:
    python common/fake_bus.py --fake safety              # safety/state RUN at 10 Hz + stop-box heartbeat
    python common/fake_bus.py --fake vision safety       # plus a cutter on the mat and no hand
    python common/fake_bus.py --fake all --host 192.168.x.10
    python common/fake_bus.py --listen                   # print every message on the broker

While it runs, type a command and press Enter to change the fake world:
    stop / run / slow   safety state
    hand / nohand       a hand in the work zone or not
    tug                 one gripper tug
    fetch <tool>        voice/intent fetch (screwdriver, cutter, tool3)
    tidy                voice/intent tidy
    quit
Payloads follow common/topics.md.
"""

import argparse
import json
import sys
import threading
import time

import paho.mqtt.client as mqtt

GROUPS = ("safety", "vision", "gripper", "arm", "voice")


class FakeWorld:
    def __init__(self):
        self.lock = threading.Lock()
        self.safety = "RUN"
        self.hand = False
        self.tug_until = 0.0

    def set(self, **kw):
        with self.lock:
            for k, v in kw.items():
                setattr(self, k, v)


def publish(client, topic, payload):
    payload = dict(payload, ts=time.time())
    client.publish(topic, json.dumps(payload))


def run_fakes(client, groups, world, stop_event):
    tick = 0
    while not stop_event.is_set():
        now = time.time()
        with world.lock:
            safety, hand, tugging = world.safety, world.hand, now < world.tug_until
        if "safety" in groups:
            reason = None if safety != "STOP" else "estop"
            publish(client, "safety/state", {"state": safety, "reason": reason})
            if tick % 2 == 0:
                publish(client, "safety/estop", {"pressed": safety == "STOP"})
        if "vision" in groups:
            publish(client, "vision/hand", {
                "present": hand, "zone": "work" if hand else None,
                "dist_mm": 150 if hand else None, "source": "both" if hand else "depth"})
            if tick % 2 == 0:
                publish(client, "vision/tools", {"tools": [{
                    "id": "cutter", "x_mm": 320.0, "y_mm": 210.0, "z_mm": 8.0,
                    "yaw_deg": 35.0, "conf": 0.93}]})
        if "gripper" in groups:
            publish(client, "gripper/state", {
                "pos_pct": 40.0, "load_pct": 55.0 if tugging else 30.0,
                "holding": True, "tug": tugging})
        if "arm" in groups:
            publish(client, "arm/status", {"busy": False, "action": None, "result": None})
        tick += 1
        stop_event.wait(0.1)


def read_commands(client, world, stop_event):
    for line in sys.stdin:
        words = line.strip().split()
        if not words:
            continue
        cmd = words[0].lower()
        if cmd in ("stop", "run", "slow"):
            world.set(safety=cmd.upper())
        elif cmd == "hand":
            world.set(hand=True)
        elif cmd == "nohand":
            world.set(hand=False)
        elif cmd == "tug":
            world.set(tug_until=time.time() + 0.3)
        elif cmd == "fetch" and len(words) > 1:
            publish(client, "voice/intent", {"intent": "fetch", "tool": words[1], "text": line.strip()})
        elif cmd == "tidy":
            publish(client, "voice/intent", {"intent": "tidy", "tool": None, "text": "tidy up"})
        elif cmd == "quit":
            break
        else:
            print("commands: stop run slow hand nohand tug 'fetch <tool>' tidy quit")
            continue
        print(f"ok: {line.strip()}")
    stop_event.set()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="localhost", help="MQTT broker (the Mac hub, .10)")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--fake", nargs="*", default=[], help=f"groups to fake: {', '.join(GROUPS)} or all")
    parser.add_argument("--listen", action="store_true", help="print every message on the broker")
    args = parser.parse_args()

    groups = set(GROUPS) if "all" in args.fake else set(args.fake)
    unknown = groups - set(GROUPS)
    if unknown:
        parser.error(f"unknown group(s): {', '.join(sorted(unknown))}")

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    if args.listen:
        client.on_connect = lambda c, *_: c.subscribe("#")
        client.on_message = lambda c, u, m: print(f"{m.topic}  {m.payload.decode(errors='replace')}")
    client.connect(args.host, args.port)
    client.loop_start()

    world, stop_event = FakeWorld(), threading.Event()
    if groups:
        threading.Thread(target=run_fakes, args=(client, groups, world, stop_event), daemon=True).start()
        print(f"faking: {', '.join(sorted(groups))} on {args.host}:{args.port}")
    try:
        read_commands(client, world, stop_event)
    except KeyboardInterrupt:
        stop_event.set()
    client.loop_stop()
    client.disconnect()


if __name__ == "__main__":
    main()
