"""E: the safety supervisor (tasks E6 and E10).

Sends `safety/state` 10 times a second (common/topics.md, fail-safe rule E), plus `safety/display`, a slow
copy for the stop box's screen with the arm's busy flag (on change, else once a second):
    STOP  "estop"             the stop box says pressed
    STOP  "heartbeat_lost"    no stop-box message for 0.5 s (box unplugged, Wi-Fi down, never seen),
                              or no vision/hand message for 0.5 s
    STOP  "hand_in_work_zone" vision sees a hand in the work zone, unless the arm's latest action is
                              the hand-over (then the hand is meant to be there)
    RUN   otherwise
Message age is measured from when it arrives here, not from its `ts`: the stop box's clock is only
right once it has synced over the internet.

Runs on the Mac, next to the arm (no network between them). If this program dies, safety/state stops
and the arm holds still within 300 ms (rule A). Never run it together with `fake_bus.py --fake safety`:
the arm obeys whichever safety/state came last.

    uvx --with paho-mqtt python safety/supervisor.py              # stop box + vision (the demo)
    uvx --with paho-mqtt python safety/supervisor.py --no-vision  # stop box only, until C's hand messages run
    uvx --with paho-mqtt python safety/supervisor.py --dry-run    # watch it decide; the arm ignores it
    uvx --with paho-mqtt pytest safety/                           # tests
"""
from __future__ import annotations

import argparse
import json
import time

MAX_AGE_S = 0.5     # rule E: stop box or vision older than this -> STOP
PERIOD_S = 0.1      # 10 Hz
HANDOVER_ACTION = "go_handover"
DISPLAY_TOPIC = "safety/display"
DISPLAY_EVERY_S = 1.0   # safety/display: on change, else once a second (keeps the stop box's Wi-Fi quiet)
ARM_STATUS_MAX_AGE_S = 1.0


class Supervisor:
    """Decides RUN or STOP from the latest messages. `now` is a monotonic clock in seconds."""

    def __init__(self, use_vision: bool = True, max_age_s: float = MAX_AGE_S):
        self.use_vision = use_vision
        self.max_age_s = max_age_s
        self.estop_pressed: bool | None = None
        self.estop_at: float | None = None
        self.estop_seq: tuple | None = None    # (boot, seq) of the newest safety/estop
        self.hand_in_work: bool | None = None
        self.hand_at: float | None = None
        self.arm_action: str | None = None
        self.arm_busy = False
        self.arm_at: float | None = None

    def on_message(self, topic: str, payload: bytes, now: float) -> None:
        try:
            msg = json.loads(payload)
        except ValueError:
            msg = None
        if not isinstance(msg, dict):
            msg = {}
        if topic == "safety/estop":
            # The box sends each message twice (USB bridge and Wi-Fi) with the same boot + seq: a copy that
            # arrives after a newer one is old news and is dropped, so a late Wi-Fi "false" can't undo a USB
            # "true". A new boot id means the box restarted: its seq starts over.
            seq, boot = msg.get("seq"), msg.get("boot")
            if isinstance(seq, int) and not isinstance(seq, bool):
                last = self.estop_seq
                if last is not None and last[0] == boot and seq <= last[1]:
                    return
                self.estop_seq = (boot, seq)
            # Anything but a clear "false" counts as pressed.
            self.estop_pressed = msg.get("pressed") is not False
            self.estop_at = now
        elif topic == "vision/hand":
            # Only "no hand" or "a hand at the hand-over spot" is clear; anything else
            # (zone "work", zone unknown, a broken message) counts as a hand in the work zone.
            present = msg.get("present")
            self.hand_in_work = not (present is False or (present is True and msg.get("zone") == "handover"))
            self.hand_at = now
        elif topic == "arm/status":
            self.arm_action = msg.get("action")
            self.arm_busy, self.arm_at = msg.get("busy") is True, now

    def arm_busy_now(self, now: float) -> bool:
        """For the display only: the arm reports busy, and recently."""
        return self.arm_busy and self.arm_at is not None and now - self.arm_at < ARM_STATUS_MAX_AGE_S

    def _fresh(self, at: float | None, now: float) -> bool:
        return at is not None and now - at < self.max_age_s

    def decide(self, now: float) -> tuple[str, str | None]:
        if not self._fresh(self.estop_at, now):
            return "STOP", "heartbeat_lost"
        if self.estop_pressed:
            return "STOP", "estop"
        if self.use_vision:
            if not self._fresh(self.hand_at, now):
                return "STOP", "heartbeat_lost"
            if self.hand_in_work and self.arm_action != HANDOVER_ACTION:
                return "STOP", "hand_in_work_zone"
        return "RUN", None


class DisplayThrottle:
    """safety/display goes out when what it shows changes, else once every `every_s`."""

    def __init__(self, every_s: float = DISPLAY_EVERY_S):
        self.every_s = every_s
        self.last_key = None
        self.last_at: float | None = None

    def due(self, key, now: float) -> bool:
        if key != self.last_key or self.last_at is None or now - self.last_at >= self.every_s:
            self.last_key, self.last_at = key, now
            return True
        return False


def main() -> None:
    import paho.mqtt.client as mqtt
    import threading

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost", help="MQTT broker (the Mac hub)")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--no-vision", action="store_true",
                    help="ignore vision/hand (bench testing before C's hand messages run; not for the demo)")
    ap.add_argument("--dry-run", action="store_true",
                    help="send to safety/state_dryrun instead, so the arm ignores it (for watching it decide)")
    args = ap.parse_args()

    sup = Supervisor(use_vision=not args.no_vision)
    out_topic = "safety/state_dryrun" if args.dry_run else "safety/state"
    lock = threading.Lock()
    sent: set[str] = set()  # our own safety/state payloads, to spot a second publisher
    warned = [0.0]
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)

    def on_message(c, u, m):
        if m.topic == "safety/state":
            if not args.dry_run and m.payload.decode(errors="replace") not in sent and time.monotonic() - warned[0] > 5:
                warned[0] = time.monotonic()
                print("!! another program is sending safety/state (fake_bus --fake safety?). Stop it: "
                      "the arm obeys whichever message came last.")
            return
        with lock:
            sup.on_message(m.topic, m.payload, time.monotonic())

    topics = [("safety/estop", 0), ("arm/status", 0), ("safety/state", 0)]
    if sup.use_vision:
        topics.append(("vision/hand", 0))
    client.on_connect = lambda c, *_: c.subscribe(topics)
    client.on_message = on_message
    client.connect(args.host, args.port)
    client.loop_start()
    print(f"safety supervisor up ({'stop box + vision' if sup.use_vision else 'stop box only, NO vision'}), "
          f"sending {out_topic}")

    last = None
    display = DisplayThrottle()
    next_at = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            with lock:
                state, reason = sup.decide(now)
                busy = sup.arm_busy_now(now)
            data = json.dumps({"state": state, "reason": reason, "ts": time.time()})
            sent.add(data)
            if len(sent) > 50:
                sent.clear()
                sent.add(data)
            client.publish(out_topic, data)
            if not args.dry_run and display.due((state, reason, busy), now):
                client.publish(DISPLAY_TOPIC, json.dumps({"state": state, "reason": reason, "arm_busy": busy,
                                                          "ts": time.time()}))
            if (state, reason) != last:
                print(time.strftime("%H:%M:%S"), state, reason or "")
                last = (state, reason)
            next_at += PERIOD_S
            time.sleep(max(0.0, next_at - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        client.loop_stop()


if __name__ == "__main__":
    main()
