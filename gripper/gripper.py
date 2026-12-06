"""
Piezo Pizza - gripper code (role B, tasks B6-B8).

  B6  read the gripper servo (position + load) and publish gripper/state 20x/s
  B7  close_gentle: close slowly until the load hits the tool's limit, then hold.
      Delicate tools ("stop_on_contact" in limits.json): close extra slowly and stop
      the moment the piezo pad feels contact, so soft things aren't squashed.
  B8  release_on_tug: when armed, open the jaws if the load jumps for 0.15 s
      OR the piezo pad reports a press (gripper/piezo from the piezo Pico)

Two modes:
  --sim       fake servo, runs on any laptop, no arm needed (for testing logic)
  (default)   real servo through NormaCore Station (runs on the Mac next to Station)

Keyboard (type a letter + Enter):
  o = open      c = close_gentle (current tool)   r = arm release_on_tug
  t <name> = pick tool (e.g. "t cutter")           s = show state      q = quit
  sim only:  p = simulate a person pulling the tool   m = simulate the arm moving
             k = simulate a piezo press (as if gripper/piezo said press=true)
             a = the arm closes the jaws itself (as arm_node's pick_at does)
  --sim --soft   the fake object is soft: shows how much it gets squashed ("squash")

Messages (if paho-mqtt is installed and a broker is reachable):
  publishes  gripper/state   {"pos_pct", "load_pct", "holding": bool, "tug": bool, "ts"}   (common/topics.md)
  listens    gripper/cmd     {"action": "open"|"close_gentle"|"release_on_tug", "limit_pct": number}
  listens    gripper/piezo   {"level", "contact": bool, "touch": bool, "press": bool, "ts"}  (piezo Pico)
             -> while closing a delicate tool: contact = stop right there and hold
             -> while armed: press = let go
             No piezo Pico = works as before (delicate tools then only use their low load limit).

With the arm (arm/arm_node.py) the ARM closes the jaws (pick_at). This node then only watches:
  - idle: holding = the jaws are still and partly closed (on a tool), so gripper/state is true
    even though this node didn't close them.
  - release_on_tug (from the orchestrator at the hand-over): lets go on a pull or a piezo press.
It writes the servo only to open on a tug (or on gripper/cmd open/close_gentle).

Credits: Station access copied from NormaCore's examples
(norma-core/software/station/shared/station_py, examples/st3215-remote-teleop-py).
"""

import argparse
import asyncio
import json
import logging
import os
import random
import struct
import sys
import threading
import time
from collections import deque
from pathlib import Path

TOPIC_STATE = "gripper/state"
TOPIC_CMD = "gripper/cmd"
TOPIC_PIEZO = "gripper/piezo"
RATE_HZ = 20

# ST3215 registers (from NormaCore's st3215.py)
RAM_GOAL_POSITION = 0x2A
RAM_PRESENT_POSITION = 0x38
RAM_PRESENT_LOAD = 0x3C

log = logging.getLogger("gripper")


# --------------------------------------------------------------------------
# Config
# --------------------------------------------------------------------------

def load_limits(path):
    with open(path) as f:
        return json.load(f)


# --------------------------------------------------------------------------
# Servo backends. Both use pos in 0..1 where 0 = fully OPEN, 1 = fully CLOSED.
# --------------------------------------------------------------------------

class FakeServo:
    """Pretend gripper. A tool sits between the jaws at `contact` (0..1)."""

    def __init__(self, contact=0.6, soft=False):
        self.soft = soft                # soft object: jaws can sink into it
        self.squash = 0.0               # deepest the jaws went into the object
        self.pos = 0.0
        self.goal = 0.0
        self.contact = contact          # where the jaws touch the tool
        self.tool_present = True
        self.pull_until = 0.0
        self.move_until = 0.0

    async def start(self):
        pass

    def read(self):
        # jaws move toward goal at a fixed speed, but stop at the tool
        step = 0.05
        target = self.goal
        if self.tool_present and target > self.contact and not self.soft:
            target = self.contact
        if self.soft and self.tool_present and self.pos > self.contact:
            step = 0.02                                     # sinking into foam is slower
        self.pos += max(-step, min(step, target - self.pos))

        load = random.uniform(0, 1.5)                       # noise (%)
        if self.soft and self.tool_present and self.pos > self.contact:
            self.squash = max(self.squash, self.pos - self.contact)
            load += (self.pos - self.contact) * 80          # soft: load grows slowly as it squashes
        elif self.tool_present and self.goal > self.contact and abs(self.pos - self.contact) < 1e-3:
            load += (self.goal - self.contact) * 250        # squeezing the tool (%)
        now = time.time()
        if now < self.pull_until and self.goal < self.contact:
            self.tool_present = False                       # jaws opened while pulled: tool is gone
        if now < self.move_until:
            load += random.uniform(-6, 6)                   # arm moving = wobbly load (%)
        if now < self.pull_until:
            load += 35                                      # someone pulls (%)
        return self.pos, max(0.0, round(load, 1))

    async def set_goal(self, pos):
        self.goal = max(0.0, min(1.0, pos))

    def touching(self):
        return self.tool_present and self.pos >= self.contact - 1e-3

    # sim helpers
    def pull(self):
        self.pull_until = time.time() + 0.5

    def wiggle(self):
        self.move_until = time.time() + 1.5

    def tool_taken(self):
        self.tool_present = False


class StationServo:
    """Real gripper servo through NormaCore Station (Station's Python client)."""

    def __init__(self, host, servo_id, bus, open_is_max, norma_core):
        self.host = host
        self.servo_id = servo_id
        self.bus_wanted = bus
        self.open_is_max = open_is_max
        self.norma_core = norma_core
        self.bus = None
        self.range = None       # (min, max) raw
        self.raw_pos = None
        self.raw_load = 0
        self.client = None

    async def start(self):
        sys.path.insert(0, str(Path(self.norma_core).resolve()))
        from software.station.shared.station_py import new_station_client, send_commands  # noqa
        from target.gen_python.protobuf.station import commands, drivers  # noqa
        from target.gen_python.protobuf.drivers.st3215 import st3215  # noqa
        self._send_commands, self._commands, self._drivers, self._st3215 = (
            send_commands, commands, drivers, st3215)

        self.client = await new_station_client(self.host, log)
        log.info("connected to Station at %s", self.host)
        self._q = asyncio.Queue(maxsize=5)
        self.client.follow("st3215/inference", self._q)
        asyncio.create_task(self._reader())
        t0 = time.time()
        while self.raw_pos is None:
            if time.time() - t0 > 5:
                raise RuntimeError(f"no data for servo id {self.servo_id} - wrong id or --bus?")
            await asyncio.sleep(0.05)
        log.info("gripper servo id %d on bus %s, range %s", self.servo_id, self.bus, self.range)

    async def _reader(self):
        while True:
            entry = await self._q.get()
            if entry is None:
                log.error("Station stream ended")
                return
            st = self._st3215.InferenceStateReader(memoryview(bytes(entry.Data)))
            buses = st.get_buses() or []
            if self.bus is None:
                serials = [b.get_bus().get_serial_number() for b in buses if b.get_bus()]
                if self.bus_wanted:
                    if self.bus_wanted not in serials:
                        log.error("bus %s not found, buses: %s", self.bus_wanted, serials)
                        continue
                    self.bus = self.bus_wanted
                elif len(serials) == 1:
                    self.bus = serials[0]
                else:
                    log.error("several buses %s (main arm + leader arm?). Pass --bus <serial>", serials)
                    await asyncio.sleep(2)
                    continue
            for b in buses:
                info = b.get_bus()
                if not info or info.get_serial_number() != self.bus:
                    continue
                for m in b.get_motors() or []:
                    if m.get_id() != self.servo_id:
                        continue
                    s = bytes(m.get_state())
                    if len(s) < RAM_PRESENT_LOAD + 2:
                        continue
                    raw = struct.unpack_from("<H", s, RAM_PRESENT_POSITION)[0]
                    if raw & 0x8000:
                        raw = (4096 - (raw & 4095)) & 4095
                    else:
                        raw &= 4095
                    load = struct.unpack_from("<H", s, RAM_PRESENT_LOAD)[0]
                    self.raw_load = (load & 0x3FF) / 10.0  # bit 10 = direction; 0-1000 = 0-100 %
                    self.raw_pos = raw
                    self.range = (m.get_range_min(), m.get_range_max())

    def _to_norm(self, raw):
        lo, hi = self.range
        if hi <= lo:
            return 0.0
        x = (raw - lo) / (hi - lo)
        return 1.0 - x if self.open_is_max else x

    def _to_raw(self, norm):
        lo, hi = self.range
        x = 1.0 - norm if self.open_is_max else norm
        return int(round(lo + max(0.0, min(1.0, x)) * (hi - lo)))

    def read(self):
        return self._to_norm(self.raw_pos), self.raw_load

    async def set_goal(self, pos):
        raw = self._to_raw(pos)
        st = self._st3215
        cmd = st.Command(
            target_bus_serial=self.bus,
            write=st.ST3215WriteCommand(
                motor_id=self.servo_id, address=RAM_GOAL_POSITION,
                value=raw.to_bytes(2, "little")))
        await self._send_commands(self.client, [self._commands.DriverCommand(
            type=self._drivers.StationCommandType.STC_ST3215_COMMAND, body=cmd.encode())])


# --------------------------------------------------------------------------
# Gripper logic (B7 + B8)
# --------------------------------------------------------------------------

class Gripper:
    def __init__(self, servo, limits):
        self.servo = servo
        self.L = limits
        self.tool = limits.get("default_tool", "cutter")
        self.mode = "idle"          # idle | opening | closing | holding | armed | released
        self.goal = 0.0
        self.pos = 0.0
        self.load = 0
        self.holding = False
        self.hist = deque()         # (time, load)
        self.pos_hist = deque()     # (time, pos) for the last second
        self.jump_since = None
        self.closing_slow_since = None
        self.limit_override = None
        self.tug = False
        self.armed_at = 0.0
        self.piezo_press_at = 0.0   # when (our clock) the piezo last said press=true
        self.piezo_contact_at = 0.0 # ... contact=true (or touch/press)
        self.piezo_seen_at = 0.0    # ... sent anything at all
        self.closing_at = 0.0

    def piezo(self, d):
        """Called for every gripper/piezo message. Uses OUR receive time, not the Pico's ts
        (the two clocks can disagree)."""
        now = time.time()
        self.piezo_seen_at = now
        if d.get("contact") or d.get("touch") or d.get("press"):
            self.piezo_contact_at = now
        if d.get("press"):
            self.piezo_press_at = now

    def tool_cfg(self, key, default=None):
        """Per-tool setting from limits.json "tools", else the global one."""
        return self.L["tools"].get(self.tool, {}).get(key, self.L.get(key, default))

    def tool_limit(self):
        if self.limit_override is not None:
            return self.limit_override
        return self.tool_cfg("limit_pct", self.L["default_limit_pct"])

    def piezo_alive(self, now):
        return self.L.get("piezo_enabled", True) and now - self.piezo_seen_at < 1.0

    # ---- commands ----
    async def open(self):
        self.mode = "opening"
        self.holding = False
        # stop just short of fully open: at 100% the jaw strains against its end stop (A's note)
        self.goal = self.L.get("open_pos", 0.05)
        await self.servo.set_goal(self.goal)
        log.info("OPEN")

    async def close_gentle(self, tool=None, limit_pct=None):
        if tool:
            self.tool = tool
        self.limit_override = limit_pct
        self.tug = False
        self.mode = "closing"
        self.closing_at = time.time()
        self.goal = self.pos
        self.closing_slow_since = None
        delicate = self.tool_cfg("stop_on_contact", False)
        log.info("CLOSE_GENTLE tool=%s limit=%.0f%% %s", self.tool, self.tool_limit(),
                 "(delicate: stops on piezo contact)" if delicate else "")
        if delicate and not self.piezo_alive(time.time()):
            log.warning("delicate tool but no piezo messages -> only the low load limit protects it")

    def release_on_tug(self):
        if not self.holding and self._jaws_on_something():
            self.holding = True                 # the arm closed the jaws (pick_at), not this node
            log.info("jaws closed by the arm -> holding")
        if not self.holding:
            log.warning("release_on_tug ignored: not holding anything")
            return
        self.mode = "armed"
        self.armed_at = time.time()
        self.hist.clear()
        self.jump_since = None
        log.info("ARMED: will let go when pulled")

    # ---- runs 20x per second ----
    async def tick(self):
        now = time.time()
        self.pos, self.load = self.servo.read()
        self.hist.append((now, self.load))
        self.pos_hist.append((now, self.pos))
        while self.pos_hist and now - self.pos_hist[0][0] > 1.0:
            self.pos_hist.popleft()
        while self.hist and now - self.hist[0][0] > self.L["window_s"] + self.L["tug_time_s"] + 0.1:
            self.hist.popleft()

        if self.mode == "closing":
            limit = self.tool_limit()
            stalled = self.goal - self.pos > self.L["stall_gap"]
            contact = (self.tool_cfg("stop_on_contact", False) and self.L.get("piezo_enabled", True)
                       and self.piezo_contact_at > self.closing_at + self.L.get("contact_ignore_s", 0.15))
            if contact or self.load >= limit or (stalled and self.load >= limit * 0.5):
                # hold right where we are (+ tiny squeeze) instead of pushing further.
                # goal runs ahead of pos while closing, so this also pulls back the overshoot.
                at = self.pos
                if contact:
                    # the message took ~piezo_latency_s to arrive: go back to where the jaws first touched
                    t_touch = self.piezo_contact_at - self.L.get("piezo_latency_s", 0.06)
                    at = min([p for t, p in self.pos_hist if t >= t_touch] or [self.pos])
                self.goal = min(1.0, at + self.tool_cfg("hold_squeeze", 0.02))
                await self.servo.set_goal(self.goal)
                self.mode = "holding"
                self.holding = self.pos < self.L["closed_empty_pos"]
                log.info("HOLDING (%s) pos=%.2f load=%.1f%% holding=%s",
                         "piezo contact" if contact else "load", self.pos, self.load, self.holding)
            elif self.goal >= 1.0:
                self.mode = "holding"
                self.holding = False
                log.info("closed fully - nothing between the jaws")
            else:
                self.goal = min(1.0, self.goal + self.tool_cfg("close_step", 0.02))
                await self.servo.set_goal(self.goal)

        elif self.mode in ("opening", "released"):
            if self.pos < self.L.get("open_pos", 0.05) + 0.05:
                self.mode = "idle"

        elif self.mode == "idle":
            # the arm moves the jaws itself (pick_at, jaw_open/close): report what they hold
            self.holding = self._jaws_on_something()

        elif self.mode == "armed":
            why = None
            if self._tug_detected(now):
                why = "servo load jump"
            elif self._piezo_press(now):
                why = "piezo press"
            if why:
                log.info("TUG detected (%s) -> letting go", why)
                self.tug = True
                await self.open()
                self.mode = "released"

    def _tug_detected(self, now):
        """Baseline = average load over the 0.5 s BEFORE the last 0.15 s.
        Tug = every sample in the last 0.15 s is more than tug_delta away from it."""
        win, tug_t, delta = self.L["window_s"], self.L["tug_time_s"], self.L["tug_delta_pct"]
        old = [l for t, l in self.hist if now - t > tug_t]
        recent = [l for t, l in self.hist if now - t <= tug_t]
        if not self.hist or now - self.hist[0][0] < win or len(old) < 3:
            return False            # not enough history yet
        base = sum(old) / len(old)
        return len(recent) >= 2 and all(abs(l - base) > delta for l in recent)

    def _jaws_on_something(self):
        """Partly closed and not moving for 0.3 s: closed on a tool. Fully open, or shut past
        closed_empty_pos (the padded jaws meet there), or still moving: no."""
        recent = [p for t, p in self.pos_hist if time.time() - t <= 0.3]
        still = len(recent) >= 3 and max(recent) - min(recent) < 0.02
        return still and self.L.get("open_pos", 0.05) + 0.1 < self.pos < self.L["closed_empty_pos"]

    def _piezo_press(self, now):
        """A fresh piezo press, at least piezo_grace_s after arming (so the jerk when the arm
        stops at the handover pose doesn't count), and not older than 0.3 s."""
        if not self.L.get("piezo_enabled", True):
            return False
        t = self.piezo_press_at
        return t > self.armed_at + self.L.get("piezo_grace_s", 0.5) and now - t < 0.3

    def state(self):
        # common/topics.md: {"pos_pct", "load_pct", "holding", "tug", "ts"}; pos_pct 0 = open, 100 = closed
        return {"pos_pct": round(self.pos * 100, 1), "load_pct": self.load, "holding": self.holding,
                "tug": self.tug, "ts": time.time()}


# --------------------------------------------------------------------------
# MQTT (optional) and keyboard
# --------------------------------------------------------------------------

def make_mqtt(host, port, on_cmd, on_piezo):
    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        log.warning("paho-mqtt not installed -> no messages (pip install paho-mqtt)")
        return None
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="gripper")
    except AttributeError:
        c = mqtt.Client(client_id="gripper")

    def on_message(_c, _u, msg):
        try:
            d = json.loads(msg.payload.decode())
        except Exception as e:
            log.error("bad %s message %r: %s", msg.topic, msg.payload, e)
            return
        if msg.topic == TOPIC_PIEZO:
            on_piezo(d)
        else:
            on_cmd(d)

    c.on_message = on_message
    try:
        c.connect(host, port, 30)
    except Exception as e:
        log.warning("no broker at %s:%d (%s) -> running without messages", host, port, e)
        return None
    c.subscribe(TOPIC_CMD)
    c.subscribe(TOPIC_PIEZO)
    c.loop_start()
    log.info("MQTT connected to %s:%d", host, port)
    return c


def keyboard_thread(loop, q):
    while True:
        try:
            line = input()
        except EOFError:
            return
        loop.call_soon_threadsafe(q.put_nowait, line.strip())


async def main_async(args):
    limits = load_limits(args.limits)
    if args.sim:
        servo = FakeServo(soft=args.soft)
    else:
        servo = StationServo(args.station, args.servo_id or limits["servo_id"], args.bus,
                             limits["open_is_max"], args.norma_core)
    await servo.start()
    g = Gripper(servo, limits)

    loop = asyncio.get_running_loop()
    cmds = asyncio.Queue()

    def on_mqtt_cmd(d):
        loop.call_soon_threadsafe(cmds.put_nowait, d)

    def on_mqtt_piezo(d):
        loop.call_soon_threadsafe(g.piezo, d)

    mq = None if args.no_mqtt else make_mqtt(args.mqtt_host, args.mqtt_port, on_mqtt_cmd, on_mqtt_piezo)
    keys = asyncio.Queue()
    threading.Thread(target=keyboard_thread, args=(loop, keys), daemon=True).start()
    print(__doc__.split("Messages")[0].split("Keyboard")[1])

    last_print = 0
    was_touching = False
    if args.sim and args.sim_piezo:
        g.piezo({})
    while True:
        t0 = time.time()
        # keyboard
        while not keys.empty():
            k = keys.get_nowait()
            if k == "q":
                if args.open_on_quit:
                    await g.open()
                return
            elif k == "o":
                await g.open()
            elif k == "c":
                await g.close_gentle()
            elif k == "r":
                g.release_on_tug()
            elif k.startswith("t "):
                g.tool = k[2:].strip()
                log.info("tool = %s (limit %.0f%%)", g.tool, g.tool_limit())
            elif k == "s":
                print(g.state())
            elif args.sim and k == "p":
                servo.pull(); log.info("(sim) person pulls")
            elif args.sim and k == "m":
                servo.wiggle(); log.info("(sim) arm moving")
            elif args.sim and k == "a":
                await servo.set_goal(1.0); log.info("(sim) the ARM closes the jaws (pick_at)")
            elif args.sim and k == "k":
                g.piezo({"press": True}); log.info("(sim) piezo press")
        # messages
        while not cmds.empty():
            d = cmds.get_nowait()
            c = d.get("action")
            log.info("gripper/cmd %s", d)
            if c == "open":
                await g.open()
            elif c == "close_gentle":
                await g.close_gentle(d.get("tool"), d.get("limit_pct"))
            elif c == "release_on_tug":
                g.release_on_tug()
        if args.sim and args.sim_piezo:
            # fake piezo Pico: reports contact ~60 ms after the jaws touch (Wi-Fi delay)
            t = servo.touching()
            if t and not was_touching:
                loop.call_later(0.06, g.piezo, {"contact": True})
            was_touching = t
            if int(time.time() * 2) != int((time.time() - 1 / RATE_HZ) * 2):
                g.piezo({})                                  # "still alive" every 0.5 s
        await g.tick()
        st = g.state()
        if mq:
            mq.publish(TOPIC_STATE, json.dumps(st))
        if args.verbose or (time.time() - last_print > 1.0 and g.mode != "idle"):
            extra = f" squash={servo.squash * 126.2:.1f}deg" if args.sim and args.soft else ""
            print(f"  pos={st['pos_pct']:5.1f}% load={st['load_pct']:5.1f}% mode={g.mode:8s} holding={st['holding']} tug={st['tug']}{extra}")
            last_print = time.time()
        await asyncio.sleep(max(0, 1 / RATE_HZ - (time.time() - t0)))


def main():
    here = Path(__file__).parent
    p = argparse.ArgumentParser(description="Piezo Pizza gripper (B6-B8)")
    p.add_argument("--sim", action="store_true", help="fake servo, no arm needed")
    p.add_argument("--soft", action="store_true", help="sim: soft object that can be squashed")
    p.add_argument("--no-sim-piezo", dest="sim_piezo", action="store_false", help="sim: no fake piezo")
    p.add_argument("--limits", default=str(here / "limits.json"))
    p.add_argument("--station", default="localhost", help="Station host (default localhost)")
    p.add_argument("--servo-id", type=int, help="gripper servo ID (ask A); overrides limits.json")
    p.add_argument("--bus", help="bus serial if Station has several buses (main + leader arm)")
    p.add_argument("--norma-core", default=os.environ.get("NORMA_CORE", str(Path.home() / "norma-core")),
                   help="path to the norma-core repo (for station_py + protobufs)")
    p.add_argument("--mqtt-host", default="localhost")
    p.add_argument("--mqtt-port", type=int, default=1883)
    p.add_argument("--no-mqtt", action="store_true")
    p.add_argument("--open-on-quit", action="store_true")
    p.add_argument("-v", "--verbose", action="store_true", help="print state 20x/s")
    args = p.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", datefmt="%H:%M:%S")
    try:
        asyncio.run(main_async(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
