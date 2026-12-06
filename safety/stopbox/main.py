# Piezo Pizza - stop box (E5), Raspberry Pi Pico 2 W, MicroPython
#
# Buttons (each between its pin and GND, internal pull-up, pressed = 0):
#   STOP    -> safety/estop {"pressed": true} (stays until RESUME)
#   RESUME  -> safety/estop {"pressed": false} (nothing moves until a new command)
#   SELECT  -> steps the screen: screwdriver > cutter > tool 3 > tidy > dance > upright >
#               open jaw > close jaw > spin wrist (sends nothing)
#   GO      -> runs what the screen shows (voice/intent). Does nothing while STOPPED.
#   HOME    -> voice/intent home (ends the job, arm goes home. Not a safety stop.)
# safety/estop is sent 10x per second all the time, so safety knows the box is alive: over Wi-Fi, and over
#   the USB cable as a line "HB <boot> <seq> <pressed 0/1>" that safety/usb_bridge.py on the Mac passes on.
#
# Screen, top (big): the button whose job is running (GO / HOME until the arm is done, RESUME / SELECT
#   for 1.5 s), STOP while this box is stopped, otherwise the status: the supervisor's safety/state
#   (RUN / SLOW / STOP), or "----" if none for 2.5 s (supervisor not running: the arm will not move).
# The box listens only to safety/display (state + arm busy, about once a second): little inbound Wi-Fi
#   traffic, so the 10 Hz heartbeat goes out on time.
# Then the selected item, what the last button did, and on the bottom always the status line.
# Top right, a little animation: jaws opening and closing while the arm moves, else a pizza spinning
#   (still while not RUN/SLOW).
# Screen: Joy-IT SBC-OLED01 V2 (SSD1306, 128x64, I2C 0x3C): SDA GP4, SCL GP5, VCC 3V3(OUT), GND.
# Onboard LED: slow blink = no Wi-Fi/broker, solid = ready, fast blink = STOPPED.
# Save this file ON THE PICO as main.py -> it runs by itself when the Pico gets power.

import network
import time
import json
import framebuf
from machine import Pin, I2C, WDT

# ---------------- fill these in ----------------
WIFI_SSID = "Piezo"
WIFI_PASS = "12345678"   # bench router only; kept in the repo on purpose (Sat 5 Dec)
BROKER = "192.168.10.27"
PORT = 1883
# -----------------------------------------------

# Our wiring (from the pin test). The E doc uses GP14-18; only these numbers differ.
PINS = {"stop": 15, "resume": 14, "select": 13, "go": 10, "home": 11}   # GO moved off GP12 (faulty, Sat 5 Dec)

# What SELECT steps through: (screen text, voice/intent message)
CHOICES = [
    ("SCREWDRIVER", {"intent": "fetch", "tool": "screwdriver"}),
    ("CUTTER",      {"intent": "fetch", "tool": "cutter"}),
    ("PENCIL",      {"intent": "fetch", "tool": "pencil"}),
    ("LIP BALM",    {"intent": "fetch", "tool": "lip_balm"}),
    ("FORCEPS",     {"intent": "fetch", "tool": "forceps"}),
    ("CLAY BALL",   {"intent": "fetch", "tool": "clay_ball"}),   # pliers (tool3) retired Sun 6 Dec, as on the dashboard
    ("TIDY",        {"intent": "tidy", "tool": None}),
    ("DANCE",       {"intent": "dance", "tool": None}),
    ("UPRIGHT",     {"intent": "upright", "tool": None}),   # arm straight up and stays there; HOME brings it down
    ("OPEN JAW",    {"intent": "jaw_open", "tool": None}),
    ("CLOSE JAW",   {"intent": "jaw_close", "tool": None}),
    ("SPIN WRIST",  {"intent": "wrist_spin", "tool": None}),  # wrist turn end to end and back
]

SOCK_TIMEOUT_S = 2          # a network read/write/connect may wait at most this long
WATCHDOG_MS = 8000          # the main loop stuck this long -> the Pico restarts itself (max ~8.3 s)

T_ESTOP = "safety/estop"
T_INTENT = "voice/intent"
T_DISPLAY = "safety/display"  # supervisor's slow copy: state, reason, arm_busy (on change + 1 Hz)
MAX_AGE_MS = 2500           # safety/display older than this counts as missing
BRIEF_MS = 1500             # RESUME / SELECT stay on top this long
START_MS = 3000             # GO / HOME: if the arm hasn't started by then, nothing is running
DONE_MS = 1000              # GO / HOME: arm idle this long = the job is over
REASONS = {"estop": "stop pressed", "heartbeat_lost": "no signal", "hand_in_work_zone": "hand"}

led = Pin("LED", Pin.OUT)
buttons = {name: Pin(n, Pin.IN, Pin.PULL_UP) for name, n in PINS.items()}
was_up = {name: True for name in buttons}
last_press = {name: 0 for name in buttons}

try:
    from umqtt.simple import MQTTClient
except ImportError:
    MQTTClient = None
    print("!! umqtt missing: Thonny > Tools > Manage packages > 'umqtt.simple' > Install")

# ---------------- screen (optional: box still works without it) ----------------
oled = None
try:
    from ssd1306 import SSD1306_I2C
    i2c = I2C(0, sda=Pin(4), scl=Pin(5))
    found = i2c.scan()
    print("I2C scan:", found, "(60 = screen found)")
    if 60 in found:
        oled = SSD1306_I2C(128, 64, i2c)
except ImportError:
    print("!! ssd1306 missing: Thonny > Tools > Manage packages > 'ssd1306' > Install")
except Exception as e:
    print("screen problem:", e)

_small = framebuf.FrameBuffer(bytearray(8 * 8 * 16 // 8 + 16), 8 * 16, 8, framebuf.MONO_VLSB)


def big_text(text, x, y, scale=3):
    """Draw text with each pixel of the 8x8 font as a scale x scale block."""
    _small.fill(0)
    _small.text(text, 0, 0, 1)
    for px in range(len(text) * 8):
        for py in range(8):
            if _small.pixel(px, py):
                oled.fill_rect(x + px * scale, y + py * scale, scale, scale, 1)


# ---- anim start: a little animation top right (x 98-127, y 0-23), free next to a word of up to 4 letters ----
# Arm moving: a gripper opening and closing its jaws. Otherwise: a spinning pizza, still while not RUN/SLOW.
import math
ANIM_X = 98
ANIM_MS = 160               # ~6 frames a second; each frame is one screen write (~25 ms), the heartbeat waits at most that
_CX, _CY, _R = 113, 12, 10
_CRUST = [(round(_CX + _R * math.cos(math.radians(d))), round(_CY + _R * math.sin(math.radians(d))))
          for d in range(0, 361, 15)]
_CRUST_IN = [(round(_CX + (_R - 1) * math.cos(math.radians(d))), round(_CY + (_R - 1) * math.sin(math.radians(d))))
             for d in range(0, 361, 15)]
_JAW_GAPS = (1, 2, 4, 6, 8, 8, 6, 4, 2, 1)   # half the opening, frame by frame: open slowly, close, squeeze


def draw_anim(fb, step, moving, still):
    fb.fill_rect(ANIM_X, 0, 128 - ANIM_X, 24, 0)
    if moving:
        g = _JAW_GAPS[step % len(_JAW_GAPS)]
        fb.fill_rect(111, 0, 4, 5, 1)                       # wrist
        fb.fill_rect(_CX - g - 6, 5, 2 * g + 13, 3, 1)      # palm, as wide as the jaws are open
        fb.fill_rect(_CX - g - 6, 8, 3, 12, 1)              # left jaw
        fb.fill_rect(_CX + g + 4, 8, 3, 12, 1)              # right jaw
        fb.fill_rect(_CX - g - 3, 18, 2, 2, 1)              # tips bent inwards
        fb.fill_rect(_CX + g + 2, 18, 2, 2, 1)
        return
    for ring in (_CRUST, _CRUST_IN):                        # crust: two rings
        for i in range(len(ring) - 1):
            fb.line(ring[i][0], ring[i][1], ring[i + 1][0], ring[i + 1][1], 1)
    a = 0 if still else step * 20
    for k in range(4):                                      # pepperoni going round
        t = math.radians(a + k * 90)
        fb.fill_rect(round(_CX + 5 * math.cos(t)) - 1, round(_CY + 5 * math.sin(t)) - 1, 3, 3, 1)
    fb.fill_rect(_CX - 1, _CY - 1, 2, 2, 1)                 # and one in the middle
# ---- anim end ----


wlan = network.WLAN(network.STA_IF)
client = None
rx = b""                    # bytes received from the broker, not yet a whole message
RX_MAX = 4096
stopped = False
sel = 0
conn = "starting..."        # connection problem for the bottom line; "" when connected
note = ""                   # what the last button did (line above the bottom)
safety_state = None         # latest safety/state from the supervisor
safety_reason = None
safety_at = 0               # ticks_ms when it arrived
arm_busy = False
arm_at = 0
active = None               # button shown on top while its job runs: RESUME, SELECT, GO, HOME
active_at = 0
saw_busy = False            # GO/HOME: the arm has started moving since the press
idle_since = None
shown = None
anim_step = 0
last_anim = 0


def safety_word():
    if safety_state is None or time.ticks_diff(time.ticks_ms(), safety_at) > MAX_AGE_MS:
        return "----"
    return safety_state


def top_word():
    """Big word: STOP while this box is stopped, else the button whose job is running, else the status."""
    if stopped:
        return "STOP"
    return active or safety_word()


def status_line():
    """Bottom line, always the status: connection, else what the supervisor says."""
    if conn:
        return conn
    if stopped:
        return "STOP: button"
    word = safety_word()
    if word == "----":
        return "no supervisor"
    if word == "STOP":
        return "STOP: " + REASONS.get(safety_reason, "safety")
    return "safety: " + word


def show():
    global shown
    shown = (top_word(), status_line(), note, sel)
    if not oled:
        return
    top = shown[0]
    oled.fill(0)
    if len(top) <= 5:
        big_text(top, 0, 0, 3)              # 5 letters fit at 3x
    else:
        big_text(top, 0, 4, 2)              # RESUME, SELECT at 2x
    if (len(top) * 24 if len(top) <= 5 else len(top) * 16) <= ANIM_X - 2:
        draw_anim(oled, anim_step, arm_moving(), anim_still())
    oled.text("> " + CHOICES[sel][0], 0, 28)
    oled.text(note[:16], 0, 42)
    oled.text(shown[1][:16], 0, 56)
    oled.show()


def arm_moving():
    return arm_busy and time.ticks_diff(time.ticks_ms(), arm_at) < MAX_AGE_MS


def anim_still():
    return stopped or safety_word() not in ("RUN", "SLOW")


def refresh():
    if shown != (top_word(), status_line(), note, sel):
        show()


def activate(name):
    global active, active_at, saw_busy, idle_since
    active, active_at, saw_busy, idle_since = name, time.ticks_ms(), False, None


def update_active():
    """Drop the button from the top once its job is over."""
    global active, saw_busy, idle_since
    if active is None:
        return
    now = time.ticks_ms()
    if active in ("RESUME", "SELECT"):
        if time.ticks_diff(now, active_at) > BRIEF_MS:
            active = None
        return
    busy = arm_busy and time.ticks_diff(now, arm_at) < MAX_AGE_MS
    if busy:
        saw_busy, idle_since = True, None
    elif saw_busy:
        if idle_since is None:
            idle_since = now
        elif time.ticks_diff(now, idle_since) > DONE_MS:
            active = None
    elif time.ticks_diff(now, active_at) > START_MS:
        active = None                       # the arm never started


def on_mqtt(topic, data):
    global safety_state, safety_reason, safety_at, arm_busy, arm_at
    try:
        msg = json.loads(data.decode())
    except Exception:
        return
    if not isinstance(msg, dict):
        return
    if topic == T_DISPLAY.encode() and msg.get("state") in ("RUN", "SLOW", "STOP"):
        now = time.ticks_ms()
        safety_state, safety_reason, safety_at = msg["state"], msg.get("reason"), now
        arm_busy, arm_at = msg.get("arm_busy") is True, now


def set_status(text):
    """What the last button did."""
    global note
    note = text
    print(text)
    show()


def set_conn(text):
    """Connection state for the bottom line ("" = connected)."""
    global conn
    conn = text
    print(text or "connected")
    show()


OFFLINE = WIFI_PASS == "PUT-THE-PASSWORD-HERE"   # no password yet -> buttons-only test mode


def start_wifi():
    """Start connecting, but don't wait: the buttons keep working meanwhile."""
    if OFFLINE:
        set_conn("offline test")
        return
    wlan.active(True)
    try:
        wlan.config(pm=0xa11140)            # Wi-Fi power saving off: it delays messages by up to ~0.5 s
    except Exception as e:
        print("could not turn off Wi-Fi power saving:", e)
    wlan.connect(WIFI_SSID, WIFI_PASS)
    set_conn("wifi...")


clock_ok = False


def sync_clock():
    """Set the Pico's clock from the internet so ts is real Unix time (needs router internet)."""
    global clock_ok
    if clock_ok:
        return
    try:
        import ntptime
        ntptime.settime()
        clock_ok = True
        print("clock synced:", time.time())
    except Exception as e:
        print("clock not synced (no internet?) -> ts is not real time:", e)


class TimedSock:
    """umqtt switches the socket to 'wait forever' for each message it reads; a message cut off by a
    Wi-Fi hiccup then hung the box (Sat 5 Dec). Here 'wait forever' means wait SOCK_TIMEOUT_S, so a
    stalled read raises an error and the loop reconnects instead."""

    def __init__(self, sock, timeout):
        self._sock, self._timeout = sock, timeout

    def setblocking(self, flag):
        if flag:
            self._sock.settimeout(self._timeout)
        else:
            self._sock.setblocking(False)

    def __getattr__(self, name):
        return getattr(self._sock, name)


def poll_mqtt():
    """Take whatever the broker has sent, without ever waiting, and hand each whole message to on_mqtt.
    (umqtt's check_msg waits for the rest of a half-arrived message; with 20 messages a second
    those waits held up the heartbeat by up to 1.3 s, Sat 5 Dec.)"""
    global rx
    sock = client.sock
    sock.setblocking(False)
    try:
        data = sock.read(512)
    finally:
        sock.setblocking(True)              # back to the 2 s limit for publishing
    if data is None:
        return                              # nothing new
    if data == b"":
        raise OSError("broker closed the connection")
    rx += data
    if len(rx) > RX_MAX:
        raise OSError("receive buffer overflow")
    while len(rx) >= 2:
        size, mult, i = 0, 1, 1             # MQTT "remaining length": 1-4 bytes, 7 bits each
        while True:
            if i >= len(rx):
                return                      # length not complete yet
            b = rx[i]
            size += (b & 0x7F) * mult
            mult *= 128
            i += 1
            if not b & 0x80:
                break
        if len(rx) < i + size:
            return                          # rest still on its way: keep it for the next call
        kind, body, rx = rx[0], rx[i:i + size], rx[i + size:]
        if kind & 0xF0 == 0x30 and len(body) >= 2:      # PUBLISH; others (PINGRESP...) ignored
            tlen = body[0] << 8 | body[1]
            pos = 2 + tlen + (2 if kind & 0x06 else 0)  # QoS > 0 carries a packet id
            on_mqtt(body[2:2 + tlen], body[pos:])


def connect_mqtt():
    global client, rx
    if MQTTClient is None or not wlan.isconnected():
        return
    try:
        c = MQTTClient("stopbox", BROKER, port=PORT, keepalive=30)
        c.set_callback(on_mqtt)
        c.connect(timeout=SOCK_TIMEOUT_S)
        c.sock = TimedSock(c.sock, SOCK_TIMEOUT_S)
        c.subscribe(T_DISPLAY)
        client = c
        rx = b""
        set_conn("")
    except Exception as e:
        client = None
        print("Broker FAILED at", BROKER, "->", e)
        set_conn("no broker")


def publish(topic, msg, quiet=False):
    global client
    msg["ts"] = time.time()                 # every message carries ts (Unix seconds)
    data = json.dumps(msg)
    if not quiet:
        print("SEND", topic, data)
    if client:
        try:
            client.publish(topic, data)
        except Exception as e:
            print("send failed:", e)
            client = None
            set_conn("no broker")


hb_seq = 0
import os
BOOT_ID = int.from_bytes(os.urandom(3), "big")   # new on every start: safety restarts its seq check


def estop_msg():
    """common/topics.md: {"pressed": bool, "seq", "ts"}. The same message also goes out over the USB cable
    (safety/usb_bridge.py on the Mac passes it on): Wi-Fi lagged up to 1 s at times (Sat 5 Dec), USB doesn't.
    seq counts up (per start, BOOT_ID), so safety drops a late Wi-Fi copy of a message USB already delivered."""
    global hb_seq
    hb_seq += 1
    print("HB", BOOT_ID, hb_seq, 1 if stopped else 0)
    return {"pressed": stopped, "boot": BOOT_ID, "seq": hb_seq}


def on_press(name):
    global stopped, sel
    if name == "stop":
        stopped = True
        publish(T_ESTOP, estop_msg())
        set_status("press RESUME")
    elif name == "resume":
        stopped = False
        publish(T_ESTOP, estop_msg())
        activate("RESUME")
        set_status("stop cleared")
    elif name == "select":
        sel = (sel + 1) % len(CHOICES)
        activate("SELECT")
        set_status("")                      # screen only, no message
    elif name == "go":
        if stopped:
            set_status("press RESUME")
            return
        msg = dict(CHOICES[sel][1])
        msg["text"] = "button GO"
        publish(T_INTENT, msg)
        activate("GO")
        set_status("sent " + CHOICES[sel][0])
    elif name == "home":
        publish(T_INTENT, {"intent": "home", "tool": None, "text": "button HOME"})
        activate("HOME")
        set_status("sent HOME")


# ---------------- start ----------------
show()
start_wifi()
print("Ready - press the buttons.")

last_beat = 0
last_retry = time.ticks_ms()
last_wifi_try = time.ticks_ms()
last_blink = 0
# Watchdog: once started it can't be stopped. If the loop below stops for WATCHDOG_MS (a hang, a crash,
# or Ctrl-C from mpremote/Thonny) the Pico restarts and main.py runs again. Safety sees no heartbeat
# meanwhile and holds the arm.
wdt = WDT(timeout=WATCHDOG_MS)

while True:
    wdt.feed()
    now = time.ticks_ms()

    # buttons: act once on the press (not while held); ignore bounces for 50 ms
    for name, pin in buttons.items():
        up = pin.value() == 1
        if was_up[name] and not up and time.ticks_diff(now, last_press[name]) > 50:
            last_press[name] = now
            print("button:", name.upper())
            on_press(name)
        if not was_up[name] and up:
            last_press[name] = now          # bounce on release is ignored too
        was_up[name] = up

    # heartbeat: 10x per second, so safety notices if the box dies and one lost message isn't a 0.5 s gap
    if time.ticks_diff(now, last_beat) >= 100:
        last_beat = now
        publish(T_ESTOP, estop_msg(), quiet=True)

    # read the supervisor's safety/state (never waits), and redraw if the big word changed
    if client:
        try:
            poll_mqtt()
        except Exception as e:
            print("receive failed:", e)
            client = None
            set_conn("no broker")
    update_active()
    refresh()

    # the little animation: a new frame every ANIM_MS while there is something moving to show
    if oled and (arm_moving() or not anim_still()) and time.ticks_diff(now, last_anim) >= ANIM_MS:
        last_anim = now
        anim_step += 1
        show()

    # (re)connect in the background: check every 3 s, never blocks the buttons for long
    if not OFFLINE and client is None and time.ticks_diff(now, last_retry) > 3000:
        last_retry = now
        if wlan.isconnected():
            print("Wi-Fi OK, my address:", wlan.ifconfig()[0])
            sync_clock()
            connect_mqtt()
        elif time.ticks_diff(now, last_wifi_try) > 15000:
            last_wifi_try = now
            set_conn("no wifi, retry")
            wlan.connect(WIFI_SSID, WIFI_PASS)

    # LED status
    period = 150 if stopped else (700 if client is None else 0)
    if period == 0:
        led.on()
    elif time.ticks_diff(now, last_blink) > period:
        last_blink = now
        led.toggle()

    time.sleep_ms(5)
