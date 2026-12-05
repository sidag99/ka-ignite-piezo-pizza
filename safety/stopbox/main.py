# Piezo Pizza - stop box (E5), Raspberry Pi Pico 2 W, MicroPython
#
# Buttons (each between its pin and GND, internal pull-up, pressed = 0):
#   STOP    -> safety/estop {"pressed": true} (stays until RESUME)
#   RESUME  -> safety/estop {"pressed": false} (nothing moves until a new command)
#   SELECT  -> steps the screen: screwdriver > cutter > tool 3 > tidy > dance (sends nothing)
#   GO      -> runs what the screen shows (voice/intent). Does nothing while STOPPED.
#   HOME    -> voice/intent home (ends the job, arm goes home. Not a safety stop.)
# safety/estop is sent 5x per second all the time, so safety knows the box is alive.
#
# Screen: Joy-IT SBC-OLED01 V2 (SSD1306, 128x64, I2C 0x3C): SDA GP4, SCL GP5, VCC 3V3(OUT), GND.
# Onboard LED: slow blink = no Wi-Fi/broker, solid = ready, fast blink = STOPPED.
# Save this file ON THE PICO as main.py -> it runs by itself when the Pico gets power.

import network
import time
import json
import framebuf
from machine import Pin, I2C

# ---------------- fill these in ----------------
WIFI_SSID = "Piezo"
WIFI_PASS = "PUT-THE-PASSWORD-HERE"   # real password only on the Pico, never in the repo
BROKER = "192.168.10.27"
PORT = 1883
# -----------------------------------------------

# Our wiring (from the pin test). The E doc uses GP14-18; only these numbers differ.
PINS = {"stop": 15, "resume": 14, "select": 13, "go": 12, "home": 11}

# What SELECT steps through: (screen text, voice/intent message)
CHOICES = [
    ("SCREWDRIVER", {"intent": "fetch", "tool": "screwdriver"}),
    ("CUTTER",      {"intent": "fetch", "tool": "cutter"}),
    ("TOOL 3",      {"intent": "fetch", "tool": "tool3"}),
    ("TIDY",        {"intent": "tidy", "tool": None}),
    ("DANCE",       {"intent": "dance", "tool": None}),
]

T_ESTOP = "safety/estop"
T_INTENT = "voice/intent"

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


wlan = network.WLAN(network.STA_IF)
client = None
stopped = False
sel = 0
status = "starting..."


def show():
    if not oled:
        return
    oled.fill(0)
    big_text("STOP" if stopped else "RUN", 0, 0)
    oled.text("> " + CHOICES[sel][0], 0, 32)
    oled.text(status[:16], 0, 54)
    oled.show()


def set_status(text):
    global status
    status = text
    print(text)
    show()


OFFLINE = WIFI_PASS == "PUT-THE-PASSWORD-HERE"   # no password yet -> buttons-only test mode


def start_wifi():
    """Start connecting, but don't wait: the buttons keep working meanwhile."""
    if OFFLINE:
        set_status("offline test")
        return
    wlan.active(True)
    wlan.connect(WIFI_SSID, WIFI_PASS)
    set_status("wifi...")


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


def connect_mqtt():
    global client
    if MQTTClient is None or not wlan.isconnected():
        return
    try:
        c = MQTTClient("stopbox", BROKER, port=PORT, keepalive=30)
        c.connect()
        client = c
        set_status("ready")
    except Exception as e:
        client = None
        print("Broker FAILED at", BROKER, "->", e)
        set_status("no broker")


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
            set_status("no broker")


def estop_msg():
    return {"pressed": stopped}             # common/topics.md: {"pressed": bool, "ts"}


def on_press(name):
    global stopped, sel
    if name == "stop":
        stopped = True
        publish(T_ESTOP, estop_msg())
        set_status("press RESUME")
    elif name == "resume":
        stopped = False
        publish(T_ESTOP, estop_msg())
        set_status("released")
    elif name == "select":
        sel = (sel + 1) % len(CHOICES)
        set_status("")                      # screen only, no message
    elif name == "go":
        if stopped:
            set_status("press RESUME")
            return
        msg = dict(CHOICES[sel][1])
        msg["text"] = "button GO"
        publish(T_INTENT, msg)
        set_status("GO sent")
    elif name == "home":
        publish(T_INTENT, {"intent": "home", "tool": None, "text": "button HOME"})
        set_status("HOME sent")


# ---------------- start ----------------
show()
start_wifi()
print("Ready - press the buttons.")

last_beat = 0
last_retry = time.ticks_ms()
last_wifi_try = time.ticks_ms()
last_blink = 0

while True:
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

    # heartbeat: 5x per second, so safety notices if the box dies
    if time.ticks_diff(now, last_beat) >= 200:
        last_beat = now
        publish(T_ESTOP, estop_msg(), quiet=True)

    # (re)connect in the background: check every 3 s, never blocks the buttons for long
    if not OFFLINE and client is None and time.ticks_diff(now, last_retry) > 3000:
        last_retry = now
        if wlan.isconnected():
            print("Wi-Fi OK, my address:", wlan.ifconfig()[0])
            sync_clock()
            connect_mqtt()
        elif time.ticks_diff(now, last_wifi_try) > 15000:
            last_wifi_try = now
            set_status("no wifi, retry")
            wlan.connect(WIFI_SSID, WIFI_PASS)

    # LED status
    period = 150 if stopped else (700 if client is None else 0)
    if period == 0:
        led.on()
    elif time.ticks_diff(now, last_blink) > period:
        last_blink = now
        led.toggle()

    time.sleep_ms(5)
