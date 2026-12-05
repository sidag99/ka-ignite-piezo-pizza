# Piezo Pizza - gripper piezo node (Raspberry Pi Pico 2 W, MicroPython)
#
# Reads the DFRobot Piezo Disk Vibration Sensor V2 in the fixed gripper pad and sends
#   gripper/piezo  {"level": int, "contact": bool, "touch": bool, "press": bool, "ts"}
#   20x per second, AND straight away when contact/touch/press starts (no waiting).
# level   = highest reading in the last 50 ms (0..65535).
# contact = the jaws just touched something (light): above CONTACT_LEVEL for >= 10 ms.
#           gripper.py stops closing on this for delicate things.
# touch   = a tap or press: above TOUCH_LEVEL for >= 15 ms (a single noise blip doesn't count).
# press   = a long one (squeeze / pull): above TOUCH_LEVEL for >= 60 ms.
#
# CALIBRATE contact (Thonny shows "max 1s: ..." every second):
#   1. let the gripper open/close on AIR (nothing between the jaws) and move the arm
#      -> the biggest "max 1s" you see is the noise.
#   2. set CONTACT_LEVEL about 1.5x that noise (but under the touch level).
#
# Wiring (Pico chip up, USB at top):
#   sensor green (signal) -> GP26 (right side, 10th pin from top)
#   sensor red   (+)      -> 3V3 OUT (right side, 5th pin from top)
#   sensor black (-)      -> GND
#
# Measured Sat 5 Dec, disc glued in the pad: rest 30-460, short taps 3000-6600 (20-40 ms),
# long taps 6900-12600 (80+ ms). Not yet measured: the arm moving (check it doesn't trigger).
#
# Onboard LED: slow blink = no Wi-Fi/broker, on = ready, flicker = touch.
# Save ON THE PICO as main.py. Topic gripper/piezo is new: E adds it to common/topics.md.

import network
import time
import json
from machine import ADC, Pin

# ---------------- fill these in (password only on the Pico, never in the repo) ----------------
WIFI_SSID = "Piezo"
WIFI_PASS = "PUT-THE-PASSWORD-HERE"
BROKER = "192.168.10.27"
PORT = 1883
# -----------------------------------------------------------------------------------------------

CONTACT_LEVEL = 1200    # light contact. Rest is under ~500. CALIBRATE (see top)
CONTACT_SAMPLES = 2     # in a row, at 200 Hz = 10 ms -> contact
TOUCH_LEVEL = 2500      # rest is under ~500, weakest short tap ~3000. Raise it if arm movement triggers it
TOUCH_SAMPLES = 3       # in a row, at 200 Hz = 15 ms  -> touch
PRESS_SAMPLES = 12      # in a row, at 200 Hz = 60 ms  -> press
SAMPLE_MS = 5           # 200 samples per second
BURST = 8               # each sample = highest of 8 quick readings (catches short spikes)
SEND_MS = 50            # 20 messages per second
TOPIC = "gripper/piezo"

adc = ADC(26)
led = Pin("LED", Pin.OUT)

try:
    from umqtt.simple import MQTTClient
except ImportError:
    MQTTClient = None
    print("!! umqtt missing: Thonny > Tools > Manage packages > 'umqtt.simple' > Install")

OFFLINE = WIFI_PASS == "PUT-THE-PASSWORD-HERE"
wlan = network.WLAN(network.STA_IF)
client = None
clock_ok = False


def start_wifi():
    if OFFLINE:
        print("offline test: printing only")
        return
    wlan.active(True)
    try:
        wlan.config(pm=0xa11140)            # Wi-Fi power saving off (it delays messages)
    except Exception:
        pass
    wlan.connect(WIFI_SSID, WIFI_PASS)
    print("wifi...")


def connect():
    global client, clock_ok
    if not clock_ok:
        try:
            import ntptime
            ntptime.settime()
            clock_ok = True
        except Exception:
            pass
    try:
        c = MQTTClient("gripper-piezo", BROKER, port=PORT, keepalive=30)
        c.connect()
        client = c
        print("broker OK", BROKER)
    except Exception as e:
        client = None
        print("broker failed:", e)


start_wifi()
peak = 0
peak_1s = 0
above = 0
above_c = 0
contact = False
touch = False
press = False
last_send = time.ticks_ms()
last_retry = last_send
last_blink = last_send
last_show = last_send


def send(now):
    global client
    msg = json.dumps({"level": peak, "contact": contact, "touch": touch, "press": press,
                      "ts": time.time()})
    if client:
        try:
            client.publish(TOPIC, msg)
        except Exception as e:
            print("send failed:", e)
            client = None
    if OFFLINE or touch or contact:
        print(msg)                          # shows every contact/tap in Thonny

while True:
    now = time.ticks_ms()
    v = 0
    for _ in range(BURST):
        v = max(v, adc.read_u16())
    peak = max(peak, v)
    peak_1s = max(peak_1s, v)
    above_c = above_c + 1 if v > CONTACT_LEVEL else 0
    above = above + 1 if v > TOUCH_LEVEL else 0
    new = False                             # something just started -> send now, don't wait
    if above_c == CONTACT_SAMPLES:
        contact = new = True
    if above == TOUCH_SAMPLES:
        touch = new = True
    if above == PRESS_SAMPLES:
        press = new = True
    contact = contact or above_c >= CONTACT_SAMPLES
    touch = touch or above >= TOUCH_SAMPLES
    press = press or above >= PRESS_SAMPLES

    if new or time.ticks_diff(now, last_send) >= SEND_MS:
        last_send = now
        send(now)
        led.value(0 if contact else (1 if client else led.value()))
        peak, contact, touch, press = 0, False, False, False

    if time.ticks_diff(now, last_show) >= 1000:
        last_show = now
        print("max 1s:", peak_1s)           # for calibrating CONTACT_LEVEL
        peak_1s = 0

    if not OFFLINE and client is None and time.ticks_diff(now, last_retry) > 3000:
        last_retry = now
        if wlan.isconnected():
            connect()
        else:
            print("no wifi yet")

    if client is None and time.ticks_diff(now, last_blink) > 700:
        last_blink = now
        led.toggle()

    time.sleep_ms(SAMPLE_MS)
