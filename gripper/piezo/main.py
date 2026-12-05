# Piezo Pizza - gripper piezo node (Raspberry Pi Pico 2 W, MicroPython)
#
# Reads the DFRobot Piezo Disk Vibration Sensor V2 in the fixed gripper pad and sends
#   gripper/piezo  {"level": int, "touch": bool, "press": bool, "ts"}   20x per second
# level = highest reading in the last 50 ms (0..65535).
# touch = any tap or press: above TOUCH_LEVEL for >= 15 ms (a single noise blip doesn't count).
# press = a long one (squeeze / firm grip / pull): above TOUCH_LEVEL for >= 60 ms.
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

TOUCH_LEVEL = 2500      # rest is under ~500, weakest short tap ~3000. Raise it if arm movement triggers it
TOUCH_SAMPLES = 3       # in a row, at 200 Hz = 15 ms  -> touch
PRESS_SAMPLES = 12      # in a row, at 200 Hz = 60 ms  -> press
SAMPLE_MS = 5           # 200 readings per second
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
above = 0
touch = False
press = False
last_send = time.ticks_ms()
last_retry = last_send
last_blink = last_send

while True:
    now = time.ticks_ms()
    v = adc.read_u16()
    peak = max(peak, v)
    above = above + 1 if v > TOUCH_LEVEL else 0
    if above >= TOUCH_SAMPLES:
        touch = True
    if above >= PRESS_SAMPLES:
        press = True

    if time.ticks_diff(now, last_send) >= SEND_MS:
        last_send = now
        msg = json.dumps({"level": peak, "touch": touch, "press": press, "ts": time.time()})
        if client:
            try:
                client.publish(TOPIC, msg)
            except Exception as e:
                print("send failed:", e)
                client = None
        if OFFLINE or touch:
            print(msg)                      # shows every tap in Thonny
        led.value(0 if touch else (1 if client else led.value()))
        peak, touch, press = 0, False, False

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
