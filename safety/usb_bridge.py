"""Stop box over USB (E, safety): passes the box's heartbeat from its USB cable to safety/estop.

The box sends every safety/estop message over Wi-Fi AND prints it on its USB cable as a line
"HB <boot> <seq> <pressed 0/1>". This program reads those lines and publishes the same message, so the
supervisor gets the heartbeat even when Wi-Fi lags (on Sat 5 Dec it lagged up to 1 s, each lag a STOP).
Both copies carry the same boot + seq; the supervisor drops whichever copy arrives second.

It only passes messages on: it never makes one up. If the cable is pulled or this program stops, the
Wi-Fi copies keep coming; if both stop, the supervisor sees no heartbeat for 0.5 s and says STOP.

Run on the Mac, next to the supervisor (the box's cable plugged into the Mac):
    uvx --with paho-mqtt --with pyserial python safety/usb_bridge.py
Stop it before flashing the box with mpremote: only one program can hold the box's USB port.
"""
from __future__ import annotations

import argparse
import json
import time

import paho.mqtt.client as mqtt
import serial
from serial.tools import list_ports

PICO_VID = 0x2E8A        # Raspberry Pi (the stop box's Pico 2 W); the arm's USB adapter is a different maker


def parse(line: str) -> dict | None:
    """'HB <boot> <seq> <pressed>' -> the safety/estop message, or None for any other line."""
    parts = line.split()
    if len(parts) != 4 or parts[0] != "HB":
        return None
    try:
        boot, seq, pressed = int(parts[1]), int(parts[2]), int(parts[3])
    except ValueError:
        return None
    if pressed not in (0, 1):
        return None
    return {"pressed": pressed == 1, "boot": boot, "seq": seq, "ts": time.time(), "via": "usb"}


def find_box(port: str | None) -> str | None:
    if port:
        return port
    for p in list_ports.comports():
        if p.vid == PICO_VID:
            return p.device
    return None


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost", help="MQTT broker")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--serial", default=None, help="the box's USB port (default: find the Pico by its USB id)")
    args = ap.parse_args()

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="stopbox-usb-bridge")
    client.connect(args.host, args.port, keepalive=10)
    client.loop_start()

    state = None
    while True:
        dev = find_box(args.serial)
        if dev is None:
            if state != "no box":
                print(time.strftime("%H:%M:%S"), "no stop box on USB (Wi-Fi copies still count); looking...", flush=True)
                state = "no box"
            time.sleep(0.5)
            continue
        try:
            with serial.Serial(dev, 115200, timeout=0.2) as ser:
                print(time.strftime("%H:%M:%S"), "reading the stop box on", dev, flush=True)
                state = "reading"
                buf = b""
                while True:
                    buf += ser.read(256)
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        msg = parse(raw.decode(errors="replace"))
                        if msg is not None:
                            client.publish("safety/estop", json.dumps(msg))
                    if len(buf) > 4096:
                        buf = b""
        except (serial.SerialException, OSError) as e:
            print(time.strftime("%H:%M:%S"), "lost the stop box's USB:", e, flush=True)
            state = "lost"
            time.sleep(0.5)


if __name__ == "__main__":
    main()
