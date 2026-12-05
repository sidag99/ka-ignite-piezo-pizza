"""Vision node (C): owns the overhead RealSense and publishes vision/tools (5 Hz) and vision/hand (every frame, ~30 Hz).

Run on the Pi from this folder (needs calib.json from calibrate.py; the camera must not move after calibration):
    python vision_node.py --host 192.168.10.27        publish to the broker on the Mac
    python vision_node.py --dry                        print instead of publishing
    python vision_node.py --dry --show                 + debug window (VNC)
    python vision_node.py --dry --snap out.jpg         + save one annotated picture every second
    --no-tools / --no-hands / --no-side / --no-thermal to switch parts off
Start with the mat clear of hands: the first second records the empty-mat depth.

Fail-safe (C11): if any camera in use stops, the node exits and both topics stop. E's supervisor treats a
missing vision/hand as STOP. Never publishes "no hand" without a fresh frame.
"""
import argparse, json, time
import cv2
from mat import Overhead

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--host", default="localhost", help="MQTT broker (the Mac, 192.168.10.27)")
ap.add_argument("--port", type=int, default=1883)
ap.add_argument("--dry", action="store_true", help="print instead of publishing")
ap.add_argument("--show", action="store_true", help="debug window (VNC)")
ap.add_argument("--snap", help="save an annotated picture here every second")
ap.add_argument("--no-tools", action="store_true")
ap.add_argument("--no-hands", action="store_true")
ap.add_argument("--no-side", action="store_true", help="don't use the side camera")
ap.add_argument("--no-thermal", action="store_true", help="don't use the thermal camera")
args = ap.parse_args()

TOOLS_HZ, HAND_HZ = 5, 30         # hands on every RealSense frame (30 fps); the contract asks for >= 10 Hz

cam = Overhead()
print(cam.info(), flush=True)
tools = hands = None
if not args.no_tools:
    from tools import ToolFinder
    tools = ToolFinder(cam)
if not args.no_hands:
    from hands import HandFinder
    hands = HandFinder(cam, side=not args.no_side, thermal=not args.no_thermal)
    print(hands.status(), flush=True)

pub = None
if not args.dry:
    import paho.mqtt.client as mqtt
    pub = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    pub.connect(args.host, args.port, 30)
    pub.loop_start()
print("dry run" if args.dry else f"publishing to {args.host}:{args.port}", flush=True)


def send(topic, payload):
    msg = json.dumps(payload)
    if pub: pub.publish(topic, msg)
    else: print(topic, msg, flush=True)


# Watchdog: if the loop gets no frame for WATCHDOG_S (a hung camera driver after an unplug can block for ~17 s),
# end the process at once. Publishing has already stopped by then; this just makes the exit fast and clear.
WATCHDOG_S = 1.5
last_frame = [time.time()]


def watchdog():
    import os, sys
    while True:
        time.sleep(0.2)
        if time.time() - last_frame[0] > WATCHDOG_S:
            print(f"watchdog: no camera frame for {WATCHDOG_S} s, exiting", file=sys.stderr, flush=True)
            os._exit(2)


import threading
threading.Thread(target=watchdog, daemon=True).start()
next_tools = next_hand = next_snap = 0.0
try:
    while True:
        col, dep = cam.frames()                             # raises if the RealSense stops -> exit
        last_frame[0] = time.time()
        now = time.time()
        draw = col.copy() if (args.show or args.snap) else None
        hand_ran = False
        if hands and now >= next_hand:
            next_hand = now + 0.8 / HAND_HZ          # slack so frame jitter does not skip a frame
            send("vision/hand", hands.find(col, dep, draw))
            hand_ran = True
            if args.dry: print("  hand detail", hands.detail, flush=True)
        if tools and now >= next_tools:
            next_tools = now + 1.0 / TOOLS_HZ
            send("vision/tools", tools.find(col, dep, draw))
        if args.snap and now >= next_snap and draw is not None and (hand_ran or not hands):   # snap with the overlay
            next_snap = now + 1.0
            cv2.imwrite(args.snap % int(now) if "%" in args.snap else args.snap, draw)   # "snap_%d.jpg" keeps them all
        if args.show:
            cv2.imshow("vision", draw)
            if cv2.waitKey(1) & 0xFF in (ord('q'), 27): break
finally:
    try:
        cam.stop()
    except RuntimeError:
        pass                                                # camera already gone (unplugged); keep the real error
    if pub: pub.loop_stop(); pub.disconnect()
    cv2.destroyAllWindows()
