"""Vision node (C): owns the overhead RealSense and publishes vision/tools (5 Hz) and vision/hand (--hand-hz, default 19 Hz).

Run on the Pi from this folder (needs calib.json from calibrate.py; the camera must not move after calibration):
    python vision_node.py --host 192.168.10.27        publish to the broker on the Mac
    python vision_node.py --dry                        print instead of publishing
    python vision_node.py --dry --show                 + debug window (VNC)
    python vision_node.py --dry --snap out.jpg         + save one annotated picture every second
    python vision_node.py --host ... --view /dev/shm/vision_view.jpg   + live picture for viewer.py (VNC)
    python vision_node.py --remote --host localhost --hand-hz 30     on the Mac, cameras from the Pi's cam_server.py
    --no-tools / --no-hands / --no-side / --no-thermal to switch parts off
Start with the mat clear of hands: the first second records the empty-mat depth.

Fail-safe (C11): if any camera in use stops, the node exits and both topics stop. E's supervisor treats a
missing vision/hand as STOP. Never publishes "no hand" without a fresh frame.
"""
import argparse, json, os, time
import numpy as np
import cv2
from mat import Overhead

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--host", default="localhost", help="MQTT broker (the Mac, 192.168.10.27)")
ap.add_argument("--port", type=int, default=1883)
ap.add_argument("--dry", action="store_true", help="print instead of publishing")
ap.add_argument("--show", action="store_true", help="debug window (VNC)")
ap.add_argument("--snap", help="save an annotated picture here every second")
ap.add_argument("--view", help="write a live annotated picture here ~10 times a second (e.g. /dev/shm/vision_view.jpg; watch it with viewer.py)")
ap.add_argument("--hand-hz", type=float, default=19, help="vision/hand rate (contract >= 10; 30 = every frame, runs the Pi hot)")
ap.add_argument("--remote", action="store_true", help="cameras from the Pi's cam_server.py over MQTT (on the Mac; see mac/ALL_ON_MAC.md)")
ap.add_argument("--tools", choices=["mac", "hsv"], default="mac",
                help="mac: names and boxes from the Mac's detector (vision/detections, mac/detector_node.py); hsv: tape colours")
ap.add_argument("--no-tools", action="store_true")
ap.add_argument("--no-hands", action="store_true")
ap.add_argument("--no-side", action="store_true", help="don't use the side camera")
ap.add_argument("--no-thermal", action="store_true", help="don't use the thermal camera")
args = ap.parse_args()
HAND_HZ = args.hand_hz

TOOLS_HZ = 5

feed = None
if args.remote:
    from remote import Feed, RemoteOverhead, RemoteCap, RemoteThermal
    feed = Feed(args.host, args.port)
    cam = RemoteOverhead(feed)
else:
    cam = Overhead()
print(cam.info(), flush=True)
tools = hands = None
if not args.no_tools:
    from tools import ToolFinder, Detections
    tools = ToolFinder(cam, Detections(args.host, args.port) if args.tools == "mac" else None)
    print(f"tools: {args.tools} mode", flush=True)
if not args.no_hands:
    from hands import HandFinder
    hands = HandFinder(cam, side=not args.no_side, thermal=not args.no_thermal, side_hz=HAND_HZ,
                       side_cap=RemoteCap(feed) if feed else None,
                       thermal_factory=(lambda: RemoteThermal(feed)) if feed else None)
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
next_tools = next_hand = next_snap = next_view = 0.0
VIEW_HZ = 10


def thermal_img(hf):
    """Thermal frame as a 480x360 colour picture with temperatures, or a grey 'off' panel."""
    out = np.full((360, 480, 3), 40, np.uint8)
    th = getattr(hf, "thermal", None) if hf else None
    if th is None or th.frame is None:
        cv2.putText(out, "thermal off", (150, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 200), 2); return out
    t = th.frame
    # show it the way the webcam sees it: the mount is upside down; calib_thermal.json's signs say which axes flip
    if th.A[1, 1] < 0: t = t[::-1, :]
    if th.A[0, 0] < 0: t = t[:, ::-1]
    lo, hi = float(np.median(t)) - 2, max(float(t.max()), float(np.median(t)) + 6)
    n = np.clip((t - lo) / (hi - lo) * 255, 0, 255).astype(np.uint8)
    out = cv2.applyColorMap(cv2.resize(n, (480, 360), interpolation=cv2.INTER_CUBIC), cv2.COLORMAP_INFERNO)
    cv2.putText(out, f"thermal  max {t.max():.1f} C  room {np.median(t):.1f} C", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return out


def write_view(draw, hf, msg):
    """2x2 picture: overhead (annotated) | table webcam (annotated) / thermal | status."""
    a = cv2.resize(draw, (480, 360))
    b = cv2.resize(hf.side_view, (480, 360)) if hf is not None and hf.side_view is not None else np.full((360, 480, 3), 40, np.uint8)
    c = thermal_img(hf)
    d = np.full((360, 480, 3), 25, np.uint8)
    lines = [time.strftime("%H:%M:%S"), "publishing" if pub else "dry run"]
    if msg:
        lines += [f"hand: {'YES' if msg['present'] else 'no'}   zone: {msg['zone']}", f"source: {msg['source']}   dist_mm: {msg['dist_mm']}"]
    if hf is not None:
        lines += [f"{k}: {v}" for k, v in hf.detail.items()]
    for i, l in enumerate(lines):
        col_ = (0, 0, 255) if (msg and msg["present"] and l.startswith("hand")) else (230, 230, 230)
        cv2.putText(d, l, (12, 34 + i * 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col_, 2)
    img = np.vstack([np.hstack([a, b]), np.hstack([c, d])])
    tmp = args.view + ".tmp.jpg"
    cv2.imwrite(tmp, img, [cv2.IMWRITE_JPEG_QUALITY, 80]); os.replace(tmp, args.view)


last_msg = None
try:
    while True:
        col, dep = cam.frames()                             # raises if the RealSense stops -> exit
        last_frame[0] = time.time()
        now = time.time()
        view_now = bool(args.view) and now >= next_view
        draw = col.copy() if (args.show or args.snap or view_now) else None
        hand_ran = False
        if hands and now >= next_hand:
            next_hand = max(next_hand + 1.0 / HAND_HZ, now - 0.5 / HAND_HZ)   # average HAND_HZ on the 30 fps frame grid
            last_msg = hands.find(col, dep, draw)
            send("vision/hand", last_msg)
            hand_ran = True
            if args.dry: print("  hand detail", hands.detail, flush=True)
        if tools and now >= next_tools:
            next_tools = now + 1.0 / TOOLS_HZ
            send("vision/tools", tools.find(col, dep, draw))
        if args.snap and now >= next_snap and draw is not None and (hand_ran or not hands):   # snap with the overlay
            next_snap = now + 1.0
            cv2.imwrite(args.snap % int(now) if "%" in args.snap else args.snap, draw)   # "snap_%d.jpg" keeps them all
        if view_now and draw is not None:
            next_view = now + 1.0 / VIEW_HZ
            try:
                write_view(draw, hands, last_msg)
            except Exception as e:                          # the live view must never stop the safety node
                print("view:", e, flush=True)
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
