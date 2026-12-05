"""Live view of a camera stream from cam_server.py (any cam/* JPEG topic), with the mat markers marked.

    python stream_view.py                      cam/overhead (RealSense colour), q or Esc closes
    python stream_view.py cam/side             table webcam;  --host localhost on the Mac
For aiming the overhead camera: each ArUco marker found is outlined with its id; the top line says which of
0-3 are in view. All four must be in view (with some margin) before calibrate.py. Never opens a camera itself.
"""
import argparse, base64, json, threading, time
import numpy as np, cv2
import paho.mqtt.client as mqtt

ap = argparse.ArgumentParser()
ap.add_argument("topic", nargs="?", default="cam/overhead")
ap.add_argument("--host", default="192.168.10.27")
args = ap.parse_args()

det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
cv_, box = threading.Condition(), {"p": None, "n": 0}


def on(c, u, m):
    with cv_:
        box["p"], box["n"] = m.payload, box["n"] + 1; cv_.notify_all()


c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
c.on_connect = lambda cl, *a: cl.subscribe(args.topic)
c.on_message = on
c.connect(args.host, 1883, 10); c.loop_start()
win = f"{args.topic} (stream)"
cv2.namedWindow(win, cv2.WINDOW_NORMAL); cv2.resizeWindow(win, 960, 720)
seen_n, times, img = 0, [], None
while True:
    with cv_:
        cv_.wait_for(lambda: box["n"] > seen_n, timeout=0.5)
        p, n = box["p"], box["n"]
    if n > seen_n and p is not None:
        seen_n = n
        img = cv2.imdecode(np.frombuffer(base64.b64decode(json.loads(p)["jpg"]), np.uint8), cv2.IMREAD_COLOR)
        now = time.time(); times = [t for t in times if now - t < 1.0] + [now]
    show = img.copy() if img is not None else np.full((480, 640, 3), 30, np.uint8)
    if img is not None:
        corners, ids, _ = det.detectMarkers(img)
        found = [] if ids is None else sorted(int(i) for i in ids.flatten())
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(show, corners, ids)
        mat = [k for k in range(4) if k in found]
        ok = len(mat) == 4
        cv2.putText(show, f"{len(times)} fps  markers in view: {mat or 'none'}" + ("  ALL 4: ready to calibrate" if ok else ""),
                    (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 0) if ok else (0, 0, 255), 2)
    if img is None or time.time() - (times[-1] if times else 0) > 1.0:
        cv2.putText(show, "NO FRAMES (is cam-server running?)", (8, 460), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    cv2.imshow(win, show)
    if cv2.waitKey(1) & 0xFF in (ord('q'), 27): break
    if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1: break
c.loop_stop()
