"""Gripper (arm) camera viewer, with a dropout log. Not part of the vision node.

    python gripper_view.py                     q or Esc closes. Shows cam/gripper from the broker (cam_server.py
                                               sends it): works on the Pi (VNC) and on the Mac, and never takes
                                               the camera away from cam_server
    python gripper_view.py --direct            opens the camera itself: ONLY while cam-server is stopped
    python gripper_view.py --host localhost    on the Mac (default broker: 192.168.10.27)
Shows the live picture with fps and frame gaps. Every frame gap > GAP_S and every disconnect / reconnect is
printed with a timestamp (and kept in /tmp/gripper_cam.log), so you can see whether arm moves disturb the camera.
Reconnects by itself when the camera comes back (by-path name: keep it in the same USB port).
"""
import argparse, base64, json, os, threading, time
import numpy as np, cv2

ap = argparse.ArgumentParser()
ap.add_argument("--direct", action="store_true", help="open the camera itself (only while cam-server is stopped)")
ap.add_argument("--host", default="192.168.10.27")
args = ap.parse_args()

DEV = "/dev/v4l/by-path/platform-xhci-hcd.1-usb-0:1:1.0-video-index0"   # gripper camera (see CLAUDE.md)
GAP_S = 0.25 if args.direct else 0.5     # cam/gripper comes at 5 Hz
LOG = open("/tmp/gripper_cam.log", "a", buffering=1)


def log(msg):
    line = f"{time.strftime('%H:%M:%S')}.{int(time.time() * 1000) % 1000:03d}  {msg}"
    print(line, flush=True); LOG.write(line + "\n")


class MqttCam:
    """cam/gripper from the broker, with the VideoCapture calls this viewer uses."""
    def __init__(self):
        import paho.mqtt.client as mqtt
        self.cv, self.frame, self.n = threading.Condition(), None, 0
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        c.on_connect = lambda cl, *a: cl.subscribe("cam/gripper")
        c.on_message = self._on
        c.connect(args.host, 1883, 10); c.loop_start()

    def _on(self, c, u, m):
        with self.cv:
            self.frame, self.n = m.payload, self.n + 1; self.cv.notify_all()

    def read(self):
        with self.cv:
            n = self.n
            if not self.cv.wait_for(lambda: self.n > n, timeout=1.0):
                return False, None
            d = json.loads(self.frame)
        img = cv2.imdecode(np.frombuffer(base64.b64decode(d["jpg"]), np.uint8), cv2.IMREAD_COLOR)
        return img is not None, img

    def release(self):
        pass


mqtt_cam = None if args.direct else MqttCam()


def open_cam():
    if mqtt_cam: return mqtt_cam
    if not os.path.exists(DEV): return None
    cap = cv2.VideoCapture(DEV, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480); cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap if cap.isOpened() else None


cv2.namedWindow("gripper cam", cv2.WINDOW_NORMAL); cv2.resizeWindow("gripper cam", 800, 600)
cap, last_ok, img = None, time.time(), None
n_gaps = n_disc = 0; worst = 0.0; times = []
log("viewer started")
while True:
    if cap is None:
        cap = open_cam()
        if cap is not None: log("camera connected"); last_ok = time.time()
    ok = False
    if cap is not None:
        ok, f = cap.read()
        if ok:
            now = time.time(); gap = now - last_ok
            if gap > GAP_S and img is not None:
                n_gaps += 1; worst = max(worst, gap); log(f"frame gap {gap:.2f} s")
            last_ok = now; img = f; times = [t for t in times if now - t < 1.0] + [now]
        else:
            cap.release(); cap = None; n_disc += 1; log("camera LOST (disconnected or no frames)")
    show = img.copy() if img is not None else np.full((480, 640, 3), 30, np.uint8)
    age = time.time() - last_ok
    status = f"{len(times)} fps   gaps>{GAP_S}s: {n_gaps} (worst {worst:.2f} s)   disconnects: {n_disc}"
    cv2.putText(show, status, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
    if cap is None or age > 1.0:
        cv2.putText(show, f"NO SIGNAL {age:.0f} s", (8, 460), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
    cv2.imshow("gripper cam", show)
    if cv2.waitKey(1) & 0xFF in (ord('q'), 27): break
    if cv2.getWindowProperty("gripper cam", cv2.WND_PROP_VISIBLE) < 1: break
    if cap is None: time.sleep(0.3)
log(f"viewer closed: {n_gaps} gaps, {n_disc} disconnects")
