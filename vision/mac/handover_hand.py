"""E/C on the Mac: is a hand right under the tool the arm holds out? -> handover/hand (5 Hz).

The orchestrator opens the jaws when this says yes for a moment during a hand-over (no gripper node, or before
the tug). vision/hand can't say it: its zone "handover" needs every hand point inside the hand-over circle, and
the forearm reaching over the mat is always outside it, so it reads "work".

Three cameras, MediaPipe Hands on each (the model vision/hands.py uses), each at most 5 Hz on its newest frame:
    gripper   cam/gripper: on the gripper, looking past the jaws. Any hand in view = a hand at the jaws.
    overhead  cam/overhead colour, pixels -> mat with vision/calib.json: a landmark within
              radius_mm + OVERHEAD_MARGIN_MM of common/handover_spot.json.
    side      cam/side (table webcam), pixels -> mat with vision/calib_side.json: rough for a raised hand
              (it looks further away), so a wider margin.
A camera whose frames stop counts as not seeing a hand: this only drops a tool into a hand, the safety
supervisor still watches vision/hand as before.

    {"present": bool, "cameras": ["gripper", "overhead", "side"], "ts"}

    cd vision && .venv-hands/bin/python mac/handover_hand.py [--host localhost] [--show]
"""
import argparse, base64, json, os, threading, time

import cv2
import mediapipe as mp
import numpy as np
import paho.mqtt.client as mqtt
from mediapipe.tasks.python import BaseOptions, vision as mpv

MAC = os.path.dirname(os.path.abspath(__file__))
VISION = os.path.dirname(MAC)
ROOT = os.path.dirname(VISION)
MODEL = os.path.join(VISION, "models", "hand_landmarker.task")
HZ = 5.0                    # per camera, and the publish rate
FRAME_MAX_AGE_S = 1.0       # a camera's last result older than this: it sees nothing
OVERHEAD_MARGIN_MM = 40     # the hand is ~5 cm up: a little parallax
SIDE_MARGIN_MM = 100        # the low webcam puts a raised hand further away than it is
CAMS = {"gripper": "cam/gripper", "overhead": "cam/overhead", "side": "cam/side"}


def load_h(name):
    try:
        return np.array(json.load(open(os.path.join(VISION, name)))["H"], dtype=np.float64)
    except (OSError, KeyError, ValueError):
        return None


def to_mat(H, uv):
    p = np.c_[uv, np.ones(len(uv))] @ H.T
    return p[:, :2] / p[:, 2:3]


class Watch:
    def __init__(self, spot, show=False):
        self.spot, self.show = spot, show
        self.H = {"overhead": load_h("calib.json"), "side": load_h("calib_side.json")}
        self.frames = {k: None for k in CAMS}          # newest (jpg bytes, received at)
        self.seen = {k: (False, 0.0) for k in CAMS}     # (hand, at)
        self.views = {}
        self.lock = threading.Lock()

    def on_message(self, client, userdata, msg):
        for cam, topic in CAMS.items():
            if msg.topic == topic:
                try:
                    self.frames[cam] = (base64.b64decode(json.loads(msg.payload)["jpg"]), time.time())
                except (ValueError, KeyError, TypeError):
                    pass

    def cam_loop(self, cam):
        lm = mpv.HandLandmarker.create_from_options(mpv.HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=MODEL), running_mode=mpv.RunningMode.IMAGE,
            num_hands=2, min_hand_detection_confidence=0.4, min_hand_presence_confidence=0.4))
        done_at = 0.0
        while True:
            time.sleep(max(0.0, 1.0 / HZ - (time.time() - done_at)))
            done_at = time.time()
            f = self.frames[cam]
            if f is None or time.time() - f[1] > FRAME_MAX_AGE_S:
                continue
            img = cv2.imdecode(np.frombuffer(f[0], np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            h, w = img.shape[:2]
            r = lm.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(img, cv2.COLOR_BGR2RGB)))
            hand = False
            for lms in r.hand_landmarks:
                uv = np.array([[p.x * w, p.y * h] for p in lms])
                if cam == "gripper":
                    hand = True
                elif self.H[cam] is not None and self.spot:
                    xy = to_mat(self.H[cam], uv)
                    r_mm = (self.spot.get("radius_mm") or 100) + (OVERHEAD_MARGIN_MM if cam == "overhead" else SIDE_MARGIN_MM)
                    hand |= bool(np.any(np.hypot(xy[:, 0] - self.spot["x_mm"], xy[:, 1] - self.spot["y_mm"]) <= r_mm))
                if self.show:
                    for a, b in uv.astype(int):
                        cv2.circle(img, (a, b), 3, (0, 255, 0) if hand else (0, 0, 255), -1)
            self.seen[cam] = (hand, time.time())
            if self.show:
                self.views[cam] = img

    def state(self):
        now = time.time()
        cams = [k for k, (hand, at) in self.seen.items() if hand and now - at < FRAME_MAX_AGE_S]
        return {"present": bool(cams), "cameras": cams, "ts": now}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--show", action="store_true", help="window with each camera's landmarks")
    args = ap.parse_args()
    try:
        spot = json.load(open(os.path.join(ROOT, "common", "handover_spot.json")))
    except OSError:
        spot = None
    print("hand-over spot:", spot and {k: spot[k] for k in ("x_mm", "y_mm", "radius_mm")}, flush=True)
    w = Watch(spot, args.show)
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    c.on_message = w.on_message
    c.on_connect = lambda cl, *a: cl.subscribe([(t, 0) for t in CAMS.values()])
    c.connect(args.host)
    c.loop_start()
    for cam in CAMS:
        threading.Thread(target=w.cam_loop, args=(cam,), daemon=True).start()
    last = None
    while True:
        time.sleep(1.0 / HZ)
        s = w.state()
        c.publish("handover/hand", json.dumps(s))
        if s["cameras"] != last:
            print(time.strftime("%H:%M:%S"), "hand at the hand-over spot:", ", ".join(s["cameras"]) or "none", flush=True)
            last = s["cameras"]
        if args.show and w.views:
            for cam, img in list(w.views.items()):
                cv2.imshow(cam, img)
            cv2.waitKey(1)


if __name__ == "__main__":
    main()
