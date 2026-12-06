"""Teach the overhead namer, one object at a time, by voice: 15 reference photos per object from the live overhead
camera, the person moving and turning the object between photos. Speaks every prompt on ui/say.

Per photo: waits until vision/hand sees no hand (at most HAND_WAIT_S), lets the object settle, takes the next
overhead frame, finds the one object on the mat (YOLO-World box; if it finds none, as for thin forceps, the biggest
non-white blob inside the mat) and saves its crop to refs/overhead/<id>/ (what detector_node.py names from) and the
whole frame to out/teach_frames/<id>/ (for training a detector later). Restart detector_node.py afterwards so it
loads the new photos.

    cd vision/mac && .venv/bin/python teach_session.py                       # all seven, 15 each
    .venv/bin/python teach_session.py forceps clay_ball --n 12               # some of them
"""
import argparse, json, threading, time
from pathlib import Path

import cv2
import numpy as np
import paho.mqtt.client as mqtt

import detector_node as D

HERE = Path(__file__).resolve().parent
CALIB = HERE.parent / "calib.json"            # overhead pixel -> mat mm (homography)
ORDER = ["screwdriver", "cutter", "tool3", "pencil", "lip_balm", "forceps", "clay_ball"]
NAMES = {"screwdriver": "screwdriver", "cutter": "cutter", "tool3": "pliers", "pencil": "pen",
         "lip_balm": "lip balm", "forceps": "forceps", "clay_ball": "clay ball"}
INNER_MM = (40.0, 40.0, 514.0, 360.0)        # the mat inside the markers (x0, y0, x1, y1)
HAND_WAIT_S = 8.0
SETTLE_S = 1.5
MOVE_S = 4.0                                 # at least this between photos: time to move and turn it
TIPS = ["Move it somewhere else and turn it.", "Move it and turn it.", "Move it to another spot.",
        "Turn it a little.", "Move it near an edge of the mat."]
PLIERS_TIPS = ["Open the handles a bit.", "Close the handles.", "Flip it over."]


class Feed:
    def __init__(self, host: str):
        self.frame = None
        self.frame_at = 0.0
        self.hand = None
        self.hand_at = 0.0
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="teach-session")
        self.c.on_connect = lambda c, *a: c.subscribe([("cam/overhead", 0), ("vision/hand", 0)])
        self.c.on_message = self.on_message
        self.c.connect(host)
        self.c.loop_start()

    def on_message(self, c, u, m):
        if m.topic == "cam/overhead":
            self.frame, self.frame_at = m.payload, time.time()
        else:
            try:
                self.hand, self.hand_at = json.loads(m.payload), time.time()
            except ValueError:
                pass

    def say(self, text: str) -> None:
        print("say:", text, flush=True)
        self.c.publish("ui/say", json.dumps({"text": text}))

    def hand_in_view(self) -> bool:
        return bool(self.hand and self.hand.get("present") and time.time() - self.hand_at < 1.0)

    def wait_no_hand(self) -> None:
        end = time.time() + HAND_WAIT_S
        clear_since = None
        while time.time() < end:
            if self.hand_in_view():
                clear_since = None
            elif clear_since is None:
                clear_since = time.time()
            elif time.time() - clear_since >= 0.8:
                return
            time.sleep(0.1)

    def fresh_frame(self, after: float):
        end = time.time() + 5.0
        while time.time() < end:
            if self.frame is not None and self.frame_at > after:
                img, _ = D.decode(self.frame)
                return img
            time.sleep(0.05)
        raise SystemExit("no cam/overhead frame for 5 s: is the Pi streaming?")


def mat_mask(shape, H) -> np.ndarray:
    """Pixels whose mat position is inside INNER_MM."""
    h, w = shape[:2]
    xs, ys = np.meshgrid(np.arange(w), np.arange(h))
    p = np.stack([xs.ravel(), ys.ravel(), np.ones(xs.size)])
    q = H @ p
    mx, my = q[0] / q[2], q[1] / q[2]
    x0, y0, x1, y1 = INNER_MM
    return ((mx > x0) & (mx < x1) & (my > y0) & (my < y1)).reshape(h, w)


def blob_box(img, inside):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    ink = ((hsv[..., 2] < 120) | (hsv[..., 1] > 70)) & inside
    ink = cv2.morphologyEx(ink.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, stats, _ = cv2.connectedComponentsWithStats(ink)
    blobs = [s for s in stats[1:] if s[cv2.CC_STAT_AREA] >= 60]
    if not blobs:
        return None, 0
    big = max(blobs, key=lambda s: s[cv2.CC_STAT_AREA])
    x, y, w, h = (int(big[k]) for k in (cv2.CC_STAT_LEFT, cv2.CC_STAT_TOP, cv2.CC_STAT_WIDTH, cv2.CC_STAT_HEIGHT))
    return (x, y, x + w, y + h), len(blobs)


def find_object(finder, img, inside):
    """(box, how): the one object on the mat, or (None, why)."""
    boxes = []
    for b in D.parts_dropped(finder.boxes(img)):
        cx, cy = int((b[0] + b[2]) / 2), int((b[1] + b[3]) / 2)
        if 0 <= cy < inside.shape[0] and 0 <= cx < inside.shape[1] and inside[cy, cx]:
            boxes.append(b)
    if len(boxes) == 1:
        return boxes[0], "detector"
    blob, n = blob_box(img, inside)
    if len(boxes) > 1:
        return None, f"{len(boxes)} objects"
    if blob is None:
        return None, "nothing"
    return blob, "blob"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("tools", nargs="*", default=ORDER)
    ap.add_argument("--n", type=int, default=15)
    ap.add_argument("--host", default="localhost")
    args = ap.parse_args()
    H = np.array(json.loads(CALIB.read_text())["H"], dtype=float)
    print("loading the detector...", flush=True)
    finder = D.Finder()
    feed = Feed(args.host)
    time.sleep(1.0)
    inside = None
    feed.say("Teaching the camera. One object on the mat at a time. Move it when I say the next number.")
    time.sleep(4)
    for k, tool in enumerate(args.tools):
        name = NAMES.get(tool, tool)
        refs, frames = D.REFS / "overhead" / tool, HERE / "out" / "teach_frames" / tool
        refs.mkdir(parents=True, exist_ok=True)
        frames.mkdir(parents=True, exist_ok=True)
        feed.say(("First" if k == 0 else "Next") + f": the {name}. Put only the {name} on the mat.")
        time.sleep(MOVE_S + 2)
        i, misses = 1, 0
        while i <= args.n:
            feed.say(f"{name}, {i}.")
            feed.wait_no_hand()
            time.sleep(SETTLE_S)
            img = feed.fresh_frame(time.time())
            if inside is None:
                inside = mat_mask(img.shape, H)
            box, how = find_object(finder, img, inside)
            if box is None:
                misses += 1
                feed.say(f"I can't see just one object ({how}). Keep only the {name} on the mat, away from the markers.")
                time.sleep(MOVE_S)
                if misses >= 4:
                    feed.say(f"Skipping the rest of the {name}.")
                    break
                continue
            stamp = time.strftime("%H%M%S")
            cv2.imwrite(str(refs / f"{stamp}_t{i}.jpg"), D.crop(img, box))
            cv2.imwrite(str(frames / f"{stamp}_t{i}.jpg"), img)
            print(f"  {tool} {i}: saved ({how}, box {[int(v) for v in box[:4]]})", flush=True)
            misses = 0
            i += 1
            if i <= args.n:
                tips = PLIERS_TIPS + TIPS if tool in ("cutter", "tool3", "forceps") else TIPS
                feed.say(tips[(i - 2) % len(tips)])
                time.sleep(MOVE_S)
        feed.say(f"Done with the {name}." + (" Take it off the mat." if k + 1 < len(args.tools) else ""))
        time.sleep(3)
    feed.say("All done. Thank you.")
    time.sleep(2)


if __name__ == "__main__":
    main()
