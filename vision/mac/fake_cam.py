"""Stand-in for the Pi's camera stream: publishes a still picture on cam/overhead (and optionally cam/gripper)
at 5 Hz in the planned format {"jpg": base64, "w", "h", "ts"}, and prints what comes back on vision/detections
and gripper/seen. For testing detector_node.py before the Pi streams.
    .venv/bin/python fake_cam.py out/overhead.jpg [--gripper some.jpg] [--host localhost] [--seconds 10]"""
from __future__ import annotations

import argparse
import base64
import json
import time

import cv2
import paho.mqtt.client as mqtt


def frame(img) -> str:
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
    h, w = img.shape[:2]
    return json.dumps({"jpg": base64.b64encode(jpg.tobytes()).decode(), "w": w, "h": h, "ts": time.time()})


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("overhead")
    ap.add_argument("--gripper")
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--hz", type=float, default=5.0)
    ap.add_argument("--seconds", type=float, default=10.0)
    args = ap.parse_args()
    over = cv2.imread(args.overhead)
    grip = cv2.imread(args.gripper) if args.gripper else None
    got = {"vision/detections": [], "gripper/seen": []}

    cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    cli.on_connect = lambda c, *a: c.subscribe([("vision/detections", 0), ("gripper/seen", 0)])
    cli.on_message = lambda c, u, m: got[m.topic].append((time.time(), json.loads(m.payload)))
    cli.connect(args.host)
    cli.loop_start()
    end = time.time() + args.seconds
    sent = 0
    while time.time() < end:
        cli.publish("cam/overhead", frame(over))
        if grip is not None:
            cli.publish("cam/gripper", frame(grip))
        sent += 1
        time.sleep(1.0 / args.hz)
    time.sleep(0.5)
    cli.loop_stop()
    dets = got["vision/detections"]
    lat = [(t - d["frame_ts"]) * 1000 for t, d in dets]
    print(f"sent {sent} frames, got {len(dets)} detections"
          + (f", frame -> answer {sum(lat) / len(lat):.0f} ms avg, {max(lat):.0f} ms max" if lat else ""))
    if dets:
        print("last:", dets[-1][1]["boxes"])
    if got["gripper/seen"]:
        print(f"gripper/seen x{len(got['gripper/seen'])}, last:", got["gripper/seen"][-1][1])


if __name__ == "__main__":
    main()
