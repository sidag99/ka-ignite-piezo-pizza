"""C on the Mac: where is the tool across the open jaws, seen by the gripper camera? -> gripper/aim.

The camera rides on the gripper, looking down past the jaws. With the jaws open (GRIP_OPEN) and the gripper
pointing down above a tool, the tool runs up the picture between the two white jaw pads, and the plane halfway
between the pads is the column MID_PX (it doesn't move: camera and pads move together). The arm node (pick_at)
moves the jaws across until the tool sits on that column, then goes down.

    {"offset_px": float | null, "width_px": int | null, "frame_ts", "ts"}
        offset_px > 0: the tool is right of the jaws' middle in the picture (null: no tool seen)

Measured Sun 6 Dec 01:47 hovering over the screwdriver at 17 cm (jaws open 0.95, ~50 mm above the handle):
the pads' inner faces at x 273 and 396 (640x480); moving the arm along the jaw axis shifts the tool
~3 px per mm there (arm/arm_node.py AIM_MM_PER_PX).

    cd vision/mac && .venv/bin/python jaw_aim.py [--host localhost]
    .venv/bin/python jaw_aim.py --image frame.jpg ...      # measure saved frames, print, no MQTT
"""
import argparse, base64, json, time

import cv2
import numpy as np

MID_PX = 334.5            # halfway between the pads' inner faces (273, 396) at 640 px wide
ROWS = (0.08, 0.62)       # look here (fraction of height): the mat beyond and below the jaws, above the pads
COLS = (0.16, 0.86)       # and here: the gripper's own black parts and wire sit outside
DARK_V = 75               # tool: black/dark grey handle, steel shaft (the mat is ~150-200, its shadows ~100+)
COLOUR_S, COLOUR_V = 90, 50   # or coloured (red cutter, green lip balm, blue pencil); the mat is grey
MIN_COL_FRAC = 0.15       # a column is "tool" if this share of the rows is
MERGE_PX = 15             # tool columns this close are one tool (the handle's dark edges and grey middle)
MIN_WIDTH_PX = 6


def measure(bgr: np.ndarray) -> dict:
    h, w = bgr.shape[:2]
    y0, y1 = int(ROWS[0] * h), int(ROWS[1] * h)
    x0, x1 = int(COLS[0] * w), int(COLS[1] * w)
    hsv = cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    s, v = hsv[..., 1], hsv[..., 2]
    mask = (v < DARK_V) | ((s > COLOUR_S) & (v > COLOUR_V))
    cols = mask.mean(axis=0)
    xs = np.nonzero(cols > MIN_COL_FRAC)[0]
    mid = MID_PX * w / 640.0
    if xs.size == 0:
        return {"offset_px": None, "width_px": None}
    groups = np.split(xs, np.nonzero(np.diff(xs) > MERGE_PX)[0] + 1)
    groups = [g for g in groups if g[-1] - g[0] + 1 >= MIN_WIDTH_PX]
    if not groups:
        return {"offset_px": None, "width_px": None}
    # the tool the jaws are over: the group with the most "tool" pixels, ties to the one nearest the middle
    g = max(groups, key=lambda g: (cols[g].sum(), -abs(x0 + g.mean() - mid)))
    weights = cols[g[0]:g[-1] + 1]
    centre = x0 + g[0] + float((np.arange(len(weights)) * weights).sum() / weights.sum())
    return {"offset_px": round(centre - mid, 1), "width_px": int(g[-1] - g[0] + 1)}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--image", nargs="*", help="measure these files and exit")
    args = ap.parse_args()
    if args.image:
        for f in args.image:
            print(f, measure(cv2.imread(f)))
        return
    import paho.mqtt.client as mqtt

    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)

    def on_message(cl, u, msg):
        try:
            d = json.loads(msg.payload)
            img = cv2.imdecode(np.frombuffer(base64.b64decode(d["jpg"]), np.uint8), cv2.IMREAD_COLOR)
        except (ValueError, KeyError, TypeError):
            return
        if img is None:
            return
        out = measure(img)
        out.update(frame_ts=d.get("ts", time.time()), ts=time.time())
        cl.publish("gripper/aim", json.dumps(out))

    c.on_message = on_message
    c.on_connect = lambda cl, *a: cl.subscribe("cam/gripper", 0)
    c.connect(args.host)
    print("jaw aim up: cam/gripper -> gripper/aim", flush=True)
    c.loop_forever()


if __name__ == "__main__":
    main()
