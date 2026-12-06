"""C on the Mac: where is the tool across the open jaws, seen by the gripper camera? -> gripper/aim.

The camera rides on the gripper, looking down past the jaws. With the jaws open (GRIP_OPEN) and the gripper
pointing down above a tool, the tool runs up the picture between the two white jaw pads, and the plane halfway
between the pads is the column MID_PX (it doesn't move: camera and pads move together). The arm node (pick_at)
moves the jaws across until the tool sits on that column, then goes down.

    {"offset_px": float | null, "width_px": int | null, "groups": [[offset_px, width_px], ...], "near_px": int,
     "frame_ts", "ts"}
        offset_px > 0: the tool is right of the jaws' middle in the picture (null: no tool seen)
        groups: every separate strip of tool across the picture, left to right. Two strips well apart = the two
        handles of pliers or cutters: the arm grips one of them (the one nearest the middle).
        near_px: how many columns between the pads, just above them, are tool. The arm's hold check: a tool held
        in the jaws rides with the camera and stays as wide; one that fell (or was never held) lies on the mat
        far below and looks much narrower. Saved frames: screwdriver held 75, the same 50 mm below the jaws 31-42,
        nothing 0.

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
NEAR_ROWS = (0.55, 0.75)  # just above the pads' tips: a held tool passes here
NEAR_COLS = (273, 396)    # between the open pads' inner faces (640 px wide); the red wire and black body sit outside
NEAR_COL_FRAC = 0.3


def tool_mask(bgr: np.ndarray) -> np.ndarray:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    s, v = hsv[..., 1], hsv[..., 2]
    return (v < DARK_V) | ((s > COLOUR_S) & (v > COLOUR_V))


def near_px(bgr: np.ndarray) -> int:
    h, w = bgr.shape[:2]
    y0, y1 = int(NEAR_ROWS[0] * h), int(NEAR_ROWS[1] * h)
    x0, x1 = int(NEAR_COLS[0] * w / 640.0), int(NEAR_COLS[1] * w / 640.0)
    return int((tool_mask(bgr[y0:y1, x0:x1]).mean(axis=0) > NEAR_COL_FRAC).sum() * 640.0 / w)


def measure(bgr: np.ndarray) -> dict:
    out = aim(bgr)
    out["near_px"] = near_px(bgr)
    return out


def aim(bgr: np.ndarray) -> dict:
    h, w = bgr.shape[:2]
    y0, y1 = int(ROWS[0] * h), int(ROWS[1] * h)
    x0, x1 = int(COLS[0] * w), int(COLS[1] * w)
    mask = tool_mask(bgr[y0:y1, x0:x1])
    cols = mask.mean(axis=0)
    xs = np.nonzero(cols > MIN_COL_FRAC)[0]
    mid = MID_PX * w / 640.0
    if xs.size == 0:
        return {"offset_px": None, "width_px": None, "groups": []}
    groups = np.split(xs, np.nonzero(np.diff(xs) > MERGE_PX)[0] + 1)
    groups = [g for g in groups if g[-1] - g[0] + 1 >= MIN_WIDTH_PX]
    if not groups:
        return {"offset_px": None, "width_px": None, "groups": []}
    # the tool the jaws are over: the group with the most "tool" pixels, ties to the one nearest the middle
    g = max(groups, key=lambda g: (cols[g].sum(), -abs(x0 + g.mean() - mid)))

    def centre(g):
        weights = cols[g[0]:g[-1] + 1]
        return x0 + g[0] + float((np.arange(len(weights)) * weights).sum() / weights.sum())
    return {"offset_px": round(centre(g) - mid, 1), "width_px": int(g[-1] - g[0] + 1),
            "groups": [[round(centre(k) - mid, 1), int(k[-1] - k[0] + 1)] for k in groups]}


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
