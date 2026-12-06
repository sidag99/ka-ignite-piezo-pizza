"""Tool recognition on the Mac: the Pi streams camera JPEGs, this finds and names the tools, the Pi does the geometry.
Plan: https://claude.ai/artifact/KYFkPSNZF8rskoSmW3RSYg

    cam/overhead  (Pi)  -> YOLO-World boxes -> named by nearest reference photo -> vision/detections
    cam/gripper   (Pi)  -> whole frame named by nearest reference photo           -> gripper/seen

The model only reports what it sees; the Pi's tools code and the orchestrator decide what to do with it.

Run (Mac, in vision/mac/.venv):
    PYTORCH_ENABLE_MPS_FALLBACK=1 .venv/bin/python detector_node.py --host localhost
Teach the names (reference photos go to refs/, a handful per tool is enough):
    .venv/bin/python detector_node.py teach cutter              # next overhead frame, exactly one tool on the mat
    (tools: screwdriver, cutter = KNIPEX, tool3 = needle-nose pliers, pencil, lip_balm, forceps)
    .venv/bin/python detector_node.py teach cutter --cam gripper  # next gripper frame, cutter between the jaws
    .venv/bin/python detector_node.py teach empty --cam gripper   # nothing between the jaws
    .venv/bin/python detector_node.py teach cutter --image shot.jpg   # from a saved picture instead
Try it on a picture, no broker:
    .venv/bin/python detector_node.py --image out/overhead.jpg
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import threading
import time
from pathlib import Path

os.environ.setdefault("PYTORCH_ENABLE_MPS_FALLBACK", "1")

import cv2
import numpy as np
import torch

HERE = Path(__file__).resolve().parent
REFS = HERE / "refs"                       # refs/overhead/<tool>/*.jpg, refs/gripper/<tool>/*.jpg
WEIGHTS = HERE / "weights" / "yolov8s-worldv2.pt"
CLIP_MODEL = "openai/clip-vit-base-patch32"
TOOL_IDS = ("screwdriver", "cutter", "tool3", "pencil", "lip_balm", "forceps", "clay_ball")   # common/topics.md
EMPTY = "empty"                                 # gripper only: nothing between the jaws
RETIRED = {"tool3"}     # off the mat since Sun 6 Dec (only the cutter now): its photos stay in refs/ but it is never named
CLASSES = ["screwdriver", "pliers", "wire cutter", "pencil", "pen", "lip balm", "chapstick", "small tube",
           "forceps", "tweezers", "scissors", "ball", "clay ball", "tool"]   # what YOLO-World looks for; names come from refs/

BOX_CONF = 0.04          # low: the forceps score 0.05. Junk boxes are named "empty" by refs/overhead/empty
MAX_BOX_FRAC = 0.25      # a box over a quarter of the picture is the mat or the table, not a tool
INSIDE_FRAC = 0.7        # a box this much inside a bigger box is part of that item (a pliers handle), not an item
NAME_SIM = 0.80          # cosine similarity to the nearest reference photo, below = not one of ours
CROP_PAD = 0.15          # crop a little past the box so the whole tool is in the reference
TOP_K = 3                # a name's score: the mean of its TOP_K most similar reference photos (one odd photo
                         # can't decide; Sun 6 Dec 04:40 the screwdriver was named forceps in 26 of 37 frames)
CALIB = HERE.parent / "calib.json"           # overhead pixel -> mat mm
SIZES = REFS / "overhead" / "sizes.json"     # each tool's length on the mat (mm), from ref_sizes.py
SIZE_SLACK = 0.25        # a length within this fraction of the tool's own costs nothing; beyond it,
SIZE_PENALTY = 0.25      # the score drops this much per 100 % off (a 125 mm cutter isn't a 160 mm pair of pliers)
REF_TURNS = tuple(range(0, 360, 45))   # each overhead reference photo is compared at these turns
STALE_S = 1.0            # skip frames this much later than the quickest seen (clocks aren't synced; as remote.py)
OVERHEAD_HZ = 5.0       # the Pi sends 30 Hz; tools lie still, so 5 Hz is plenty
GRIPPER_HZ = 5.0

DEV = "mps" if torch.backends.mps.is_available() else "cpu"


# ---------------------------------------------------------------- models
class Finder:
    """YOLO-World: where the tools are (its names are unreliable: pliers come out as 'scissors')."""

    def __init__(self):
        from ultralytics import YOLOWorld
        cwd = os.getcwd()
        os.chdir(WEIGHTS.parent)            # ultralytics downloads next to the cwd
        try:
            self.model = YOLOWorld(WEIGHTS.name)
            self.model.set_classes(CLASSES)
        finally:
            os.chdir(cwd)

    def boxes(self, bgr: np.ndarray) -> list[tuple[float, float, float, float, float]]:
        r = self.model.predict(bgr, conf=BOX_CONF, agnostic_nms=True, verbose=False, device=DEV)[0]
        h, w = bgr.shape[:2]
        out = []
        for (x0, y0, x1, y1), c in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist()):
            if (x1 - x0) * (y1 - y0) <= MAX_BOX_FRAC * w * h:
                out.append((x0, y0, x1, y1, c))
        return out


class Namer:
    """CLIP image embeddings: a crop gets the name of its nearest reference photo."""

    def __init__(self):
        from transformers import CLIPModel, CLIPProcessor
        self.proc = CLIPProcessor.from_pretrained(CLIP_MODEL)
        self.model = CLIPModel.from_pretrained(CLIP_MODEL).to(DEV).eval()
        self.refs: dict[str, tuple[list[str], torch.Tensor]] = {}
        self.reload()

    @torch.no_grad()
    def embed(self, bgr_crops: list[np.ndarray]) -> torch.Tensor:
        rgb = [cv2.cvtColor(c, cv2.COLOR_BGR2RGB) for c in bgr_crops]
        inp = self.proc(images=rgb, return_tensors="pt").to(DEV)
        f = self.model.get_image_features(**inp)
        if not isinstance(f, torch.Tensor):          # newer transformers return an output object
            f = f.pooler_output
        return torch.nn.functional.normalize(f.float(), dim=-1)

    def reload(self) -> None:
        for cam in ("overhead", "gripper"):
            names, crops = [], []
            for d in sorted((REFS / cam).glob("*")):
                if d.name in RETIRED:
                    continue
                for p in sorted(d.glob("*.jpg")):
                    img = cv2.imread(str(p))
                    if img is None:
                        continue
                    # the overhead camera sees tools turned any way on the mat: compare at 8 turns
                    for a in (REF_TURNS if cam == "overhead" else (0,)):
                        names.append(d.name)
                        crops.append(turn(img, a))
            self.refs[cam] = (names, self.embed(crops) if crops else torch.empty(0, 512, device=DEV))
            k = len(REF_TURNS) if cam == "overhead" else 1
            counts = {n: names.count(n) // k for n in dict.fromkeys(names)}
            print(f"refs {cam}: {counts or 'none yet (teach them)'}")

    def scores(self, cam: str, crops: list[np.ndarray]) -> list[dict[str, float]]:
        """Per crop: every name's score, the mean of its TOP_K most similar reference photos (any turn)."""
        names, ref = self.refs[cam]
        if not crops or not names:
            return [{} for _ in crops]
        sim = (self.embed(crops) @ ref.T).tolist()          # crops x refs
        out = []
        for row in sim:
            per: dict[str, list[float]] = {}
            for n, s in zip(names, row):
                per.setdefault(n, []).append(s)
            out.append({n: float(np.mean(sorted(v, reverse=True)[:TOP_K])) for n, v in per.items()})
        return out

    def name(self, cam: str, crops: list[np.ndarray]) -> list[tuple[str | None, float]]:
        out = []
        for sc in self.scores(cam, crops):
            if not sc:
                out.append((None, 0.0))
                continue
            n, s = max(sc.items(), key=lambda kv: kv[1])
            out.append((n if s >= NAME_SIM else None, s))
        return out


def turn(bgr: np.ndarray, deg: float) -> np.ndarray:
    """The picture turned by deg, on a canvas big enough to keep it all, edges filled with the mat."""
    if deg == 0:
        return bgr
    h, w = bgr.shape[:2]
    s = int(np.hypot(h, w)) + 2
    M = cv2.getRotationMatrix2D((w / 2, h / 2), deg, 1.0)
    M[0, 2] += (s - w) / 2
    M[1, 2] += (s - h) / 2
    return cv2.warpAffine(bgr, M, (s, s), borderMode=cv2.BORDER_REPLICATE)


def parts_dropped(boxes: list) -> list:
    """Drop boxes that lie mostly inside a bigger box: YOLO-World also boxes one handle of a pliers."""
    def area(b):
        return max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    keep = []
    for b in boxes:
        inside = False
        for o in boxes:
            if o is b or area(o) <= area(b):
                continue
            ix = max(0.0, min(b[2], o[2]) - max(b[0], o[0])) * max(0.0, min(b[3], o[3]) - max(b[1], o[1]))
            if ix >= INSIDE_FRAC * area(b):
                inside = True
                break
        if not inside:
            keep.append(b)
    return keep


def ink_mask(bgr: np.ndarray) -> np.ndarray:
    """Not white mat: dark or coloured."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    m = ((hsv[..., 2] < 120) | (hsv[..., 1] > 70)).astype(np.uint8) * 255
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def length_mm(bgr: np.ndarray, box, H: np.ndarray | None) -> float | None:
    """The object's long side on the mat (mm): the biggest ink blob inside the box, its rotated rectangle's
    corners mapped through the overhead calibration. None without a calibration or a blob."""
    if H is None:
        return None
    x0, y0, x1, y1 = (int(round(v)) for v in box[:4])
    sub = bgr[max(0, y0):y1, max(0, x0):x1]
    if sub.size == 0:
        return None
    cnts, _ = cv2.findContours(ink_mask(sub), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    if cv2.contourArea(c) < 20:
        return None
    pts = cv2.boxPoints(cv2.minAreaRect(c)) + np.array([max(0, x0), max(0, y0)], dtype=np.float32)
    mm = cv2.perspectiveTransform(pts.reshape(-1, 1, 2).astype(np.float64), H).reshape(-1, 2)
    sides = [float(np.linalg.norm(mm[i] - mm[(i + 1) % 4])) for i in range(4)]
    return max(sides)


def size_penalty(name: str, length: float | None, sizes: dict) -> float:
    want = sizes.get(name)
    if length is None or not want:
        return 0.0
    off = abs(length - want) / want
    return SIZE_PENALTY * max(0.0, off - SIZE_SLACK)


def assign(scores: list[dict[str, float]]) -> list[tuple[str | None, float]]:
    """Give each tool name to at most one box, best pairs first: two look-alikes (pliers, cutter) both
    nearest to "pliers" no longer lose the cutter; the pliers' box takes "pliers", the other gets its next best.
    A box most like the empty mat (junk) gets no name."""
    out: list[tuple[str | None, float]] = [(None, 0.0)] * len(scores)
    pairs = []
    for i, sc in enumerate(scores):
        if not sc:
            continue
        best_n, best_s = max(sc.items(), key=lambda kv: kv[1])
        if best_n == EMPTY:
            out[i] = (EMPTY, best_s)
            continue
        pairs += [(s, i, n) for n, s in sc.items() if n != EMPTY and s >= NAME_SIM]
    used_box, used_name = set(), set()
    for s, i, n in sorted(pairs, reverse=True):
        if i in used_box or n in used_name or out[i][0] == EMPTY:
            continue
        out[i] = (n, s)
        used_box.add(i)
        used_name.add(n)
    return out


def crop(bgr: np.ndarray, box) -> np.ndarray:
    x0, y0, x1, y1 = box[:4]
    h, w = bgr.shape[:2]
    px, py = (x1 - x0) * CROP_PAD, (y1 - y0) * CROP_PAD
    return bgr[max(0, int(y0 - py)):min(h, int(y1 + py)), max(0, int(x0 - px)):min(w, int(x1 + px))]


def decode(payload: bytes) -> tuple[np.ndarray | None, float]:
    """{"jpg": base64, "w", "h", "ts"} -> (BGR picture, ts)."""
    d = json.loads(payload)
    img = cv2.imdecode(np.frombuffer(base64.b64decode(d["jpg"]), np.uint8), cv2.IMREAD_COLOR)
    return img, float(d["ts"])


# ---------------------------------------------------------------- the work
class Detector:
    def __init__(self):
        t = time.time()
        self.finder = Finder()
        self.namer = Namer()
        self.H = np.array(json.loads(CALIB.read_text())["H"], dtype=float) if CALIB.exists() else None
        self.sizes = json.loads(SIZES.read_text()) if SIZES.exists() else {}
        print(f"models loaded on {DEV} in {time.time() - t:.1f} s; lengths: {self.sizes or 'none (ref_sizes.py)'}")

    def overhead(self, bgr: np.ndarray) -> list[dict]:
        boxes = parts_dropped(self.finder.boxes(bgr))
        scores = self.namer.scores("overhead", [crop(bgr, b) for b in boxes])
        for b, sc in zip(boxes, scores):
            L = length_mm(bgr, b, self.H)
            for n in sc:
                sc[n] -= size_penalty(n, L, self.sizes)
        names = assign(scores)
        best: dict[str, dict] = {}                       # one box per tool id: the most similar
        for b, (n, s) in zip(boxes, names):
            if n is None or n == EMPTY:
                continue
            if n not in best or s > best[n]["conf"]:
                best[n] = {"id": n, "conf": round(s, 3), "x0": round(b[0], 1), "y0": round(b[1], 1),
                           "x1": round(b[2], 1), "y1": round(b[3], 1)}
        return list(best.values())

    def gripper(self, bgr: np.ndarray) -> tuple[str | None, float]:
        (n, s), = self.namer.name("gripper", [bgr])
        return (None if n == EMPTY else n), s


def draw(bgr: np.ndarray, dets: list[dict]) -> np.ndarray:
    out = bgr.copy()
    for d in dets:
        p0, p1 = (int(d["x0"]), int(d["y0"])), (int(d["x1"]), int(d["y1"]))
        cv2.rectangle(out, p0, p1, (0, 255, 0), 2)
        cv2.putText(out, f"{d['id']} {d['conf']:.2f}", (p0[0], max(12, p0[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    return out


class Latest:
    """Newest frame per camera; older ones are dropped, never queued."""

    def __init__(self):
        self.cv = threading.Condition()
        self.frames: dict[str, bytes] = {}

    def put(self, cam: str, payload: bytes) -> None:
        with self.cv:
            self.frames[cam] = payload
            self.cv.notify()

    def take(self, timeout: float) -> dict[str, bytes]:
        with self.cv:
            if not self.frames:
                self.cv.wait(timeout)
            f, self.frames = self.frames, {}
            return f


def run(args) -> None:
    import paho.mqtt.client as mqtt

    det = Detector()
    latest = Latest()
    cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="mac-detector")
    cli.on_connect = lambda c, *a: (c.subscribe([("cam/overhead", 0), ("cam/gripper", 0)]), print("connected, waiting for frames"))
    cli.on_message = lambda c, u, m: latest.put(m.topic.split("/")[1], m.payload)
    cli.connect(args.host, args.port)
    cli.loop_start()
    stats = {"overhead": 0, "gripper": 0, "stale": 0}
    last_print = last_gripper = last_overhead = time.time()
    min_lag: dict[str, float] = {}
    try:
        while True:
            for cam, payload in latest.take(1.0).items():
                try:
                    img, ts = decode(payload)
                except (ValueError, KeyError, TypeError) as e:
                    print(f"bad {cam} frame: {e}")
                    continue
                lag = time.time() - ts                      # clock offset + network delay
                min_lag[cam] = min(min_lag.get(cam, lag), lag)
                if img is None or lag - min_lag[cam] > STALE_S:
                    stats["stale"] += 1
                    continue
                if cam == "overhead" and time.time() - last_overhead >= 1.0 / OVERHEAD_HZ:
                    last_overhead = time.time()
                    dets = det.overhead(img)
                    cli.publish("vision/detections", json.dumps({"frame_ts": ts, "boxes": dets, "ts": time.time()}))
                    if args.view:
                        cv2.imwrite(args.view + ".tmp.jpg", draw(img, dets))
                        os.replace(args.view + ".tmp.jpg", args.view)
                elif cam == "gripper" and time.time() - last_gripper >= 1.0 / GRIPPER_HZ:
                    last_gripper = time.time()
                    tool, s = det.gripper(img)
                    cli.publish("gripper/seen", json.dumps({"tool": tool, "conf": round(s, 3), "ts": time.time()}))
                else:
                    continue
                stats[cam] += 1
            if time.time() - last_print >= 5:
                dt = time.time() - last_print
                print(f"overhead {stats['overhead'] / dt:.1f}/s, gripper {stats['gripper'] / dt:.1f}/s, stale {stats['stale']}")
                stats = dict.fromkeys(stats, 0)
                last_print = time.time()
    except KeyboardInterrupt:
        pass
    finally:
        cli.loop_stop()
        cli.disconnect()


def grab_frame(args) -> np.ndarray:
    """The next frame of args.cam from the broker, or args.image."""
    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit(f"can't read {args.image}")
        return img
    import paho.mqtt.client as mqtt
    got: list[bytes] = []
    ev = threading.Event()
    cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    cli.on_connect = lambda c, *a: c.subscribe(f"cam/{args.cam}")
    cli.on_message = lambda c, u, m: (got.append(m.payload), ev.set())
    cli.connect(args.host, args.port)
    cli.loop_start()
    ok = ev.wait(5.0)
    cli.loop_stop()
    cli.disconnect()
    if not ok:
        raise SystemExit(f"no frame on cam/{args.cam} in 5 s: is the Pi streaming?")
    img, _ = decode(got[0])
    return img


def teach(args) -> None:
    if args.tool not in TOOL_IDS + (EMPTY,):
        raise SystemExit(f"tool must be one of {TOOL_IDS + (EMPTY,)}")
    img = grab_frame(args)
    if args.cam == "gripper":
        pic = img
    else:
        if args.tool == EMPTY:
            raise SystemExit("'empty' is for the gripper camera only")
        boxes = Finder().boxes(img)
        if len(boxes) != 1:
            cv2.imwrite(str(HERE / "out" / "teach_last.jpg"), draw(img, [{"id": "?", "conf": b[4], "x0": b[0], "y0": b[1], "x1": b[2], "y1": b[3]} for b in boxes]))
            raise SystemExit(f"found {len(boxes)} tools, need exactly 1 on the mat (see out/teach_last.jpg)")
        pic = crop(img, boxes[0])
    d = REFS / args.cam / args.tool
    d.mkdir(parents=True, exist_ok=True)
    p = d / f"{time.strftime('%H%M%S')}.jpg"
    cv2.imwrite(str(p), pic)
    print(f"saved {p.relative_to(HERE)} ({len(list(d.glob('*.jpg')))} for {args.tool}). Move the tool a little and teach again; 5 to 10 is plenty.")


def once(args) -> None:
    img = grab_frame(args)
    det = Detector()
    for _ in range(2):
        t = time.time()
        dets = det.overhead(img) if args.cam == "overhead" else []
        ms = (time.time() - t) * 1000
    if args.cam == "gripper":
        tool, s = det.gripper(img)
        print(f"gripper: {tool} ({s:.2f})")
        return
    print(f"{len(dets)} tools in {ms:.0f} ms: {dets}")
    boxes = det.finder.boxes(img)
    print("all boxes before naming:", [(round(b[4], 2), [int(v) for v in b[:4]]) for b in boxes])
    (HERE / "out").mkdir(exist_ok=True)
    cv2.imwrite(str(HERE / "out" / "once_det.jpg"), draw(img, dets))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", nargs="?", default="run", choices=["run", "teach"])
    ap.add_argument("tool", nargs="?", help="teach: " + " / ".join(TOOL_IDS) + " / empty")
    ap.add_argument("--host", default="localhost", help="MQTT broker (the Mac)")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--cam", default="overhead", choices=["overhead", "gripper"])
    ap.add_argument("--image", help="use this picture instead of the broker (teach, or a one-off test)")
    ap.add_argument("--view", help="run: write the annotated overhead picture here")
    args = ap.parse_args()
    if args.mode == "teach":
        teach(args)
    elif args.image:
        once(args)
    else:
        run(args)


if __name__ == "__main__":
    main()
