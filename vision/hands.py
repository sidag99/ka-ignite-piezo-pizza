"""C10: spot hands -> vision/hand payload (contract: common/topics.md). Used by vision_node.py.

Payload: {"present": bool, "zone": "work"/"handover"/null, "dist_mm": number/null, "source": "depth"/"thermal"/"both", "ts"}

Three ways to see a hand, any one is enough:
1. Overhead depth, person-edge rule: something raised over the mat (> RAISED_MM) that is connected to the person's
   edge (marker 0 -> 1 side, mat y < 0). People reach in from there; the robot arm stands on the far side and never
   touches that edge, so it is not taken for a hand. Things that were already raised off the mat at start-up
   (cups, bottles) are ignored.
2. MediaPipe Hands on the overhead colour picture: a hand whose landmarks land on the mat (+ margin).
3. Hand-over spot (only once common/handover_spot.json is set): the side camera sees a hand (MediaPipe), or
   something raised sits at the spot in the overhead depth, AND the thermal camera sees warm (> WARM_C).
   The warm check stops the gripper holding a tool out from counting as a hand.

zone: "handover" when every hand seen is within the hand-over radius, otherwise "work" (always "work" while the
      hand-over spot is unknown; the supervisor then stops the arm, the safe side).
dist_mm: mat distance from the closest hand point to the arm base (common/arm_base.json), null until A sets it.
source: "depth" = overhead camera only (depth rule and/or MediaPipe on its colour), "thermal" = side camera +
        thermal only, "both" = both.
Fail-safe (C11): if the side camera or the thermal camera (when in use) stops, raise -> the process exits and
publishing stops. The supervisor treats missing messages as STOP.
"""
import os, threading, time
import numpy as np, cv2
import mediapipe as mp
from mediapipe.tasks.python import BaseOptions, vision as mpv
from mat import HERE, load_common

RAISED_MM = 40            # higher than any tool lying flat
MAX_RAISED_MM = 700       # above this it's noise (or the camera itself)
EDGE_Y_MM = -15           # a hand blob must reach past the person's edge (mat y below this)
PERSON_STRIP_MM = 250     # how far beyond the person's edge we look (the forearm over the table)
SIDE_MARGIN_MM = 60       # margin around the mat on the other three sides
MIN_HAND_PX = 250         # at half resolution (320x240)
STATIC_MM = 25            # off the mat: closer than the start-up depth by less than this = static clutter
WARM_C = 30.0
THERMAL_MAX_AGE_S = 1.5
MP_MARGIN_MM = 60         # MediaPipe hand counts if a landmark lands on the mat + this margin
MODEL = os.path.join(HERE, "models", "hand_landmarker.task")
SIDE_CAM = "/dev/v4l/by-path/platform-xhci-hcd.0-usb-0:2:1.0-video-index0"   # table/side webcam (see CLAUDE.md)


def _landmarker():
    opts = mpv.HandLandmarkerOptions(base_options=BaseOptions(model_asset_path=MODEL), running_mode=mpv.RunningMode.VIDEO,
                                     num_hands=4, min_hand_detection_confidence=0.5, min_hand_presence_confidence=0.5)
    return mpv.HandLandmarker.create_from_options(opts)


class Thermal(threading.Thread):
    """MLX90640 on I2C, ~2 frames/s. .warm() raises if no frame for THERMAL_MAX_AGE_S."""
    def __init__(self):
        super().__init__(daemon=True)
        import board, busio, adafruit_mlx90640
        self.m = adafruit_mlx90640.MLX90640(busio.I2C(board.SCL, board.SDA, frequency=400000))
        self.m.refresh_rate = adafruit_mlx90640.RefreshRate.REFRESH_4_HZ
        self.t_max, self.at = None, 0.0
        self.start()

    def run(self):
        f = [0.0] * 768
        while True:
            try:
                self.m.getFrame(f)
            except (ValueError, RuntimeError, OSError):
                continue
            self.t_max, self.at = float(max(f)), time.time()

    def warm(self):
        if time.time() - self.at > THERMAL_MAX_AGE_S:
            raise RuntimeError("thermal camera stopped")
        return self.t_max > WARM_C


class SideCam:
    def __init__(self, dev=SIDE_CAM):
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640); self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(f"side camera {dev} not found")
        self.lm = _landmarker()

    def hand(self, t_ms):
        ok, img = self.cap.read()
        if not ok:
            raise RuntimeError("side camera stopped")
        r = self.lm.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(img, cv2.COLOR_BGR2RGB)), t_ms)
        return bool(r.hand_landmarks)


class HandFinder:
    def __init__(self, cam, side=True, thermal=True):
        self.cam = cam
        self.spot = load_common("handover_spot")
        self.base_xy = load_common("arm_base")
        self.lm = _landmarker()
        self.t0 = time.time()
        self.detail = {}
        # side camera + thermal only make sense once the hand-over spot is known (C6 aims them at it)
        self.side = SideCam() if (side and self.spot) else None
        self.thermal = Thermal() if (thermal and self.spot) else None
        # half-resolution grids for the depth rule
        self.s = 2
        h, w = cam.base.shape
        uu, vv = np.meshgrid(np.arange(0, w, self.s), np.arange(0, h, self.s))
        self.uu, self.vv = uu.astype(np.float64), vv.astype(np.float64)
        self.A = cam.A[::self.s, ::self.s]
        base = cam.base[::self.s, ::self.s]
        bh = base * self.A - cam.nc
        bh[base <= 0] = np.nan
        self.base_d = base
        self.base_raised = bh > RAISED_MM                  # raised at start-up (clutter); only ignored off the mat

    def status(self):
        s = "hand-over spot " + (f"({self.spot['x_mm']}, {self.spot['y_mm']}) r {self.spot.get('radius_mm', 100)} mm" if self.spot
                                 else "not set (common/handover_spot.json): every hand is zone 'work'; side cam + thermal off")
        if self.spot:
            s += f"; side camera {'on' if self.side else 'off'}; thermal {'on' if self.thermal else 'off'}"
        return s + ("; arm base known" if self.base_xy else "; arm base not set: dist_mm null")

    def _mat_xy(self, u, v, z):
        xy, _ = self.cam.drop_to_mat(u, v, z)
        return xy

    def _depth_hands(self, dep, draw):
        """Person-edge rule on the overhead depth. Returns (hands as arrays of mat xy points, raised blobs not at the edge)."""
        d = dep[::self.s, ::self.s]
        h = d * self.A - self.cam.nc
        valid = (d > 0) & np.isfinite(h)
        raised = valid & (h > RAISED_MM) & (h < MAX_RAISED_MM)
        idx = np.nonzero(raised)
        if idx[0].size == 0:
            return [], []
        z = d[idx].astype(np.float64)
        xy = self._mat_xy(self.uu[idx], self.vv[idx], z)
        x, y = xy[:, 0], xy[:, 1]
        W, H = self.cam.W, self.cam.Hm
        in_area = (x > -SIDE_MARGIN_MM) & (x < W + SIDE_MARGIN_MM) & (y > -PERSON_STRIP_MM) & (y < H + SIDE_MARGIN_MM)
        on_mat = (x >= 0) & (x <= W) & (y >= 0) & (y <= H)
        static = self.base_raised[idx] & (np.abs(self.base_d[idx] - d[idx]) < STATIC_MM) & ~on_mat
        keep = in_area & ~static
        mask = np.zeros(raised.shape, np.uint8)
        mask[idx[0][keep], idx[1][keep]] = 1
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        lab_at = lab[idx]
        hands, others = [], []
        for k in range(1, n):
            if stats[k, cv2.CC_STAT_AREA] < MIN_HAND_PX:
                continue
            sel = (lab_at == k) & keep
            pts = xy[sel]
            if pts.size == 0 or not np.any(on_mat[sel]):
                continue                                    # nothing over the mat itself
            at_edge = np.any(pts[:, 1] < EDGE_Y_MM)
            (hands if at_edge else others).append(pts[on_mat[sel]])
            if draw is not None:
                ys, xs = np.nonzero(lab == k)
                draw[ys * self.s, xs * self.s] = (0, 0, 255) if at_edge else (255, 128, 0)
        return hands, others

    def _mp_hands(self, col, dep, t_ms, draw):
        r = self.lm.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(col, cv2.COLOR_BGR2RGB)), t_ms)
        hands = []
        for lms in r.hand_landmarks:
            u = np.clip(np.array([p.x for p in lms]) * 640, 0, 639); v = np.clip(np.array([p.y for p in lms]) * 480, 0, 479)
            z = dep[v.astype(int), u.astype(int)].astype(np.float64)
            z[z <= 0] = np.median(z[z > 0]) if np.any(z > 0) else self.cam.z_mat
            xy = self._mat_xy(u, v, z)
            m = MP_MARGIN_MM
            ok = (xy[:, 0] > -m) & (xy[:, 0] < self.cam.W + m) & (xy[:, 1] > -m) & (xy[:, 1] < self.cam.Hm + m)
            if np.any(ok):
                hands.append(xy[ok])
                if draw is not None:
                    for a, b in zip(u, v): cv2.circle(draw, (int(a), int(b)), 3, (0, 255, 0), -1)
        return hands

    def _in_spot(self, pts):
        r = self.spot.get("radius_mm") or 100
        return bool(np.all(np.hypot(pts[:, 0] - self.spot["x_mm"], pts[:, 1] - self.spot["y_mm"]) <= r))

    def find(self, col, dep, draw=None):
        t_ms = int((time.time() - self.t0) * 1000)
        depth_hands, others = self._depth_hands(dep, draw)
        mp_hands = self._mp_hands(col, dep, t_ms, draw)
        over = depth_hands + mp_hands                       # hands seen by the overhead camera
        side_hand, warm = False, False
        thermal_hands = []
        if self.spot:
            if self.thermal: warm = self.thermal.warm()     # raises if the thermal camera stopped
            if self.side: side_hand = self.side.hand(t_ms)  # raises if the side camera stopped
            spot_pts = np.array([[self.spot["x_mm"], self.spot["y_mm"]]])
            raised_at_spot = [p for p in others if self._in_spot(p)]
            if warm and (side_hand or raised_at_spot):
                thermal_hands = raised_at_spot or [spot_pts]
        hands = over + thermal_hands
        present = bool(hands)
        zone = None
        if present:
            zone = "handover" if (self.spot and all(self._in_spot(p) for p in hands)) else "work"
        dist = None
        if present and self.base_xy:
            allp = np.vstack(hands)
            dist = round(float(np.min(np.hypot(allp[:, 0] - self.base_xy["x_mm"], allp[:, 1] - self.base_xy["y_mm"]))), 0)
        source = "both" if (over and thermal_hands) else ("thermal" if thermal_hands else "depth")
        self.detail = {"depth": len(depth_hands), "mediapipe": len(mp_hands), "side": int(side_hand), "warm": int(warm),
                       "raised_not_at_edge": len(others)}
        if draw is not None:
            cv2.polylines(draw, [np.int32(self.cam.mat_polygon_px())], True, (0, 255, 255), 1)
            txt = f"hand: {zone or 'none'} (depth {len(depth_hands)}, mediapipe {len(mp_hands)}, side {int(side_hand)}, warm {int(warm)})"
            cv2.putText(draw, txt, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255) if present else (0, 160, 0), 2)
        return {"present": present, "zone": zone, "dist_mm": dist, "source": source, "ts": time.time()}


if __name__ == "__main__":
    raise SystemExit("Run vision_node.py (it owns the RealSense):  python vision_node.py --dry --no-tools")
