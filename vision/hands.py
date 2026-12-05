"""C10: spot hands -> vision/hand payload (contract: common/topics.md). Used by vision_node.py.

Payload: {"present": bool, "zone": "work"/"handover"/null, "dist_mm": number/null, "source": "depth"/"thermal"/"both", "ts"}

Three cameras, any one seeing a hand is enough (more detections = more STOPs = the safe side):
1. Overhead RealSense depth, person-edge rule: something raised over the mat (> RAISED_MM) that is connected to the
   person's edge (marker 0 -> 1 side, mat y < 0). The robot arm stands on the far side and never touches that edge.
   Things already raised off the mat at start-up (cups, bottles) are ignored.
2. MediaPipe Hands on the overhead colour picture: a hand whose landmarks land on the mat (+ margin).
3. Table webcam (calib_side.json) + thermal (calib_thermal.json), on the person's side looking across the mat:
   MediaPipe Hands on the webcam; a hand counts if its landmarks land on the mat (+ margin). The thermal camera then
   says whether it is warm (warm pixels = frame median + WARM_ABOVE_C, checked in the webcam picture, so the hand's
   height doesn't matter). Webcam mat positions are rough (a raised hand looks further away from this low camera),
   so they are only used for presence and dist_mm, never to allow the hand-over zone.

zone: "handover" only when the overhead camera sees every hand inside the hand-over radius and the webcam sees no
      extra hand; otherwise "work" (always "work" while common/handover_spot.json is unset: the supervisor stops).
dist_mm: mat distance from the closest hand point to the arm base (common/arm_base.json), null until A sets it.
source: "depth" = overhead camera only, "thermal" = table webcam (+ thermal) only, "both" = both.
Fail-safe (C11): if the webcam or the thermal camera (when in use) stops, raise -> the process exits and
publishing stops. The supervisor treats missing messages as STOP.
"""
import json, os, threading, time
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
WARM_ABOVE_C = 4.0        # warm = this much above the thermal frame median (a hand reads 26-30 C at ~0.6 m, room ~20 C)
WARM_PAD_PX = 30          # thermal is ~1 thermal px (~24 webcam px) off; widen the webcam hand box by this
THERMAL_MAX_AGE_S = 1.0         # 2 missed thermal frames (2 fps) -> stop
SIDE_MAX_AGE_S = 0.5
MP_MAX_AGE_S = 0.5         # overhead MediaPipe result older than this -> stop (fail-safe)
MP_MARGIN_MM = 60         # MediaPipe hand counts if a landmark lands on the mat + this margin
MODEL = os.path.join(HERE, "models", "hand_landmarker.task")
SIDE_CAM = "/dev/v4l/by-path/platform-xhci-hcd.0-usb-0:2:1.0-video-index0"   # table/side webcam (see CLAUDE.md)


def _landmarker():
    opts = mpv.HandLandmarkerOptions(base_options=BaseOptions(model_asset_path=MODEL), running_mode=mpv.RunningMode.VIDEO,
                                     num_hands=4, min_hand_detection_confidence=0.5, min_hand_presence_confidence=0.5)
    return mpv.HandLandmarker.create_from_options(opts)


class Thermal(threading.Thread):
    """MLX90640 on I2C, ~2 frames/s. warm_px() -> warm pixels as table-webcam pixels; raises if the camera stopped."""
    def __init__(self):
        super().__init__(daemon=True)
        import board, busio, adafruit_mlx90640
        self.A = np.array(json.load(open(os.path.join(HERE, "calib_thermal.json")))["A"])
        self.m = adafruit_mlx90640.MLX90640(busio.I2C(board.SCL, board.SDA, frequency=400000))
        self.m.refresh_rate = adafruit_mlx90640.RefreshRate.REFRESH_4_HZ
        self.frame, self.at = None, 0.0
        self.start()
        for _ in range(50):                                 # first frame takes ~1-2 s
            if self.frame is not None: break
            time.sleep(0.1)
        if self.frame is None:
            raise RuntimeError("thermal camera gives no frames")

    def run(self):
        f = [0.0] * 768
        while True:
            try:
                self.m.getFrame(f)
            except (ValueError, RuntimeError, OSError):
                continue
            t = np.array(f, np.float32).reshape(24, 32)
            if 0 < np.median(t) < 45:                       # skip corrupt frames
                self.frame, self.at = t, time.time()

    def warm_px(self):
        if time.time() - self.at > THERMAL_MAX_AGE_S:
            raise RuntimeError("thermal camera stopped")
        t = self.frame
        rr, cc = np.nonzero(t > np.median(t) + WARM_ABOVE_C)
        px = cv2.transform(np.float32(np.c_[cc, rr]).reshape(-1, 1, 2), self.A).reshape(-1, 2) if rr.size else np.zeros((0, 2))
        return px, float(t.max())


class SideCam(threading.Thread):
    """Table webcam. Its own thread grabs frames and runs MediaPipe on the newest one, so it works in parallel with
    the overhead camera. hands() returns the latest result; raises if that result is older than SIDE_MAX_AGE_S."""
    def __init__(self, W, Hm, dev=SIDE_CAM, hz=19, cap=None):
        super().__init__(daemon=True)
        self.H = np.array(json.load(open(os.path.join(HERE, "calib_side.json")))["H"])
        self.W, self.Hm = W, Hm
        if cap is None:                                     # cap: a stand-in with read() (remote.RemoteCap on the Mac)
            cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.cap = cap
        if not self.cap.isOpened():
            raise RuntimeError(f"side camera {dev} not found")
        self.lm = _landmarker()
        self.period, self.next_t = 1.0 / hz, 0.0            # MediaPipe rate cap (frames in between are just drained)
        self.result, self.at, self.dt = None, 0.0, 0.0      # (hands, frame), frame time, MediaPipe time
        self.start()
        for _ in range(50):
            if self.result is not None: break
            time.sleep(0.1)

    def run(self):
        t0 = time.time()
        while True:
            ok, img = self.cap.read()
            if not ok:
                time.sleep(0.05); continue
            at = time.time()
            if at < self.next_t:
                continue                                    # keep the buffer fresh, skip MediaPipe on this one
            self.next_t = max(self.next_t + self.period, at - self.period / 2)   # average hz on the ~30 fps grid
            r = self.lm.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(img, cv2.COLOR_BGR2RGB)),
                                         int((at - t0) * 1000))
            out = []
            for lms in r.hand_landmarks:
                px = np.float32([[p.x * 640, p.y * 480] for p in lms])
                xy = cv2.perspectiveTransform(px.reshape(-1, 1, 2), self.H).reshape(-1, 2)
                m = MP_MARGIN_MM
                if np.any((xy[:, 0] > -m) & (xy[:, 0] < self.W + m) & (xy[:, 1] > -m) & (xy[:, 1] < self.Hm + m)):
                    out.append((px, xy))
            self.result, self.at, self.dt = (out, img), at, time.time() - at

    def hands(self, t_ms=None):
        """[(webcam landmark pixels (21x2), rough mat xy (21x2))] for hands over the mat, and the frame."""
        if self.result is None or time.time() - self.at > SIDE_MAX_AGE_S:
            raise RuntimeError("side camera stopped")
        return self.result


class HandFinder:
    def __init__(self, cam, side=True, thermal=True, side_hz=19, side_cap=None, thermal_factory=None):
        self.cam = cam
        self.spot = load_common("handover_spot")
        self.base_xy = load_common("arm_base")
        self.lm = _landmarker()
        self.t0 = time.time()
        self.detail = {}
        self.side_view = None
        self._mp_job, self._mp_res, self._mp_last_t, self._mp_first = None, None, None, None
        threading.Thread(target=self._mp_loop, daemon=True).start()
        self.side = SideCam(cam.W, cam.Hm, hz=side_hz, cap=side_cap) if side else None
        self.thermal = (thermal_factory or Thermal)() if (thermal and self.side) else None   # checked against webcam hands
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
                                 else "not set (common/handover_spot.json): every hand is zone 'work'")
        s += f"; table webcam {'on' if self.side else 'off'}; thermal {'on' if self.thermal else 'off'}"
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

    def _mp_loop(self):
        """Overhead MediaPipe in its own thread, always on the newest frame find() handed over."""
        while True:
            job = self._mp_job
            if job is None or job[2] == self._mp_last_t:
                time.sleep(0.003); continue
            col, dep, t_ms, at = job
            self._mp_last_t = t_ms
            r = self.lm.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(col, cv2.COLOR_BGR2RGB)), t_ms)
            hands, pix = [], []
            for lms in r.hand_landmarks:
                u = np.clip(np.array([p.x for p in lms]) * 640, 0, 639); v = np.clip(np.array([p.y for p in lms]) * 480, 0, 479)
                z = dep[v.astype(int), u.astype(int)].astype(np.float64)
                z[z <= 0] = np.median(z[z > 0]) if np.any(z > 0) else self.cam.z_mat
                xy = self._mat_xy(u, v, z)
                m = MP_MARGIN_MM
                ok = (xy[:, 0] > -m) & (xy[:, 0] < self.cam.W + m) & (xy[:, 1] > -m) & (xy[:, 1] < self.cam.Hm + m)
                if np.any(ok):
                    hands.append(xy[ok]); pix.append(np.c_[u, v])
            self._mp_res = (hands, pix, at)

    def _mp_hands(self, col, dep, t_ms, draw):
        """Hand the frame to the MediaPipe thread; return its newest result (at most a frame or two old)."""
        self._mp_job = (col, dep, t_ms, time.time())
        self._mp_first = self._mp_first or time.time()
        res = self._mp_res
        if res is None:
            if time.time() - self._mp_first > 3: raise RuntimeError("overhead MediaPipe gives no results")
            return []
        hands, pix, at = res
        if time.time() - at > MP_MAX_AGE_S:
            raise RuntimeError("overhead MediaPipe stalled")
        if draw is not None:
            for uv in pix:
                for a, b in uv: cv2.circle(draw, (int(a), int(b)), 3, (0, 255, 0), -1)
        return hands

    def _in_spot(self, pts):
        r = self.spot.get("radius_mm") or 100
        return bool(np.all(np.hypot(pts[:, 0] - self.spot["x_mm"], pts[:, 1] - self.spot["y_mm"]) <= r))

    def _side_hands(self, t_ms, draw):
        """Webcam hands over the mat, each with a warm flag from the thermal camera (None without thermal)."""
        hands, img = self.side.hands(t_ms)                  # raises if the webcam stopped
        warm_px, t_max = self.thermal.warm_px() if self.thermal else (None, None)   # raises if the thermal stopped
        out = []
        for px, xy in hands:
            warm = None
            if warm_px is not None:
                lo, hi = px.min(axis=0) - WARM_PAD_PX, px.max(axis=0) + WARM_PAD_PX
                warm = bool(np.any(np.all((warm_px >= lo) & (warm_px <= hi), axis=1)))
            out.append((px, xy, warm))
        if draw is not None:                                # webcam inset, top right
            ins = img.copy()
            if warm_px is not None:
                for a, b in warm_px: cv2.circle(ins, (int(a), int(b)), 6, (0, 140, 255), 2)
            for px, _, warm in out:
                for a, b in px: cv2.circle(ins, (int(a), int(b)), 4, (0, 255, 0) if warm is not False else (255, 0, 255), -1)
            self.side_view = ins                            # full-size annotated webcam picture (live view)
            ins = cv2.resize(ins, (213, 160))
            draw[0:160, -213:] = ins
            cv2.rectangle(draw, (draw.shape[1] - 213, 0), (draw.shape[1] - 1, 159), (255, 255, 255), 1)
        return out, t_max

    def find(self, col, dep, draw=None):
        t_ms = int((time.time() - self.t0) * 1000)
        depth_hands, others = self._depth_hands(dep, draw)
        mp_hands = self._mp_hands(col, dep, t_ms, draw)
        over = depth_hands + mp_hands                       # hands seen by the overhead camera (good mat positions)
        side, t_max = self._side_hands(t_ms, draw) if self.side else ([], None)
        present = bool(over or side)
        zone = None
        if present:
            # hand-over only on overhead positions; a webcam hand the overhead camera doesn't account for -> work
            zone = "handover" if (self.spot and over and all(self._in_spot(p) for p in over)
                                  and len(side) <= len(over)) else "work"
        dist = None
        if present and self.base_xy:                        # webcam points are biased towards the arm: conservative
            allp = np.vstack([p for p in over] + [xy for _, xy, _ in side])
            dist = round(float(np.min(np.hypot(allp[:, 0] - self.base_xy["x_mm"], allp[:, 1] - self.base_xy["y_mm"]))), 0)
        source = "both" if (over and side) else ("thermal" if side else "depth")
        n_warm = sum(1 for *_, w in side if w)
        self.detail = {"depth": len(depth_hands), "mediapipe": len(mp_hands), "webcam": len(side),
                       "webcam_warm": n_warm if self.thermal else None,
                       "thermal_max_c": round(t_max, 1) if t_max is not None else None, "raised_not_at_edge": len(others)}
        if draw is not None:
            cv2.polylines(draw, [np.int32(self.cam.mat_polygon_px())], True, (0, 255, 255), 1)
            txt = f"hand: {zone or 'none'} (depth {len(depth_hands)}, mp {len(mp_hands)}, webcam {len(side)}, warm {n_warm})"
            cv2.putText(draw, txt, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255) if present else (0, 160, 0), 2)
        return {"present": present, "zone": zone, "dist_mm": dist, "source": source, "ts": time.time()}


if __name__ == "__main__":
    raise SystemExit("Run vision_node.py (it owns the RealSense):  python vision_node.py --dry --no-tools")
