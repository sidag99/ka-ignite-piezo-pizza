"""Overhead RealSense + mat geometry, shared by tools.py and hands.py (one process owns the camera: vision_node.py).

- calib.json (from calibrate.py): homography from colour pixels to the mat frame (mm).
- At start-up the mat plane is fitted in 3D from the depth picture, so heights and parallax are right even though
  the camera looks at the mat at an angle.
Mat frame (common/topics.md): origin = marker 0 centre, x -> marker 1, y -> marker 3, z up, mm.
Fail-safe (C11): frames() raises when the camera stops; callers let it end the process so publishing stops.
"""
import json, os, time
import numpy as np, cv2

HERE = os.path.dirname(os.path.abspath(__file__))
FPS = 30          # 640x480 depth + colour at 30 fps works even on the USB 2 cable (tested Sat 20:30)


def load_common(name):
    """common/<name>.json with its x_mm/y_mm filled, else None."""
    try:
        d = json.load(open(os.path.join(HERE, "..", "common", name + ".json")))
    except (OSError, ValueError):
        return None
    return d if d.get("x_mm") is not None and d.get("y_mm") is not None else None


class Overhead:
    def __init__(self, calib_path=os.path.join(HERE, "calib.json")):
        calib = json.load(open(calib_path))
        self.H = np.array(calib["H"], dtype=np.float64)
        self.W, self.Hm = calib["W_mm"], calib["H_mm"]
        import pyrealsense2 as rs                           # only here: the Mac (RemoteOverhead) has no RealSense
        self.p = rs.pipeline(); cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, FPS)
        cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, FPS)
        prof = self.p.start(cfg)
        self.scale = prof.get_device().first_depth_sensor().get_depth_scale() * 1000.0   # depth units -> mm
        i = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.cx, self.cy, self.fx, self.fy = i.ppx, i.ppy, i.fx, i.fy
        self.align = rs.align(rs.stream.color)
        self._init_geometry()

    def _init_geometry(self):
        """Needs self.H, W, Hm, cx, cy, fx, fy and a working frames(): records the empty-mat depth, fits the mat plane."""
        for _ in range(FPS): self.frames()
        self.base = np.median(np.stack([self.frames()[1] for _ in range(15)]), axis=0)   # start-up depth, mm (0 = none)
        self._fit_plane()
        uu, vv = np.meshgrid(np.arange(640, dtype=np.float32), np.arange(480, dtype=np.float32))
        n = self.n
        # height = (X - c) . n with X = deproject(u, v, z)  ->  height = z * A(u, v) - n.c
        self.A = n[0] * (uu - self.cx) / self.fx + n[1] * (vv - self.cy) / self.fy + n[2]
        self.nc = float(n @ self.c)

    def frames(self):
        f = self.align.process(self.p.wait_for_frames(timeout_ms=1000))
        self.frame_ts = time.time()
        return (np.asanyarray(f.get_color_frame().get_data()),
                np.asanyarray(f.get_depth_frame().get_data()).astype(np.float32) * self.scale)

    def stop(self):
        self.p.stop()

    def to_mat(self, pts_px):
        """Pixels of points ON the mat -> mat mm."""
        return cv2.perspectiveTransform(np.float32(pts_px).reshape(-1, 1, 2), self.H).reshape(-1, 2)

    def mat_polygon_px(self, margin=0.0):
        m = margin
        pts = [[-m, -m], [self.W + m, -m], [self.W + m, self.Hm + m], [-m, self.Hm + m]]
        return cv2.perspectiveTransform(np.float32(pts).reshape(-1, 1, 2), np.linalg.inv(self.H)).reshape(-1, 2)

    def deproject(self, u, v, z):
        """Pixel(s) + depth (mm) -> 3D camera-frame points (mm)."""
        u, v, z = np.asarray(u, np.float64), np.asarray(v, np.float64), np.asarray(z, np.float64)
        return np.stack([(u - self.cx) / self.fx * z, (v - self.cy) / self.fy * z, np.broadcast_to(z, u.shape)], axis=-1)

    def _fit_plane(self):
        """Least-squares plane through the mat pixels' 3D points, refit once without outliers (things on the mat)."""
        mask = np.zeros(self.base.shape, np.uint8); cv2.fillPoly(mask, [np.int32(self.mat_polygon_px())], 1)
        vv, uu = np.nonzero((mask > 0) & (self.base > 0)); vv, uu = vv[::7], uu[::7]
        P = self.deproject(uu, vv, self.base[vv, uu])
        for _ in range(2):
            c = P.mean(axis=0)
            n = np.linalg.svd(P - c, full_matrices=False)[2][2]
            n = n if n[2] < 0 else -n                       # normal points up, towards the camera
            resid = (P - c) @ n
            P = P[np.abs(resid) < 10]
        self.n, self.c = n, c
        self.fit_rms = float(np.sqrt(np.mean(resid ** 2)))
        self.z_mat = float(np.median(self.base[(mask > 0) & (self.base > 0)]))
        self.tilt_deg = float(np.degrees(np.arccos(abs(n[2]))))

    def height_map(self, dep):
        """Height above the mat plane for every pixel, mm (NaN where there is no depth)."""
        h = dep * self.A - self.nc
        h[dep <= 0] = np.nan
        return h

    def drop_to_mat(self, u, v, z):
        """Raised point(s) at pixel (u, v) and depth z -> (mat mm of the point straight below, height mm)."""
        X = self.deproject(u, v, z).reshape(-1, 3)
        h = (X - self.c) @ self.n
        Xm = X - h[:, None] * self.n
        px = np.c_[Xm[:, 0] / Xm[:, 2] * self.fx + self.cx, Xm[:, 1] / Xm[:, 2] * self.fy + self.cy]
        return self.to_mat(px), h

    def info(self):
        return (f"mat {self.W:.0f} x {self.Hm:.0f} mm, {self.z_mat:.0f} mm away (median), camera tilt {self.tilt_deg:.0f} deg "
                f"from straight down, plane fit rms {self.fit_rms:.1f} mm")
