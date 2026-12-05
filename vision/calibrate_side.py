"""Calibrate the table/side webcam to the mat frame, using marker CORNERS (works with only 2 markers in view).

1. The RealSense (already calibrated, calib.json) sees all 4 markers: each marker corner is mapped to mat mm.
   Saved to marker_corners.json (re-run if a marker moves).
2. The webcam finds whichever markers it sees; their corners (>= 8 points from 2 markers) give the
   webcam's pixel -> mat homography. Saved to calib_side.json. Reports the error per corner.
Run from this folder with nothing else holding the RealSense:   python calibrate_side.py
"""
import json, os, sys
import numpy as np, cv2
from hands import SIDE_CAM

HERE = os.path.dirname(os.path.abspath(__file__))
det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))


def detect(frames):
    """Median corners per marker id (0-3) over several frames."""
    seen = {}
    for img in frames:
        cs, ids, _ = det.detectMarkers(img)
        for i, c in zip([] if ids is None else ids.flatten(), cs):
            if int(i) in range(4): seen.setdefault(int(i), []).append(c[0])
    return {k: np.median(v, axis=0) for k, v in seen.items()}


# 1. marker corners in mat mm from the RealSense
import pyrealsense2 as rs
H_rs = np.array(json.load(open(os.path.join(HERE, "calib.json")))["H"])
p = rs.pipeline(); cfg = rs.config(); cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15); p.start(cfg)
try:
    for _ in range(30): p.wait_for_frames()
    rs_frames = [np.asanyarray(p.wait_for_frames().get_color_frame().get_data()).copy() for _ in range(20)]
finally:
    p.stop()
rs_corners = detect(rs_frames)
if len(rs_corners) < 4:
    sys.exit(f"RealSense sees only markers {sorted(rs_corners)}; all 4 needed")
mat_corners = {k: cv2.perspectiveTransform(np.float32(v).reshape(-1, 1, 2), H_rs).reshape(-1, 2) for k, v in rs_corners.items()}
json.dump({str(k): v.round(1).tolist() for k, v in mat_corners.items()}, open(os.path.join(HERE, "marker_corners.json"), "w"), indent=1)
for k, v in sorted(mat_corners.items()):
    print(f"marker {k}: centre ({v.mean(axis=0)[0]:.1f}, {v.mean(axis=0)[1]:.1f}) mm, side {np.mean([np.linalg.norm(v[i] - v[(i + 1) % 4]) for i in range(4)]):.1f} mm")

# 2. webcam
cap = cv2.VideoCapture(SIDE_CAM, cv2.CAP_V4L2); cap.set(3, 640); cap.set(4, 480)
frames = []
for _ in range(40):
    ok, f = cap.read()
    if ok: frames.append(f)
cap.release()
if not frames:
    sys.exit("side webcam gives no frames")
side = detect(frames[10:])
print("webcam sees markers", sorted(side))
if len(side) < 2:
    sys.exit("need at least 2 markers in the webcam picture")
src = np.vstack([side[k] for k in sorted(side)]); dst = np.vstack([mat_corners[k] for k in sorted(side)])
H, _ = cv2.findHomography(np.float32(src), np.float32(dst))
err = np.linalg.norm(cv2.perspectiveTransform(np.float32(src).reshape(-1, 1, 2), H).reshape(-1, 2) - dst, axis=1)
print(f"corner error: mean {err.mean():.1f} mm, max {err.max():.1f} mm (from {len(side)} markers)")
json.dump({"H": H.tolist(), "markers_used": sorted(side), "res": [640, 480], "device": SIDE_CAM,
           "frame": "webcam pixel -> mat mm (points on the mat plane)"}, open(os.path.join(HERE, "calib_side.json"), "w"), indent=2)
out = frames[-1].copy()
Hi = np.linalg.inv(H)
W, Hm = json.load(open(os.path.join(HERE, "calib.json")))["W_mm"], json.load(open(os.path.join(HERE, "calib.json")))["H_mm"]
poly = cv2.perspectiveTransform(np.float32([[0, 0], [W, 0], [W, Hm], [0, Hm]]).reshape(-1, 1, 2), Hi)
cv2.polylines(out, [np.int32(poly)], True, (0, 255, 255), 2)
for x in range(0, int(W) + 1, 100):
    for y in range(0, int(Hm) + 1, 100):
        u, v = cv2.perspectiveTransform(np.float32([[[x, y]]]), Hi)[0, 0]
        cv2.circle(out, (int(u), int(v)), 3, (0, 0, 255), -1)
cv2.imwrite(os.path.join(HERE, "calib_side_check.jpg"), out)
print("saved calib_side.json, marker_corners.json, calib_side_check.jpg (yellow = mat outline, red = 100 mm grid)")
