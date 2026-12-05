"""C8: find tools by colour tape, publish vision/tools at 5 Hz (contract: common/topics.md).

Run on the Pi from this folder (needs calib.json from calibrate.py; camera must not move after calibration):
    python tools.py --host <Mac IP, .10>      publish to the MQTT broker
    python tools.py --dry --show              no MQTT; print messages and open a debug window (use VNC)
Start with NO tools on the mat: the first second records the empty-mat depth.

Payload: {"tools": [{"id", "x_mm", "y_mm", "z_mm", "yaw_deg", "conf"}], "ts"}
Mat frame: origin = marker 0 centre, x -> marker 1, y -> marker 3, z up, mm.
yaw_deg: tool long axis from +x, counter-clockwise, 0-180. Tools in their holders are left out.
Fail-safe (C11): if the camera stops, wait_for_frames raises, the script exits and publishing stops.
"""
import argparse, json, os, time
import numpy as np, cv2, pyrealsense2 as rs

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("--host", default="localhost", help="MQTT broker (the Mac, .10)")
ap.add_argument("--port", type=int, default=1883)
ap.add_argument("--dry", action="store_true", help="print instead of publishing")
ap.add_argument("--show", action="store_true", help="debug window")
args = ap.parse_args()

TOPIC, RATE_HZ, MIN_AREA_PX = "vision/tools", 5, 150
FULL_CONF_AREA_PX = 800          # blob this big or bigger -> conf 1.0
HOLDER_RADIUS_MM = 40            # a tool this close to its holder counts as "in the holder"
MAT_MARGIN_MM = 40               # report only tools whose centre is inside the marker rectangle (+ this margin)

# HSV ranges (OpenCV H 0-179). Tune with --show under the venue lighting.
COLOURS = {
    "screwdriver": [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],  # red
    "cutter":      [((100, 120, 60), (130, 255, 255))],                                   # blue
    "tool3":       [((40, 80, 60), (85, 255, 255))],                                      # green
}

calib = json.load(open(os.path.join(HERE, "calib.json")))
H = np.array(calib["H"], dtype=np.float64)
MAT_W, MAT_H = calib["W_mm"], calib["H_mm"]
holders = {}
try:
    hj = json.load(open(os.path.join(HERE, "..", "common", "holders.json")))
    holders = {k: (v["x_mm"], v["y_mm"]) for k, v in hj.items()
               if isinstance(v, dict) and v.get("x_mm") is not None and v.get("y_mm") is not None}
except (OSError, ValueError, KeyError):
    pass
print("holders known:", sorted(holders) or "none yet (common/holders.json not filled)")

pub = None
if not args.dry:
    import paho.mqtt.client as mqtt
    pub = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    pub.connect(args.host, args.port, 30)
    pub.loop_start()

p = rs.pipeline(); cfg = rs.config()
cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 15)
cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15)
prof = p.start(cfg)
scale = prof.get_device().first_depth_sensor().get_depth_scale() * 1000.0   # depth units -> mm
intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
cx, cy, fx, fy = intr.ppx, intr.ppy, intr.fx, intr.fy
align = rs.align(rs.stream.color)

def frames():
    f = align.process(p.wait_for_frames(timeout_ms=1000))
    return (np.asanyarray(f.get_color_frame().get_data()),
            np.asanyarray(f.get_depth_frame().get_data()).astype(np.float32) * scale)

for _ in range(15): frames()
base = np.median(np.stack([frames()[1] for _ in range(15)]), axis=0)
base[base == 0] = np.nan

def to_mat(pts_px):
    return cv2.perspectiveTransform(np.float32(pts_px).reshape(-1, 1, 2), H).reshape(-1, 2)

def deproject(u, v, z):
    """Pixel(s) + depth (mm) -> 3D camera-frame points (mm)."""
    return np.stack([(np.asarray(u) - cx) / fx * z, (np.asarray(v) - cy) / fy * z, np.broadcast_to(z, np.shape(u))], axis=-1)

# Mat plane in 3D from the empty-mat depth (works with the camera at an angle, unlike one mat distance).
# Least-squares plane through the mat pixels, refit once without outliers (anything left on the mat).
mat_px = cv2.perspectiveTransform(np.float32([[0, 0], [MAT_W, 0], [MAT_W, MAT_H], [0, MAT_H]]).reshape(-1, 1, 2), np.linalg.inv(H))
mat_mask = np.zeros(base.shape, np.uint8); cv2.fillPoly(mat_mask, [np.int32(mat_px)], 1)
vv, uu = np.nonzero((mat_mask > 0) & np.isfinite(base)); vv, uu = vv[::7], uu[::7]
P = deproject(uu, vv, base[vv, uu])
for _ in range(2):
    c0 = P.mean(axis=0); n = np.linalg.svd(P - c0, full_matrices=False)[2][2]; n = n if n[2] < 0 else -n   # normal points up, towards the camera
    resid = (P - c0) @ n
    P = P[np.abs(resid) < 10]
plane_n, plane_c = n, c0
z_mat = float(np.nanmedian(base[mat_mask > 0]))
tilt = float(np.degrees(np.arccos(abs(plane_n[2]))))
print(f"mat plane: {z_mat:.0f} mm away (median), camera tilt {tilt:.0f} deg from straight down, fit rms {np.sqrt(np.mean(resid ** 2)):.1f} mm; "
      f"{'dry run' if args.dry else f'broker {args.host}:{args.port}'}; topic {TOPIC}")

def drop_to_mat(pts_px, z):
    """Pixels of a raised part at depth z -> pixels of the mat point straight below it (removes parallax), and its height."""
    X = deproject(pts_px[:, 0], pts_px[:, 1], np.full(len(pts_px), z))
    h = (X - plane_c) @ plane_n                      # height above the mat, mm
    Xm = X - h[:, None] * plane_n                    # straight down onto the plane
    return np.c_[Xm[:, 0] / Xm[:, 2] * fx + cx, Xm[:, 1] / Xm[:, 2] * fy + cy], float(np.mean(h))

def on_mat(cnt):
    """Contour centre (projected onto the mat plane) inside the marker rectangle + MAT_MARGIN_MM."""
    m = cv2.moments(cnt)
    if m["m00"] == 0: return False
    x, y = to_mat([[m["m10"] / m["m00"], m["m01"] / m["m00"]]])[0]
    return -MAT_MARGIN_MM <= x <= MAT_W + MAT_MARGIN_MM and -MAT_MARGIN_MM <= y <= MAT_H + MAT_MARGIN_MM

kernel = np.ones((5, 5), np.uint8)
period = 1.0 / RATE_HZ
try:
    while True:
        t0 = time.time()
        col, dep = frames()
        hsv = cv2.cvtColor(col, cv2.COLOR_BGR2HSV)
        out = []
        for name, ranges in COLOURS.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, lo, hi)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cnts = [c for c in cnts if on_mat(c)]           # table clutter, the arm, people off the mat
            if not cnts:
                continue
            c = max(cnts, key=cv2.contourArea)
            area = cv2.contourArea(c)
            if area < MIN_AREA_PX:
                continue
            rect = cv2.minAreaRect(c)
            blob = np.zeros(mask.shape, np.uint8); cv2.drawContours(blob, [c], -1, 255, -1)
            d = dep[blob > 0]; d = d[d > 0]
            if d.size:
                pts, height = drop_to_mat(cv2.boxPoints(rect), float(np.median(d)))
                height = max(0.0, height)
            else:
                pts, height = cv2.boxPoints(rect), 0.0      # no depth: assume it lies on the mat
            mpts = to_mat(pts)
            centre = mpts.mean(axis=0)
            e1, e2 = mpts[1] - mpts[0], mpts[2] - mpts[1]
            axis = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
            yaw = float(np.degrees(np.arctan2(axis[1], axis[0]))) % 180.0
            hx = holders.get(name)
            if hx and np.hypot(centre[0] - hx[0], centre[1] - hx[1]) < HOLDER_RADIUS_MM:
                continue
            out.append({"id": name, "x_mm": round(float(centre[0]), 1), "y_mm": round(float(centre[1]), 1),
                        "z_mm": round(height, 1), "yaw_deg": round(yaw, 1),
                        "conf": round(min(1.0, area / FULL_CONF_AREA_PX), 2)})
            if args.show:
                cv2.drawContours(col, [np.int32(cv2.boxPoints(rect))], -1, (255, 255, 255), 2)
                u, v = rect[0]
                cv2.putText(col, f"{name} {centre[0]:.0f},{centre[1]:.0f} {yaw:.0f}deg",
                            (int(u) + 8, int(v)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        msg = json.dumps({"tools": out, "ts": time.time()})
        if pub: pub.publish(TOPIC, msg)
        else: print(msg)
        if args.show:
            cv2.imshow("tools", col)
            if cv2.waitKey(1) & 0xFF in (ord('q'), 27): break
        time.sleep(max(0.0, period - (time.time() - t0)))
finally:
    p.stop()
    if pub: pub.loop_stop(); pub.disconnect()
    cv2.destroyAllWindows()
