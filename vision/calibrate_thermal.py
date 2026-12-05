"""Align the MLX90640 thermal camera (32x24) to the table webcam with a hand-wave test.

Run from this folder (nothing else using the webcam or the thermal camera):   python calibrate_thermal.py [seconds]
While it records, move ONE hand slowly over the mat (pause a moment at several places, cover the whole mat),
nobody else's hands over the mat. Stand on the person's side (markers 0-1, beside the camera) so
your body stays out of the thermal view. Webcam: MediaPipe palm centre, only hands over the mat (calib_side.json).
Thermal: centre of the warmest blob. Pairs closer than MAX_DT_S in time give an affine map
thermal pixel -> webcam pixel (RANSAC). Saves calib_thermal.json and calib_thermal_check.jpg.
"""
import json, os, sys, threading, time
import numpy as np, cv2, mediapipe as mp
from hands import SIDE_CAM, _landmarker

HERE = os.path.dirname(os.path.abspath(__file__))
SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 40
MAX_DT_S = 0.12
WARM_ABOVE_C = 4.0          # blob = pixels this much warmer than the frame median
PALM = [0, 5, 9, 13, 17]
MIN_SPREAD_PX = (300, 120)   # hand positions must cover this much of the webcam picture

side = json.load(open(os.path.join(HERE, "calib_side.json")))
H_side = np.array(side["H"]); W, Hm = (json.load(open(os.path.join(HERE, "calib.json")))[k] for k in ("W_mm", "H_mm"))

# thermal thread
import board, busio, adafruit_mlx90640
mlx = adafruit_mlx90640.MLX90640(busio.I2C(board.SCL, board.SDA, frequency=400000))
mlx.refresh_rate = adafruit_mlx90640.RefreshRate.REFRESH_4_HZ
therm, stop = [], False


def thermal_loop():
    f = [0.0] * 768
    while not stop:
        try:
            mlx.getFrame(f)
        except (ValueError, RuntimeError, OSError):
            continue
        therm.append((time.time(), np.array(f, np.float32).reshape(24, 32)))


threading.Thread(target=thermal_loop, daemon=True).start()

cap = cv2.VideoCapture(SIDE_CAM, cv2.CAP_V4L2); cap.set(3, 640); cap.set(4, 480); cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
lm = _landmarker()
cams, last_img = [], None
t0 = time.time()
print(f"recording {SECONDS:.0f} s: wave one hand slowly over the mat", flush=True)
while time.time() - t0 < SECONDS:
    ok, img = cap.read()
    if not ok: sys.exit("webcam gives no frames")
    t = time.time(); last_img = img
    r = lm.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(img, cv2.COLOR_BGR2RGB)), int((t - t0) * 1000))
    on_mat = []
    for h in r.hand_landmarks:
        pts = np.float32([[p.x * 640, p.y * 480] for p in h])
        palm = pts[PALM].mean(axis=0)
        x, y = cv2.perspectiveTransform(palm.reshape(1, 1, 2), H_side)[0, 0]
        if -80 <= x <= W + 80 and -150 <= y <= Hm + 80: on_mat.append(palm)
    cams.append((t, on_mat))
stop = True; cap.release()
print(f"webcam frames {len(cams)}, with one hand on the mat {sum(len(c[1]) == 1 for c in cams)}; thermal frames {len(therm)} "
      f"({len(therm) / SECONDS:.1f}/s), max temp {max(f.max() for _, f in therm):.1f} C", flush=True)


def blob(f):
    if not 0 < float(np.median(f)) < 45: return None   # corrupt frame
    thr = float(np.median(f)) + WARM_ABOVE_C
    m = (f > thr).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    if n < 2: return None
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    yy, xx = np.nonzero(lab == k); w = f[yy, xx] - thr
    return np.float32([np.sum(xx * w) / w.sum(), np.sum(yy * w) / w.sum()]), float(f.max())


src, dst = [], []
ct = np.array([c[0] for c in cams])
for t, f in therm:
    b = blob(f)
    if b is None: continue
    i = int(np.argmin(np.abs(ct - t)))
    if abs(ct[i] - t) > MAX_DT_S or len(cams[i][1]) != 1: continue
    src.append(b[0]); dst.append(cams[i][1][0])
src, dst = np.float32(src), np.float32(dst)
print(f"pairs (thermal blob + one webcam hand at the same time): {len(src)}", flush=True)
if len(src) < 8:
    sys.exit("too few pairs: wave slower, over the whole mat, and keep other hands away")
print(f"hand rows in the webcam picture: {dst[:, 1].min():.0f}-{dst[:, 1].max():.0f} px (mat spans ~180-420)", flush=True)
spread = dst.max(axis=0) - dst.min(axis=0)
if spread[0] < MIN_SPREAD_PX[0] or spread[1] < MIN_SPREAD_PX[1]:
    sys.exit(f"hand positions span only {spread[0]:.0f} x {spread[1]:.0f} webcam px (need {MIN_SPREAD_PX[0]} x {MIN_SPREAD_PX[1]}): "
             "cover the whole mat; calib_thermal.json NOT changed")
A, inl = cv2.estimateAffine2D(src, dst, ransacReprojThreshold=40)
inl = inl.ravel().astype(bool)
err = np.linalg.norm(cv2.transform(src.reshape(-1, 1, 2), A).reshape(-1, 2) - dst, axis=1)
print(f"inliers {inl.sum()}/{len(src)}, error on inliers: mean {err[inl].mean():.0f} px, max {err[inl].max():.0f} px "
      f"(one thermal pixel ~ {np.sqrt(abs(np.linalg.det(A[:, :2]))):.0f} webcam px)", flush=True)
json.dump({"A": A.tolist(), "frame": "thermal pixel (col 0-31, row 0-23) -> table webcam pixel (640x480), affine",
           "pairs": int(len(src)), "inliers": int(inl.sum()), "mean_err_px": round(float(err[inl].mean()), 1)},
          open(os.path.join(HERE, "calib_thermal.json"), "w"), indent=2)

# check picture: last thermal frame warped over the last webcam frame, pairs drawn
_, f = therm[-1]
fn = np.clip((f - f.min()) / max(1e-3, f.max() - f.min()) * 255, 0, 255).astype(np.uint8)
up = cv2.resize(fn, (320, 240), interpolation=cv2.INTER_CUBIC)
A3 = np.vstack([A, [0, 0, 1]]) @ np.array([[0.1, 0, -0.45], [0, 0.1, -0.45], [0, 0, 1]])
warp = cv2.warpAffine(cv2.applyColorMap(up, cv2.COLORMAP_INFERNO), A3[:2], (640, 480))
out = cv2.addWeighted(last_img, 0.6, warp, 0.4, 0)
for s, d, ok in zip(cv2.transform(src.reshape(-1, 1, 2), A).reshape(-1, 2), dst, inl):
    cv2.line(out, tuple(map(int, s)), tuple(map(int, d)), (0, 255, 0) if ok else (0, 0, 255), 1)
    cv2.circle(out, tuple(map(int, d)), 3, (255, 255, 255), -1)
cv2.imwrite(os.path.join(HERE, "calib_thermal_check.jpg"), out)
print("saved calib_thermal.json, calib_thermal_check.jpg (white = webcam palm, line to where thermal put it)")
