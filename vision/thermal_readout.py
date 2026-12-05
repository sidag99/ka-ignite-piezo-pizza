"""Live thermal readout: hottest temperature and where the warm blob lands on the mat (via calib_thermal.json
-> table webcam pixel -> calib_side.json -> mat mm). For aiming the MLX90640 and checking its alignment.
    python thermal_readout.py [seconds]
The mat point assumes the warm thing is ON the mat (a hand above it lands a little further from the camera).
"""
import json, os, sys, time
import numpy as np, cv2
import board, busio, adafruit_mlx90640

HERE = os.path.dirname(os.path.abspath(__file__))
SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 20
WARM_ABOVE_C = 4.0
A = np.array(json.load(open(os.path.join(HERE, "calib_thermal.json")))["A"])
H = np.array(json.load(open(os.path.join(HERE, "calib_side.json")))["H"])
mlx = adafruit_mlx90640.MLX90640(busio.I2C(board.SCL, board.SDA, frequency=400000))
mlx.refresh_rate = adafruit_mlx90640.RefreshRate.REFRESH_4_HZ
f = [0.0] * 768
t0 = time.time()
while time.time() - t0 < SECONDS:
    try:
        mlx.getFrame(f)
    except (ValueError, RuntimeError, OSError):
        continue
    t = np.array(f, np.float32).reshape(24, 32)
    med = float(np.median(t)); thr = med + WARM_ABOVE_C
    if not 0 < med < 45: continue                 # corrupt frame (seen at start-up: median -17 C)
    m = (t > thr).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    line = f"{time.time() - t0:5.1f}s  max {t.max():4.1f} C  median {med:4.1f} C"
    if n > 1:
        k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        yy, xx = np.nonzero(lab == k); w = t[yy, xx] - thr
        c = np.float32([[[np.sum(xx * w) / w.sum(), np.sum(yy * w) / w.sum()]]])
        px = cv2.transform(c, A); mm = cv2.perspectiveTransform(px, H)[0, 0]
        line += f"  warm blob {st[k, cv2.CC_STAT_AREA]:3d} px at thermal ({c[0,0,0]:4.1f},{c[0,0,1]:4.1f}) -> mat ({mm[0]:5.0f}, {mm[1]:5.0f}) mm"
    else:
        line += "  no warm blob"
    print(line, flush=True)
