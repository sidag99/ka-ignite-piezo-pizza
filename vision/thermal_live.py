import time, board, busio, adafruit_mlx90640, numpy as np, cv2
i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
m = adafruit_mlx90640.MLX90640(i2c)
m.refresh_rate = adafruit_mlx90640.RefreshRate.REFRESH_4_HZ
f = [0.0] * 768
HAND_C = 30.0
while True:
    t0 = time.time()
    try:
        m.getFrame(f)
    except (ValueError, RuntimeError, OSError):
        continue
    t = np.array(f).reshape(24, 32)
    img = cv2.applyColorMap(np.clip((t - 20) * 12, 0, 255).astype(np.uint8), cv2.COLORMAP_INFERNO)
    img = cv2.resize(img, (640, 480), interpolation=cv2.INTER_CUBIC)
    hot = t.max() > HAND_C
    cv2.putText(img, f"max {t.max():.1f}C {'HAND' if hot else ''} {1/(time.time()-t0):.1f}fps",
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0) if hot else (255, 255, 255), 2)
    cv2.imshow("thermal", img)
    if cv2.waitKey(1) & 0xFF in (ord('q'), 27): break
cv2.destroyAllWindows()
