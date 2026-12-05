import time, board, busio, adafruit_mlx90640, numpy as np, cv2
i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
m = adafruit_mlx90640.MLX90640(i2c)
print("serial:", [hex(x) for x in m.serial_number])
m.refresh_rate = adafruit_mlx90640.RefreshRate.REFRESH_4_HZ
f = [0.0] * 768
for i in range(10):
    t0 = time.time()
    try:
        m.getFrame(f)
    except (ValueError, RuntimeError, OSError) as e:
        print("bad frame:", e); continue
    t = np.array(f).reshape(24, 32)
    print(f"frame {i}: min {t.min():.1f}  max {t.max():.1f}  mean {t.mean():.1f} C  ({1/(time.time()-t0):.1f} fps)")
img = cv2.applyColorMap(np.clip((t - 20) * 12, 0, 255).astype(np.uint8), cv2.COLORMAP_INFERNO)
cv2.imwrite("thermal.png", cv2.resize(img, (640, 480), interpolation=cv2.INTER_CUBIC))
print("saved thermal.png")
