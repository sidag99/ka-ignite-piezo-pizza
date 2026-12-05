"""Pi camera server (C): reads the cameras and publishes their frames; all vision runs on the Mac
(vision_node.py --remote, mac/detector_node.py). Plan: mac/ALL_ON_MAC.md. Topics: common/topics.md.

    python cam_server.py --host 192.168.10.27          (systemd: cam-server, replaces vision-node)

cam/overhead  30 Hz  {"jpg", "depth_png", "w", "h", "ts"}  RealSense colour JPEG + depth aligned to colour,
                     320x240 uint16 mm PNG (0 = no reading), same capture; ts = capture time
cam/side      30 Hz  {"jpg", "w", "h", "ts"}  table webcam (its own MJPEG frame, not re-encoded)
cam/thermal   ~2 Hz  {"c": [768 numbers, C, 24 rows x 32], "ts"}; corrupt frames are not sent
cam/gripper    5 Hz  {"jpg", "w", "h", "ts"}  gripper (wrist) camera
cam/info      retained, on start + 1 Hz  {"overhead": {"fx", "fy", "cx", "cy", "w", "h"}, "depth": {"w", "h"}, "ts"}

Fail-safe: no RealSense frame for 1.5 s -> exit (systemd restarts it). The webcam, thermal and gripper threads
log a failure, stop sending that topic and keep retrying; the Mac then sees the topic stale and stops vision/hand.
Never runs together with vision_node.py on the Pi (both need the RealSense).
"""
import argparse, base64, json, os, sys, threading, time
import numpy as np, cv2
import paho.mqtt.client as mqtt
SIDE_CAM = "/dev/v4l/by-path/platform-xhci-hcd.0-usb-0:2:1.0-video-index0"      # table webcam (as hands.py)

GRIPPER_CAM = "/dev/v4l/by-path/platform-xhci-hcd.1-usb-0:1:1.0-video-index0"   # see CLAUDE.md
WATCHDOG_S = 1.5

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--host", default="192.168.10.27", help="MQTT broker (the Mac)")
ap.add_argument("--port", type=int, default=1883)
ap.add_argument("--fps", type=int, default=30, help="RealSense rate (cam/overhead)")
ap.add_argument("--side-hz", type=float, default=30)
ap.add_argument("--gripper-hz", type=float, default=5)
ap.add_argument("--jpeg-q", type=int, default=80)
ap.add_argument("--no-side", action="store_true")
ap.add_argument("--no-thermal", action="store_true")
ap.add_argument("--no-gripper", action="store_true")
args = ap.parse_args()

pub = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
pub.connect(args.host, args.port, 10)
pub.loop_start()
count = {"cam/overhead": 0, "cam/side": 0, "cam/thermal": 0, "cam/gripper": 0}


def log(msg):
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


def send(topic, payload, retain=False):
    pub.publish(topic, json.dumps(payload, separators=(",", ":")), qos=0, retain=retain)
    if topic in count: count[topic] += 1


def b64(buf):
    return base64.b64encode(buf).decode("ascii")


def jpg(img):
    return b64(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_q])[1])


def usb_cam_loop(topic, dev, hz, name):
    """A USB webcam: forward its own MJPEG frames (no decode / re-encode) at up to hz; reopen after a failure."""
    period, cap, next_t = 1.0 / hz, None, 0.0
    while True:
        if cap is None:
            if os.path.exists(dev):
                cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                cap.set(cv2.CAP_PROP_FPS, 30); cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)       # hand out the camera's JPEG bytes as they are
                if cap.isOpened():
                    log(f"{name} camera open")
                else:
                    cap = None
            if cap is None:
                time.sleep(1.0); continue
        ok, f = cap.read()
        if not ok:
            log(f"{name} camera LOST, retrying"); cap.release(); cap = None; continue
        now = time.time()
        if now < next_t:
            continue                                        # keep the buffer fresh
        next_t = max(next_t + period, now - period / 2)
        if f.ndim == 3:                                     # the driver decoded it after all: encode
            data, h, w = jpg(f), f.shape[0], f.shape[1]
        else:
            data, h, w = b64(f.tobytes()), 480, 640
        send(topic, {"jpg": data, "w": w, "h": h, "ts": now})


def thermal_loop():
    while True:
        try:
            import board, busio, adafruit_mlx90640
            m = adafruit_mlx90640.MLX90640(busio.I2C(board.SCL, board.SDA, frequency=400000))
            m.refresh_rate = adafruit_mlx90640.RefreshRate.REFRESH_4_HZ
            log("thermal camera open")
        except Exception as e:                              # noqa: BLE001 (any I2C trouble: retry)
            log(f"thermal camera not available ({e}), retrying"); time.sleep(5); continue
        f, fails = [0.0] * 768, 0
        while fails < 20:
            try:
                m.getFrame(f)
            except (ValueError, RuntimeError, OSError):
                fails += 1; continue
            fails = 0
            t = np.array(f, np.float32)
            if 0 < float(np.median(t)) < 45:                # skip corrupt frames
                send("cam/thermal", {"c": [round(float(x), 1) for x in t], "ts": time.time()})
        log("thermal camera LOST, retrying")


def stats_loop():
    last = dict(count)
    while True:
        time.sleep(10)
        now = dict(count)
        log("rates /s: " + ", ".join(f"{k.split('/')[1]} {(now[k] - last[k]) / 10:.1f}" for k in now))
        last = now


# RealSense
import pyrealsense2 as rs
p = rs.pipeline(); cfg = rs.config()
cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, args.fps)
cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, args.fps)
prof = p.start(cfg)
scale = prof.get_device().first_depth_sensor().get_depth_scale() * 1000.0   # depth units -> mm
intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
align = rs.align(rs.stream.color)
info = {"overhead": {"fx": intr.fx, "fy": intr.fy, "cx": intr.ppx, "cy": intr.ppy, "w": 640, "h": 480},
        "depth": {"w": 320, "h": 240}}
log(f"RealSense open, depth scale {scale:.3f} mm/unit; publishing to {args.host}:{args.port}")

last_frame = [time.time()]


def watchdog():
    while True:
        time.sleep(0.2)
        if time.time() - last_frame[0] > WATCHDOG_S:
            print(f"watchdog: no RealSense frame for {WATCHDOG_S} s, exiting", file=sys.stderr, flush=True)
            os._exit(2)


threading.Thread(target=watchdog, daemon=True).start()
threading.Thread(target=stats_loop, daemon=True).start()
if not args.no_side:
    threading.Thread(target=usb_cam_loop, args=("cam/side", SIDE_CAM, args.side_hz, "table webcam"), daemon=True).start()
if not args.no_gripper:
    threading.Thread(target=usb_cam_loop, args=("cam/gripper", GRIPPER_CAM, args.gripper_hz, "gripper"), daemon=True).start()
if not args.no_thermal:
    threading.Thread(target=thermal_loop, daemon=True).start()

next_info = 0.0
try:
    while True:
        fs = align.process(p.wait_for_frames(timeout_ms=1000))   # raises if the camera stops -> exit
        now = time.time()
        last_frame[0] = now
        col = np.asanyarray(fs.get_color_frame().get_data())
        raw = np.asanyarray(fs.get_depth_frame().get_data())[::2, ::2]
        dep = raw if abs(scale - 1.0) < 1e-6 else np.clip(raw * scale, 0, 65535).astype(np.uint16)
        png = cv2.imencode(".png", dep, [cv2.IMWRITE_PNG_COMPRESSION, 1])[1]
        send("cam/overhead", {"jpg": jpg(col), "depth_png": b64(png), "w": 640, "h": 480, "ts": now})
        if now >= next_info:
            next_info = now + 1.0
            send("cam/info", dict(info, ts=now), retain=True)
finally:
    try:
        p.stop()
    except RuntimeError:
        pass
    pub.loop_stop(); pub.disconnect()
