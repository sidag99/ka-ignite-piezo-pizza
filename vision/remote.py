"""Remote cameras: stand-ins for the Pi's cameras, fed by cam_server.py over MQTT (see mac/ALL_ON_MAC.md).

vision_node.py --remote uses these, so the hand and tool code runs on the Mac unchanged:
    RemoteOverhead  for mat.Overhead    (cam/overhead: colour JPEG + depth PNG, cam/info: intrinsics)
    RemoteCap       for the webcam's cv2.VideoCapture inside hands.SideCam   (cam/side)
    RemoteThermal   for hands.Thermal   (cam/thermal)
Fail-safe: frames count by their ARRIVAL here (the Pi's and the Mac's clocks aren't synced). A frame that comes
in more than LATE_S behind the quickest one seen so far (network backlog) is dropped, as if it never came.
No new frame -> the same errors as the local cameras -> vision_node exits -> no vision/hand -> supervisor STOP.
"""
import base64, json, os, threading, time
import numpy as np, cv2
import paho.mqtt.client as mqtt
from mat import Overhead, HERE
from hands import Thermal

LATE_S = 0.4
TOPICS = ["cam/overhead", "cam/side", "cam/thermal", "cam/info"]


def _img(b64, flags=cv2.IMREAD_COLOR):
    return cv2.imdecode(np.frombuffer(base64.b64decode(b64), np.uint8), flags)


class Feed:
    """Keeps the newest message per cam/* topic; wait() hands out each new one once."""
    def __init__(self, host, port=1883):
        self.cv = threading.Condition()
        self.latest, self.seq, self.min_lag = {}, 0, {}
        self.dropped_late = 0
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        c.on_connect = lambda cl, *a: cl.subscribe([(t, 0) for t in TOPICS])
        c.on_message = self._on
        c.connect(host, port, 10)
        c.loop_start()
        self.client = c

    def _on(self, c, u, m):
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        now = time.time()
        if m.topic != "cam/info" and isinstance(d.get("ts"), (int, float)):
            lag = now - d["ts"]                             # clock offset + network delay
            lo = min(self.min_lag.get(m.topic, lag), lag)
            self.min_lag[m.topic] = lo
            if lag - lo > LATE_S:
                self.dropped_late += 1
                return
        with self.cv:
            self.seq += 1
            self.latest[m.topic] = (d, now, self.seq)
            self.cv.notify_all()

    def wait(self, topic, after_seq, timeout):
        """The newest message on topic newer than after_seq -> (payload, arrival time, seq); None after timeout."""
        end = time.time() + timeout
        with self.cv:
            while True:
                v = self.latest.get(topic)
                if v and v[2] > after_seq:
                    return v
                left = end - time.time()
                if left <= 0:
                    return None
                self.cv.wait(left)


class RemoteOverhead(Overhead):
    def __init__(self, feed, calib_path=os.path.join(HERE, "calib.json")):
        calib = json.load(open(calib_path))
        self.H = np.array(calib["H"], dtype=np.float64)
        self.W, self.Hm = calib["W_mm"], calib["H_mm"]
        self.feed, self._seq = feed, 0
        info = feed.wait("cam/info", 0, 15)
        if info is None:
            raise RuntimeError("no cam/info from the Pi: is cam_server.py running?")
        o = info[0]["overhead"]
        self.cx, self.cy, self.fx, self.fy = o["cx"], o["cy"], o["fx"], o["fy"]
        self._init_geometry()

    def frames(self):
        v = self.feed.wait("cam/overhead", self._seq, 1.0)
        if v is None:
            raise RuntimeError("overhead camera stopped (no cam/overhead for 1 s)")
        d, at, self._seq = v
        col = _img(d["jpg"])
        dep = _img(d["depth_png"], cv2.IMREAD_UNCHANGED)
        dep = cv2.resize(dep, (col.shape[1], col.shape[0]), interpolation=cv2.INTER_NEAREST).astype(np.float32)
        self.frame_ts = d["ts"]
        return col, dep

    def stop(self):
        pass


class RemoteCap:
    """What hands.SideCam needs from cv2.VideoCapture: read() -> (ok, BGR frame)."""
    def __init__(self, feed, topic="cam/side"):
        self.feed, self.topic, self._seq = feed, topic, 0

    def isOpened(self):
        return True

    def read(self):
        v = self.feed.wait(self.topic, self._seq, 0.3)
        if v is None:
            return False, None
        d, _, self._seq = v
        img = _img(d["jpg"])
        return img is not None, img

    def set(self, *a):
        return True


class RemoteThermal(Thermal):
    def __init__(self, feed):
        threading.Thread.__init__(self, daemon=True)
        self.A = np.array(json.load(open(os.path.join(HERE, "calib_thermal.json")))["A"])
        self.feed, self._seq = feed, 0
        self.frame, self.at = None, 0.0
        self.start()
        for _ in range(50):
            if self.frame is not None: break
            time.sleep(0.1)
        if self.frame is None:
            raise RuntimeError("thermal camera gives no frames (no cam/thermal)")

    def run(self):
        while True:
            v = self.feed.wait("cam/thermal", self._seq, 2.0)
            if v is None:
                continue
            d, at, self._seq = v
            t = np.array(d["c"], np.float32).reshape(24, 32)
            if 0 < np.median(t) < 45:
                self.frame, self.at = t, at
