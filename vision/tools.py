"""C8: find tools on the overhead camera -> vision/tools payload (contract: common/topics.md).

mac mode (default, vision_node.py --tools mac): names + boxes from the Mac's detector (vision/detections); hsv mode:
one colour of tape per tool (fallback if the detector is down).

Used by vision_node.py, which owns the camera and publishes. Run that (see vision/README.md).
Payload: {"tools": [{"id", "x_mm", "y_mm", "z_mm", "yaw_deg", "conf"}], "ts"}
yaw_deg: tool long axis from +x, counter-clockwise, 0-180. z_mm: height of the tape above the mat.
Only blobs on the mat (+ MAT_MARGIN_MM) count; for each colour the biggest one is the tool.
"""
import time
import numpy as np, cv2

MIN_AREA_PX = 150
FULL_CONF_AREA_PX = 800          # blob this big or bigger -> conf 1.0
MAT_MARGIN_MM = 40               # report only tools whose centre is inside the marker rectangle (+ this margin)

# HSV ranges (OpenCV H 0-179). Tune with vision_node.py --show under the venue lighting.
COLOURS = {
    "screwdriver": [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],  # red
    "cutter":      [((100, 120, 60), (130, 255, 255))],                                   # blue
    "tool3":       [((40, 80, 60), (85, 255, 255))],                                      # green
}
KERNEL = np.ones((5, 5), np.uint8)


DET_MAX_AGE_S = 1.0              # mac mode: boxes that arrived longer ago than this count as none
BOX_PAD_PX = 4
SAT_MIN = 60                     # mac mode mask: coloured, or ...
GREY_DIFF = 35                   # ... this much brighter/darker than the white mat at the box border


class Detections:
    """Newest vision/detections message from the Mac's detector (mac/detector_node.py), with its arrival time."""
    def __init__(self, host, port=1883):
        import json, paho.mqtt.client as mqtt
        self.msg, self.at = None, 0.0
        def on_msg(c, u, m):
            try:
                self.msg, self.at = json.loads(m.payload), time.time()
            except ValueError:
                pass
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        c.on_connect = lambda cl, *a: cl.subscribe("vision/detections")
        c.on_message = on_msg
        c.connect(host, port, 10); c.loop_start()
        self.client = c

    def boxes(self):
        """The newest boxes, or None if none arrived in the last DET_MAX_AGE_S (time on this machine)."""
        if self.msg is None or time.time() - self.at > DET_MAX_AGE_S:
            return None
        return self.msg.get("boxes") or []


class ToolFinder:
    """hsv mode (detections=None): one colour of tape per tool. mac mode: names and boxes from vision/detections,
    the outline inside each box = what isn't white mat; the geometry after that is the same for both."""
    def __init__(self, cam, detections=None):
        self.cam = cam
        self.det = detections

    def _on_mat(self, cnt):
        m = cv2.moments(cnt)
        if m["m00"] == 0: return False
        x, y = self.cam.to_mat([[m["m10"] / m["m00"], m["m01"] / m["m00"]]])[0]
        return -MAT_MARGIN_MM <= x <= self.cam.W + MAT_MARGIN_MM and -MAT_MARGIN_MM <= y <= self.cam.Hm + MAT_MARGIN_MM

    def _measure(self, name, c, rect, shape, dep, conf, draw):
        """Contour (frame pixels) + its minAreaRect -> the vision/tools entry (mat mm, height, yaw)."""
        box = cv2.boxPoints(rect)
        blob = np.zeros(shape, np.uint8); cv2.drawContours(blob, [np.int32(c)], -1, 255, -1)
        d = dep[blob > 0]; d = d[d > 0]
        if d.size:                                          # project the raised top straight down (no parallax)
            mpts, h = self.cam.drop_to_mat(box[:, 0], box[:, 1], np.full(4, float(np.median(d))))
            height = max(0.0, float(np.mean(h)))
        else:                                               # no depth: assume it lies on the mat
            mpts, height = self.cam.to_mat(box), 0.0
        centre = mpts.mean(axis=0)
        e1, e2 = mpts[1] - mpts[0], mpts[2] - mpts[1]
        axis = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
        yaw = float(np.degrees(np.arctan2(axis[1], axis[0]))) % 180.0
        if draw is not None:
            cv2.drawContours(draw, [np.int32(box)], -1, (255, 255, 255), 2)
            u, v = rect[0]
            cv2.putText(draw, f"{name} {centre[0]:.0f},{centre[1]:.0f} {yaw:.0f}deg",
                        (int(u) + 8, int(v)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        return {"id": name, "x_mm": round(float(centre[0]), 1), "y_mm": round(float(centre[1]), 1),
                "z_mm": round(height, 1), "yaw_deg": round(yaw, 1), "conf": round(float(conf), 2)}

    def find(self, col, dep, draw=None):
        return self._find_mac(col, dep, draw) if self.det else self._find_hsv(col, dep, draw)

    def _find_mac(self, col, dep, draw):
        boxes = self.det.boxes()
        if boxes is None:                                   # detector silent: report nothing, never old boxes
            if draw is not None:
                cv2.putText(draw, "tools: no detections from the Mac", (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
            return {"tools": [], "ts": time.time()}
        H, W = col.shape[:2]
        out = []
        for b in boxes:
            try:
                x0 = max(0, int(b["x0"]) - BOX_PAD_PX); y0 = max(0, int(b["y0"]) - BOX_PAD_PX)
                x1 = min(W, int(np.ceil(b["x1"])) + BOX_PAD_PX); y1 = min(H, int(np.ceil(b["y1"])) + BOX_PAD_PX)
                name, conf = str(b["id"]), float(b.get("conf", 0))
            except (KeyError, TypeError, ValueError):
                continue
            if x1 - x0 < 3 or y1 - y0 < 3:
                continue
            roi = col[y0:y1, x0:x1]
            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            g = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY).astype(np.int16)
            bg = int(np.median(np.concatenate([g[0], g[-1], g[:, 0], g[:, -1]])))   # box border = mostly mat
            mask = ((hsv[..., 1] > SAT_MIN) | (np.abs(g - bg) > GREY_DIFF)).astype(np.uint8) * 255
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)   # CLOSE, not OPEN: the pencil is ~8 px wide
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            c = (max(cnts, key=cv2.contourArea) + np.int32([x0, y0])).astype(np.int32) if cnts else None
            rect = cv2.minAreaRect(c) if c is not None else None
            if rect is None or max(rect[1]) < 0.5 * np.hypot(x1 - x0, y1 - y0):
                # no usable outline: the box itself (centre; yaw 0 if wider than tall, else 90)
                c = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], np.float32).reshape(-1, 1, 2)
                rect = ((x0 + x1) / 2, (y0 + y1) / 2), (float(x1 - x0), float(y1 - y0)), 0.0
            if not self._on_mat(np.int32(c)):
                continue
            out.append(self._measure(name, c, rect, col.shape[:2], dep, conf, draw))
        return {"tools": out, "ts": time.time()}

    def _find_hsv(self, col, dep, draw):
        hsv = cv2.cvtColor(col, cv2.COLOR_BGR2HSV)
        out = []
        for name, ranges in COLOURS.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, lo, hi)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cnts = [c for c in cnts if self._on_mat(c)]     # table clutter, the arm, people off the mat
            if not cnts:
                continue
            c = max(cnts, key=cv2.contourArea)
            area = cv2.contourArea(c)
            if area < MIN_AREA_PX:
                continue
            out.append(self._measure(name, c, cv2.minAreaRect(c), mask.shape, dep, min(1.0, area / FULL_CONF_AREA_PX), draw))
        return {"tools": out, "ts": time.time()}


if __name__ == "__main__":
    raise SystemExit("tools.py is now part of vision_node.py (one process owns the RealSense):\n"
                     "    python vision_node.py --dry --no-hands      # tools only, print instead of publishing")
