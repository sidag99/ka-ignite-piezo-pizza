"""C8: find tools by colour tape on the overhead camera -> vision/tools payload (contract: common/topics.md).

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


class ToolFinder:
    def __init__(self, cam):
        self.cam = cam

    def _on_mat(self, cnt):
        m = cv2.moments(cnt)
        if m["m00"] == 0: return False
        x, y = self.cam.to_mat([[m["m10"] / m["m00"], m["m01"] / m["m00"]]])[0]
        return -MAT_MARGIN_MM <= x <= self.cam.W + MAT_MARGIN_MM and -MAT_MARGIN_MM <= y <= self.cam.Hm + MAT_MARGIN_MM

    def find(self, col, dep, draw=None):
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
            rect = cv2.minAreaRect(c)
            box = cv2.boxPoints(rect)
            blob = np.zeros(mask.shape, np.uint8); cv2.drawContours(blob, [c], -1, 255, -1)
            d = dep[blob > 0]; d = d[d > 0]
            if d.size:                                      # project the raised tape straight down (no parallax)
                mpts, h = self.cam.drop_to_mat(box[:, 0], box[:, 1], np.full(4, float(np.median(d))))
                height = max(0.0, float(np.mean(h)))
            else:                                           # no depth: assume it lies on the mat
                mpts, height = self.cam.to_mat(box), 0.0
            centre = mpts.mean(axis=0)
            e1, e2 = mpts[1] - mpts[0], mpts[2] - mpts[1]
            axis = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
            yaw = float(np.degrees(np.arctan2(axis[1], axis[0]))) % 180.0
            out.append({"id": name, "x_mm": round(float(centre[0]), 1), "y_mm": round(float(centre[1]), 1),
                        "z_mm": round(height, 1), "yaw_deg": round(yaw, 1),
                        "conf": round(min(1.0, area / FULL_CONF_AREA_PX), 2)})
            if draw is not None:
                cv2.drawContours(draw, [np.int32(box)], -1, (255, 255, 255), 2)
                u, v = rect[0]
                cv2.putText(draw, f"{name} {centre[0]:.0f},{centre[1]:.0f} {yaw:.0f}deg",
                            (int(u) + 8, int(v)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        return {"tools": out, "ts": time.time()}


if __name__ == "__main__":
    raise SystemExit("tools.py is now part of vision_node.py (one process owns the RealSense):\n"
                     "    python vision_node.py --dry --no-hands      # tools only, print instead of publishing")
