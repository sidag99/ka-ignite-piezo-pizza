"""C7: pixel -> mat mm calibration from the 4 ArUco markers. Usage: python calibrate.py <W_mm> <H_mm>
W = marker 0 -> 1 centre-to-centre, H = marker 0 -> 3 centre-to-centre. Writes calib.json, then click to test."""
import json, sys, numpy as np, cv2, pyrealsense2 as rs
W, H = float(sys.argv[1]), float(sys.argv[2])
MAT = {0: (0, 0), 1: (W, 0), 2: (W, H), 3: (0, H)}
det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
p = rs.pipeline(); c = rs.config()
c.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15)
p.start(c)
for _ in range(30): p.wait_for_frames()
Hm = None
try:
    while Hm is None:
        img = np.asanyarray(p.wait_for_frames().get_color_frame().get_data())
        corners, ids, _ = det.detectMarkers(img)
        found = {} if ids is None else {int(i): cs[0].mean(axis=0) for i, cs in zip(ids.flatten(), corners)}
        print("markers seen:", sorted(found))
        if all(k in found for k in MAT):
            src = np.float32([found[k] for k in range(4)])
            dst = np.float32([MAT[k] for k in range(4)])
            Hm, _ = cv2.findHomography(src, dst)
    json.dump({"H": Hm.tolist(), "W_mm": W, "H_mm": H, "res": [640, 480],
               "frame": "origin=marker0 centre, x->marker1, y->marker3, mm"},
              open("calib.json", "w"), indent=2)
    print("saved calib.json")
    pt = [None]
    def click(e, x, y, *_):
        if e == cv2.EVENT_LBUTTONDOWN:
            mm = cv2.perspectiveTransform(np.float32([[[x, y]]]), Hm)[0, 0]
            pt[0] = (x, y, mm); print(f"pixel ({x},{y}) -> mat ({mm[0]:.1f}, {mm[1]:.1f}) mm")
    cv2.namedWindow("calib"); cv2.setMouseCallback("calib", click)
    while True:
        img = np.asanyarray(p.wait_for_frames().get_color_frame().get_data())
        if pt[0]:
            x, y, mm = pt[0]
            cv2.circle(img, (x, y), 4, (0, 0, 255), -1)
            cv2.putText(img, f"{mm[0]:.0f},{mm[1]:.0f} mm", (x + 6, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        cv2.imshow("calib", img)
        if cv2.waitKey(1) & 0xFF in (ord('q'), 27): break
finally:
    p.stop(); cv2.destroyAllWindows()
