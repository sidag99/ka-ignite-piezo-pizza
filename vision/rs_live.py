import pyrealsense2 as rs, numpy as np, cv2
p = rs.pipeline(); c = rs.config()
c.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 15)
c.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15)
p.start(c)
align = rs.align(rs.stream.color)
mouse = [320, 240]
def on_mouse(e, x, y, *_):
    if e == cv2.EVENT_MOUSEMOVE: mouse[0], mouse[1] = x % 640, y
cv2.namedWindow("realsense"); cv2.setMouseCallback("realsense", on_mouse)
try:
    while True:
        f = align.process(p.wait_for_frames(timeout_ms=1000))
        col = np.asanyarray(f.get_color_frame().get_data())
        dep = np.asanyarray(f.get_depth_frame().get_data())
        dvis = cv2.applyColorMap(cv2.convertScaleAbs(dep, alpha=0.03), cv2.COLORMAP_JET)
        x, y = mouse
        txt = f"{dep[y, x]} mm"
        for img in (col, dvis):
            cv2.circle(img, (x, y), 4, (255, 255, 255), -1)
            cv2.putText(img, txt, (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.imshow("realsense", np.hstack((col, dvis)))
        if cv2.waitKey(1) & 0xFF in (ord('q'), 27): break
finally:
    p.stop(); cv2.destroyAllWindows()
