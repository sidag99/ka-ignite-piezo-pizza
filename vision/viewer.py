"""Live view for the VNC desktop: shows the picture the running vision node writes (--view), ~15 times a second.

    python viewer.py [/dev/shm/vision_view.jpg]        q or Esc closes the window (the node keeps running)
Opens no camera itself: the vision node owns them. Shows STALE when the picture is older than 1 s
(node stopped, restarting, or started without --view).
"""
import os, sys, time
import numpy as np, cv2

PATH = sys.argv[1] if len(sys.argv) > 1 else "/dev/shm/vision_view.jpg"
cv2.namedWindow("vision live", cv2.WINDOW_NORMAL)
cv2.resizeWindow("vision live", 960, 720)
img = None
while True:
    try:
        age = time.time() - os.path.getmtime(PATH)
        new = cv2.imread(PATH)
        if new is not None: img = new
    except OSError:
        age = None
    show = img.copy() if img is not None else np.full((720, 960, 3), 30, np.uint8)
    if age is None or age > 1.0:
        txt = "STALE: vision node not writing" + ("" if age is None else f" ({age:.0f} s old)")
        cv2.putText(show, txt, (20, show.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.imshow("vision live", show)
    if cv2.waitKey(66) & 0xFF in (ord('q'), 27): break
    if cv2.getWindowProperty("vision live", cv2.WND_PROP_VISIBLE) < 1: break
cv2.destroyAllWindows()
