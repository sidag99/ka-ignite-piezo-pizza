"""Each tool's length on the mat (mm) from the teach session's photos -> refs/overhead/sizes.json, which
detector_node.py uses to tell look-alikes apart (the namer's score drops for a box whose length is far off).

For every reference crop refs/overhead/<id>/<stamp>_t<i>.jpg with its whole frame out/teach_frames/<id>/ (same file
name; teach_session.py saves both): find the crop in the frame, measure the object's long side through the overhead
calibration, take the median per tool.

    cd vision/mac && .venv/bin/python ref_sizes.py
"""
import json
from pathlib import Path

import cv2
import numpy as np

import detector_node as D

HERE = Path(__file__).resolve().parent


def main() -> None:
    H = np.array(json.loads(D.CALIB.read_text())["H"], dtype=float)
    sizes = {}
    for d in sorted((D.REFS / "overhead").iterdir()):
        if not d.is_dir() or d.name == D.EMPTY:
            continue
        lengths = []
        for p in sorted(d.glob("*_t*.jpg")):
            frame = cv2.imread(str(HERE / "out" / "teach_frames" / d.name / p.name))
            ref = cv2.imread(str(p))
            if frame is None or ref is None:
                continue
            r = cv2.matchTemplate(frame, ref, cv2.TM_SQDIFF)
            _, _, (x, y), _ = cv2.minMaxLoc(r)
            L = D.length_mm(frame, (x, y, x + ref.shape[1], y + ref.shape[0]), H)
            if L:
                lengths.append(L)
        if lengths:
            sizes[d.name] = round(float(np.median(lengths)), 1)
            print(f"{d.name:12s} {sizes[d.name]:6.1f} mm  (from {len(lengths)}: {min(lengths):.0f}-{max(lengths):.0f})")
    D.SIZES.write_text(json.dumps(sizes, indent=2) + "\n")
    print("wrote", D.SIZES.relative_to(HERE))


if __name__ == "__main__":
    main()
