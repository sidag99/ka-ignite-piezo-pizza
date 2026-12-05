"""Try Grounding DINO (open-vocabulary detection) on still pictures: does it find our tools without tape?
    vision/mac/.venv/bin/python vision/mac/detect_test.py vision/images/table_cam.png [more.jpg ...]
Writes <name>_det.jpg next to the scratch copy with the boxes drawn, and prints every box."""
from __future__ import annotations

import sys
import time
from pathlib import Path

import cv2
import torch
from PIL import Image
from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor

MODEL = "IDEA-Research/grounding-dino-tiny"
PROMPT = "a screwdriver. pliers. a wire cutter. a wrench. scissors."
BOX_T, TEXT_T = 0.30, 0.25


def load():
    dev = "mps" if torch.backends.mps.is_available() else "cpu"
    proc = AutoProcessor.from_pretrained(MODEL)
    model = AutoModelForZeroShotObjectDetection.from_pretrained(MODEL).to(dev).eval()
    return proc, model, dev


@torch.no_grad()
def detect(proc, model, dev, img: Image.Image, prompt: str = PROMPT):
    inp = proc(images=img, text=prompt, return_tensors="pt").to(dev)
    out = model(**inp)
    r = proc.post_process_grounded_object_detection(
        out, inp.input_ids, threshold=BOX_T, text_threshold=TEXT_T, target_sizes=[img.size[::-1]])[0]
    labels = r.get("text_labels", r.get("labels"))
    return [(str(l), float(s), [float(v) for v in b]) for l, s, b in zip(labels, r["scores"], r["boxes"])]


def main() -> None:
    proc, model, dev = load()
    out_dir = Path(sys.argv[0]).resolve().parent / "out"
    out_dir.mkdir(exist_ok=True)
    for p in sys.argv[1:]:
        img = Image.open(p).convert("RGB")
        detect(proc, model, dev, img)  # warm-up
        t = time.time()
        dets = detect(proc, model, dev, img)
        ms = (time.time() - t) * 1000
        print(f"{p}: {len(dets)} boxes in {ms:.0f} ms")
        bgr = cv2.cvtColor(__import__("numpy").array(img), cv2.COLOR_RGB2BGR)
        for label, score, (x0, y0, x1, y1) in dets:
            print(f"   {label:12s} {score:.2f}  ({x0:.0f},{y0:.0f})-({x1:.0f},{y1:.0f})")
            cv2.rectangle(bgr, (int(x0), int(y0)), (int(x1), int(y1)), (0, 255, 0), 2)
            cv2.putText(bgr, f"{label} {score:.2f}", (int(x0), max(12, int(y0) - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        cv2.imwrite(str(out_dir / (Path(p).stem + "_det.jpg")), bgr)


if __name__ == "__main__":
    main()
