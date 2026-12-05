"""A7: measure where the arm sits on the mat -> common/arm_base.json. Nothing here drives a motor.

1. Release the arm so it moves by hand (from rest):
       uv run --project norma-core/software/station/examples/elrobot-ik-api python arm/teach_pose.py release
2. Run this, then for each marker it asks for: hold the jaw tips (closed) on the marker's centre, touching
   the mat, and press Enter. Two markers are enough; three or more also show how good the fit is.
       uv run --project norma-core/software/station/examples/elrobot-ik-api python arm/measure_base.py 2 3 1
   Add --save to write common/arm_base.json (E's file: commit it as E).
3. Check: put the tip anywhere on the mat (e.g. a marker centre) and see where the arm thinks it is:
       uv run --project norma-core/software/station/examples/elrobot-ik-api python arm/measure_base.py --check
   Done when the tip on a marker reads within 10 mm of the marker's position.
4. Torque back on, holding where it is: teach_pose.py record <name>, or put it at rest and restart Station.

Step by step instead (one call per marker, e.g. when someone else holds the arm):
       ... measure_base.py --touch 2      # records the tip now as marker 2's centre (arm/base_points.json)
       ... measure_base.py --touch 3
       ... measure_base.py --fit --save   # fits all recorded touches; --clear starts over

Marker centres (mat mm) come from vision/marker_corners.json (C's RealSense calibration), else from the
tape measure: W = 554, H = 400.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import time
from pathlib import Path

from mat_frame import ARM_BASE_FILE, arm_to_mat, fit_base, load_arm_base

ARM_ID = "5B61034636"
POINTS_FILE = Path(__file__).with_name("base_points.json")  # working file for --touch, not committed
CORNERS_FILE = Path(__file__).resolve().parent.parent / "vision" / "marker_corners.json"


def marker_centres(w: float = 554.0, h: float = 400.0) -> dict[int, tuple[float, float]]:
    try:
        corners = json.loads(CORNERS_FILE.read_text())
        return {int(k): (sum(p[0] for p in v) / len(v), sum(p[1] for p in v) / len(v)) for k, v in corners.items()}
    except (OSError, ValueError, KeyError, TypeError, ZeroDivisionError):
        return {0: (0.0, 0.0), 1: (w, 0.0), 2: (w, h), 3: (0.0, h)}


async def tip_reader():
    """A function returning the tool point (x, y, z) in the arm frame, metres, read fresh from Station."""
    from elrobot_ik.config import Settings
    from elrobot_ik.kinematics.model import ElrobotModel
    from elrobot_ik.service import ArmService
    from elrobot_ik.station.client import StationClient

    settings = Settings()
    client = StationClient(settings.station_url)
    await client.start()
    if not await client.wait_frame(10):
        raise SystemExit("No motor state from Station.")
    model = await asyncio.to_thread(ElrobotModel)
    svc = ArmService.build(client, settings, model)

    async def read() -> tuple[float, float, float]:
        await asyncio.sleep(0.3)  # a fresh frame after the hand lets go
        bus = svc.resolve(ARM_ID)
        T = model.fk(svc._current_angles(bus))
        return float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
    return read, client


async def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("markers", nargs="*", type=int, help="marker IDs to touch, in order (at least 2)")
    ap.add_argument("--save", action="store_true", help="write common/arm_base.json")
    ap.add_argument("--check", action="store_true", help="print where the tip is on the mat, every second")
    ap.add_argument("--touch", type=int, metavar="ID", help="record the tip now as this marker's centre")
    ap.add_argument("--fit", action="store_true", help="fit the touches recorded with --touch")
    ap.add_argument("--clear", action="store_true", help="forget the touches recorded with --touch")
    args = ap.parse_args()
    centres = marker_centres()
    if args.clear:
        POINTS_FILE.unlink(missing_ok=True)
        print("touches cleared")
        return 0
    if args.fit:
        touches = json.loads(POINTS_FILE.read_text()) if POINTS_FILE.exists() else []
        if len(touches) < 2:
            print(f"{len(touches)} touch(es) recorded: need at least 2")
            return 1
        return report([t["marker"] for t in touches], [(centres[t["marker"]], tuple(t["arm_m"][:2])) for t in touches], args.save)
    if args.touch is not None and args.touch not in centres:
        ap.error(f"markers are {sorted(centres)}")
    if not args.check and args.touch is None and len(args.markers) < 2:
        ap.error("touch at least 2 markers, e.g. 2 3")
    if any(m not in centres for m in args.markers):
        ap.error(f"markers are {sorted(centres)}")

    read, client = await tip_reader()
    try:
        if args.touch is not None:
            x, y, z = await read()
            touches = json.loads(POINTS_FILE.read_text()) if POINTS_FILE.exists() else []
            touches.append({"marker": args.touch, "arm_m": [x, y, z], "at": time.strftime("%H:%M:%S")})
            POINTS_FILE.write_text(json.dumps(touches, indent=1) + "\n")
            print(f"marker {args.touch} {centres[args.touch]}: tip at arm ({x * 1000:.0f}, {y * 1000:.0f}, {z * 1000:.0f}) mm"
                  + ("  <- z over 15 mm: is the tip on the mat?" if z > 0.015 else "") + f"  [{len(touches)} recorded]")
            return 0
        if args.check:
            base = load_arm_base()
            if base is None:
                print("common/arm_base.json isn't measured yet.")
                return 1
            print("Ctrl-C to end. Tip on the mat (mm); nearest marker and distance:")
            while True:
                x, y, z = arm_to_mat(*(await read()), base)
                k, (mx, my) = min(centres.items(), key=lambda kv: (kv[1][0] - x) ** 2 + (kv[1][1] - y) ** 2)
                print(f"  ({x:6.0f}, {y:6.0f}, z {z:4.0f})   marker {k} is {((mx - x) ** 2 + (my - y) ** 2) ** 0.5:4.0f} mm away")
                await asyncio.sleep(0.7)

        pairs = []
        for m in args.markers:
            await asyncio.to_thread(input, f"Tip on the centre of marker {m} {centres[m]}, then Enter: ")
            x, y, z = await read()
            print(f"  arm frame: ({x * 1000:.0f}, {y * 1000:.0f}, {z * 1000:.0f}) mm" +
                  ("   (tip is not on the mat? z > 15 mm)" if z > 0.015 else ""))
            pairs.append((centres[m], (x, y)))
        return report(args.markers, pairs, args.save)
    finally:
        await client.stop()


def report(markers: list[int], pairs, save: bool) -> int:
    if True:
        base, residuals = fit_base(pairs)
        print(f"\narm base on the mat: x {base['x_mm']:.1f} mm, y {base['y_mm']:.1f} mm, facing {base['yaw_deg']:.1f} deg")
        print("fit error per marker (mm):", ", ".join(f"{m}: {r:.1f}" for m, r in zip(markers, residuals)),
              "" if len(pairs) > 2 else "(2 markers always fit exactly: touch a 3rd to check)")
        if max(residuals) > 15:
            print("Over 15 mm: a marker was touched off-centre, or the tip wasn't on the mat. Measure again.")
        if save:
            ARM_BASE_FILE.write_text(json.dumps({
                "_note": json.loads(ARM_BASE_FILE.read_text()).get("_note", "") if ARM_BASE_FILE.exists() else "",
                "x_mm": round(base["x_mm"], 1), "y_mm": round(base["y_mm"], 1), "yaw_deg": round(base["yaw_deg"], 2),
                "_measured": f"{time.strftime('%a %d %b %H:%M')}: jaw tips on markers {markers}, "
                             f"fit error max {max(residuals):.1f} mm (arm/measure_base.py)",
            }, indent=2) + "\n")
            print(f"saved {ARM_BASE_FILE}. Restart the arm node and vision_node.py to use it.")
        return 0


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(main()))
    except KeyboardInterrupt:
        pass
