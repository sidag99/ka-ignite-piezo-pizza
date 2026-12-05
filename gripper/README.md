# B — Gripper

Runs on the Pi (gripper board and BNO055 on its own I2C bus 3), or on the Mac through Station if the gripper servo is on the arm chain. CAD in cad/, grip-to-load-limit, tug detection, gripper/state at 20 Hz, per-tool limits in limits.json.

Tasks: B1–B7 in the build plan. Code against `common/topics.md`; test alone with `common/fake_bus.py`.

## CAD – clip-on gripper pads v5 (`cad/`)

| File | What it is |
|---|---|
| `pad_v5_fixed_paddle_with_piezo.stl` | Pad for the **fixed** paddle. Ridged face; pocket for the 20 mm DFR0052 piezo disc on a hinged 1.2 mm flap (slip detection); cable channel out the top; scoop nail at the tip. |
| `pad_v5_sliding_paddle.stl` | Pad for the **sliding** paddle. Vertical V-groove from 5 mm up (flat tip, no gap for wires), hot-glue pockets, scoop nail. |
| `pads_v5_both_CoreOneL_PETG_0.2mm_45min.bgcode` | Both pads on one plate, sliced for the Prusa Core One L (0.4 mm nozzle, 0.2 mm, PETG, 45 min, 13.5 g). Print file only: open it on the printer or in PrusaSlicer. |

Print PETG (or PLA), standing on the tip, no supports. Pads touch at 11.2 mm stock opening: never command the gripper below ~0.21 (open max 0.95). v5 nail moves the tool point 1 mm lower.
Pads are shaped around the stock ElRobot gripper jaw geometry from the NormaCore ElRobot repository (credit).
