# B — Gripper

Runs on the Pi (gripper board and BNO055 on its own I2C bus 3), or on the Mac through Station if the gripper servo is on the arm chain. CAD in cad/, grip-to-load-limit, tug detection, gripper/state at 20 Hz, per-tool limits in limits.json.

Tasks: B1–B7 in the build plan. Code against `common/topics.md`; test alone with `common/fake_bus.py`.
