# Gripper code (B6–B8)

## 1. Test on your own laptop (no arm)
```
python gripper.py --sim --no-mqtt
```
Type then Enter: `c` close on the cutter → `r` arm the release → `m` arm moves (must NOT let go) → `p` someone pulls (must let go).
Piezo: `c` → `r` → wait 1 s → `k` (fake piezo press, must let go).

## 2. Run for real on Siddharth's Mac (next to Station)
```
pip install paho-mqtt
python gripper.py --norma-core ~/path/to/norma-core --servo-id <ID from A>
```
- Several buses (main arm + leader arm)? It prints their serials → add `--bus <serial>`.
- First: `o` and `c`. If "open" closes the jaws, set `"open_is_max": false` in limits.json.

## 3. Tune (limits.json)
- `limit_pct` per tool (load in %): too loose → higher, squeezes too hard → lower. E can also send `limit_pct` in `gripper/cmd`.
- `tug_delta_pct`: lets go while the arm just moves → higher. Doesn't let go on a pull → lower.
- `piezo_grace_s` (0.5): piezo presses right after arming are ignored (the arm's stop jerk). `piezo_enabled: false` turns the piezo off.
- Use `-v` to watch the load numbers live while you test.

## Piezo pad (optional)
The piezo Pico (`gripper/piezo/main.py`) publishes `gripper/piezo {level, touch, press, ts}`.
gripper.py listens to it, but **only while armed** (`release_on_tug`): a `press` opens the jaws, same as a pull.
Piezo Pico off or missing → nothing changes, the servo-load pull still works.

## To check
- Messages match `common/topics.md`: `gripper/state {pos_pct, load_pct, holding, tug, ts}`, `gripper/cmd {action, limit_pct}`. `gripper/piezo` still needs adding to topics.md.
- Does A's arm code also write the gripper servo? Only one program should move it.

Credits: Station access based on NormaCore's station_py examples.
