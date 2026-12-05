# Gripper node (B6–B8): gripper.py

**Status (Sat 5 Dec):** written and tested in `--sim` (fake servo): closes gently, holds, ignores arm movement, lets go on a pull. **Not yet run on the real arm.** Servo 8, open stops at 95 % (end stop), never sends torque or mirroring-stop commands.

## 1. Test on your own laptop (no arm)
```
python gripper.py --sim --no-mqtt
```
Type then Enter: `c` close on the cutter → `r` arm the release → `m` arm moves (must NOT let go) → `p` someone pulls (must let go).

## 2. Run for real on the Mac (next to Station)
```
uvx --with paho-mqtt python gripper/gripper.py --norma-core ~/path/to/norma-core --mqtt-host localhost -v
```
Servo ID 8 is the default (limits.json). Then start the orchestrator **without** `--no-gripper`.
- Several buses (main arm + leader arm)? It prints their serials → add `--bus <serial>`.
- First: `o` and `c`. If "open" closes the jaws, set `"open_is_max": false` in limits.json.

## 3. Tune (limits.json)
- `limit_pct` per tool (load in %): too loose → higher, squeezes too hard → lower. E can also send `limit_pct` in `gripper/cmd`.
- `tug_delta_pct`: lets go while the arm just moves → higher. Doesn't let go on a pull → lower.
- Use `-v` to watch the load numbers live while you test.

## To check
- Messages match `common/topics.md`: `gripper/state {pos_pct, load_pct, holding, tug, ts}`, `gripper/cmd {action, limit_pct}`.
- **A: does arm_node / the IK API also write servo 8?** Only one program may move the gripper. If arm_node does, either it stops touching servo 8 or this code moves into arm_node.

Credits: Station access based on NormaCore's station_py examples.
