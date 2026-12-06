# Gripper code (B6–B8)

## 1. Test on your own laptop (no arm)
```
python gripper.py --sim --no-mqtt
```
Type then Enter: `c` close on the cutter → `r` arm the release → `m` arm moves (must NOT let go) → `p` someone pulls (must let go).
Piezo: `c` → `r` → wait 1 s → `k` (fake piezo press, must let go).
Delicate: `python gripper.py --sim --soft --no-mqtt`, then `t delicate`, `c`. Watch `squash` (how far the jaws sank into the soft thing). Add `--no-sim-piezo` to see it without the piezo.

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
- Tool `delicate` (`stop_on_contact: true`): closes slowly (`close_step` 0.008), stops as soon as the piezo says `contact`, squeezes only `hold_squeeze` 0.005 more, and `limit_pct` 8 as backup. Copy it for other soft things (foam, fruit, thin plastic).
- Delicate thing slips out → raise its `hold_squeeze` a little (0.005 → 0.01). Gets dented → lower it, or lower `close_step`.
- `piezo_latency_s` (0.06): on contact the jaws go back to where they were that long ago (Wi-Fi delay).
- `piezo_grace_s` (0.5): piezo presses right after arming are ignored (the arm's stop jerk). `piezo_enabled: false` turns the piezo off.
- Use `-v` to watch the load numbers live while you test.

## With the arm (how it runs for the demo)
The **arm** (`arm/arm_node.py`) opens and closes the jaws during `pick_at`; this node does not close them.
- After the arm grips, `gripper/state` says `holding: true` (jaws still and partly closed).
- At the hand-over the orchestrator sends `release_on_tug` → this node lets go on a pull or a piezo `press` → `holding: false`.
- Delicate tools: the **arm** stops closing on piezo `contact`. Which tools: `"stop_on_contact": true` in `limits.json` (now `pencil`, `lip_balm`, `delicate`); the arm reads this file at start. Or send `pick_at` with `"delicate": true`.
- `closed_empty_pos` 0.80 = the arm's `GRIP_EMPTY_BELOW` (0.20 open): the padded jaws meet at ~0.83.
- Sim: `a` = the arm closes the jaws, then `r`, then `p` or `k`.

Run on the Mac next to Station, with the arm node:
```
python gripper/gripper.py --norma-core ~/path/to/norma-core --mqtt-host 192.168.10.27
```

## Piezo pad (optional)
The piezo Pico (`gripper/piezo/main.py`) publishes `gripper/piezo {level, contact, touch, press, ts}`.
gripper.py uses it at two moments only:
- **closing a delicate tool**: `contact` = stop right there and hold (no squashing).
- **armed** (`release_on_tug`): `press` = let go, same as a pull.

Ignored at all other times (arm moving shakes the pad). Piezo Pico off or missing → normal tools work as before; delicate tools only have their low load limit (8 %), which squashes more (sim: ~4× more).
Send `gripper/cmd {"action": "close_gentle", "tool": "delicate"}` to use it.

## To check
- Messages match `common/topics.md`: `gripper/state {pos_pct, load_pct, holding, tug, ts}`, `gripper/cmd {action, limit_pct}`. `gripper/piezo` still needs adding to topics.md.
- Does A's arm code also write the gripper servo? Only one program should move it.

Credits: Station access based on NormaCore's station_py examples.
