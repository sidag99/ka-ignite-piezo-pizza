# Message contract

Copied from the build plan's Interfaces section. Change a topic only after telling the team; the owner of E updates this file and the plan together.

**Transport:** MQTT. Broker = Mosquitto on the Mac, port 1883 (WebSocket 9001 for the dashboard). Fixed IPs ending .10 the Mac (arm, broker, supervisor, orchestrator), .11 the Pi (vision, gripper, status screen), .12 D's laptop (voice), .13 stop box. Every message is JSON with `ts` (Unix seconds, float).

| Topic | Publisher | Rate | Payload |
|---|---|---|---|
| `voice/intent` | D | on event | `{"intent": "fetch"/"tidy"/"stop"/"resume"/"home"/"dance", "tool": "screwdriver"/"cutter"/"tool3"/null, "text": "heard words", "ts"}` |
| `vision/tools` | C | 5 Hz | `{"tools": [{"id", "x_mm", "y_mm", "z_mm", "yaw_deg", "conf"}], "ts"}`, only tools on the mat, not in holders |
| `vision/hand` | C | 10 Hz | `{"present": bool, "zone": "work"/"handover"/null, "dist_mm": number/null, "source": "depth"/"thermal"/"both", "ts"}` |
| `gripper/state` | B | 20 Hz | `{"pos_pct", "load_pct", "holding": bool, "tug": bool, "ts"}` |
| `gripper/cmd` | E | on event | `{"action": "open"/"close_gentle"/"release_on_tug", "limit_pct": number}` |
| `arm/cmd` | E | on event | `{"action": "home"/"pick_from_holder"/"go_handover"/"pick_at"/"place_in_holder", "tool", "x_mm", "y_mm", "z_mm", "yaw_deg", "speed": "slow"/"normal"}` |
| `arm/status` | A | 10 Hz + on done | `{"busy": bool, "action", "result": "ok"/"fail"/null, "ts"}` |
| `safety/estop` | E (stop box) | 10 Hz | `{"pressed": bool, "ts"}`; the heartbeat itself matters |
| `safety/state` | E (supervisor) | 10 Hz | `{"state": "RUN"/"SLOW"/"STOP", "reason": "hand_in_work_zone"/"estop"/"heartbeat_lost"/null, "ts"}` |
| `ui/say` | E | on event | `{"text": "Here's the screwdriver"}`; D speaks and shows it |

## Fail-safe rules

- **A:** the arm moves only while the latest `safety/state` is RUN or SLOW and younger than 300 ms; otherwise it holds still. SLOW = at most 30% speed.
- **E:** the supervisor sends STOP when `safety/estop` is pressed or older than 500 ms, when `vision/hand` reports a hand in the work zone during any move other than the hand-over, or when `vision/hand` is older than 500 ms.
- **B:** the gripper opens on a tug only after `gripper/cmd` `release_on_tug`; otherwise it never opens on its own.

## Mat frame (A, B, C)

Four ArUco markers (DICT_4X4_50, IDs 0–3, 50 mm) at the mat corners. Origin = centre of marker 0; x towards marker 1, y towards marker 3, z up; millimetres. `yaw_deg` = angle of the tool's long axis from +x, counter-clockwise, 0–180.

## Tools

| ID | Tool | Handle tape |
|---|---|---|
| `screwdriver` | Precision screwdriver | red |
| `cutter` | KNIPEX flush cutter | blue |
| `tool3` | Needle-nose pliers if the arm can carry them, else a second screwdriver | green |
