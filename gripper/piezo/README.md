# Piezo pad sensor (second Pico 2 W)

DFRobot Piezo Disk Vibration Sensor V2, glued in the v5 fixed pad (brass towards the grip face, hot glue on the rim only).

## Wiring
| Sensor wire | Pico pin |
|---|---|
| green (signal) | GP26 / ADC0 |
| red (+) | 3V3 OUT |
| black (−) | GND |

## Run
1. MicroPython for Pico 2 W, Thonny → Tools → Manage packages → `umqtt.simple`.
2. Put the Wi-Fi password in `WIFI_PASS` (only on the Pico, never in the repo).
3. Save as `main.py` on the Pico. It starts by itself.

## Message
`gripper/piezo {"level", "touch": bool, "press": bool, "ts"}` every 50 ms.
- `touch` = level over `TOUCH_LEVEL` (2500) for 15 ms, `press` = for 60 ms.
- Measured in the pad: rest 30–460, short taps 2.5–5k, long presses 4–12k.
- `gripper.py` uses `press` only while armed (`release_on_tug`) to let go.
