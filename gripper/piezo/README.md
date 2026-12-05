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
`gripper/piezo {"level", "contact": bool, "touch": bool, "press": bool, "ts"}` every 50 ms, and **immediately** when one of them starts.
- `contact` = over `CONTACT_LEVEL` (1200) for 10 ms: the jaws just touched something. gripper.py stops closing on this for delicate things.
- `touch` = over `TOUCH_LEVEL` (2500) for 15 ms, `press` = for 60 ms. gripper.py lets go on `press` while armed.
- Each sample is the highest of 8 quick readings, so short contact spikes aren't missed.
- Measured in the pad: rest 30–460, short taps 2.5–5k, long presses 4–12k.

## Calibrate CONTACT_LEVEL (do this once on the arm)
Thonny prints `max 1s: ...` every second.
1. Open/close the gripper on air and move the arm → note the biggest number (noise).
2. Set `CONTACT_LEVEL` to ~1.5× that, but below `TOUCH_LEVEL`.
3. Close slowly on something soft → it should print `"contact": true` right when it touches.
