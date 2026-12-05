# Stop box (E5) – team notes

Status: working. Code: `main.py` (save it on the Pico as main.py and fill in WIFI_PASS there; never commit the password).
Status details: Buttons, OLED screen, Wi-Fi and broker tested. Runs on its own from USB power (`main.py` on the Pico).

## Network
- Wi-Fi: `Piezo` (not "piezo-pizza")
- **Broker (Mosquitto) on Siddharth's Mac: 192.168.10.27** (not .10 as in the docs). Reserve it in the router (192.168.10.1 → Devices → edit) and turn off "Private Wi-Fi address" on the Mac, or it can change.
- Stop box (Pico 2 W): 192.168.10.76

## Buttons (each pin → button → GND, internal pull-up)
| Button | Pico pin | Sends |
|---|---|---|
| STOP | GP15 | `safety/estop {"pressed": true, "ts"}` (stays until RESUME) |
| RESUME | GP14 | `safety/estop {"pressed": false, "ts"}` |
| SELECT | GP13 | nothing, screen only: SCREWDRIVER → CUTTER → TOOL 3 → TIDY → DANCE |
| GO | GP12 | `voice/intent {"intent": "fetch"/"tidy"/"dance", "tool": ...}`, ignored while STOP |
| HOME | GP11 | `voice/intent {"intent": "home", "tool": null}` |

`safety/estop` is sent 5x per second all the time (heartbeat), so the safety code can STOP if the box goes silent for 0.5 s.

## Screen
Joy-IT SBC-OLED01 V2 (SSD1306, 0x3C): SDA GP4, SCL GP5, VCC 3V3(OUT), GND. Shows RUN/STOP, the selected item, and a status line.

## For E's code (safety + orchestrator)
- Handle the new intents `dance` and `home`.
- Check the payload format against `common/topics.md` (estop now matches it: `{"pressed": bool, "ts"}`). ts comes from NTP if the router has internet; the supervisor should judge age by receive time, not ts..

## Check it arrives (on the Mac)
`mosquitto_sub -h localhost -t '#' -v` → press STOP / GO and watch.
