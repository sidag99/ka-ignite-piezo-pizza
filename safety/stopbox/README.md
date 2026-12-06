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
| SELECT | GP13 | nothing, screen only: SCREWDRIVER → CUTTER → PENCIL → LIP BALM → FORCEPS → CLAY BALL → TIDY → DANCE → UPRIGHT → OPEN JAW → CLOSE JAW → SPIN WRIST (the last four are for trying the arm; HOME brings it back) |
| GO | GP10 (was GP12: faulty, moved Sat 5 Dec) | `voice/intent {"intent": "fetch"/"tidy"/"dance", "tool": ...}`, ignored while STOP |
| HOME | GP11 | `voice/intent {"intent": "home", "tool": null}` |

`safety/estop` is sent 10x per second all the time (heartbeat), so the safety code can STOP if the box goes silent for 0.5 s. (Was 5x: on Sat 5 Dec that gave a >0.5 s gap about every 30 s. Wi-Fi power saving is now off too.) Each heartbeat also goes out on the USB cable, which `safety/usb_bridge.py` on the Mac passes on: keep the box plugged into the Mac for the demo, so Wi-Fi lag can't cause STOPs. Power it from the Mac's USB port (a loose cable restarted it several times on Sat 5 Dec).

## If it hangs
A watchdog restarts the Pico if the main loop stops for 8 s (also after Ctrl-C from `mpremote`/Thonny); it is back on the bus in about 20 s, and safety holds the arm meanwhile. Network reads and writes wait at most 2 s, so a message cut off by Wi-Fi makes it reconnect instead of hanging.

## Screen
Joy-IT SBC-OLED01 V2 (SSD1306, 0x3C): SDA GP4, SCL GP5, VCC 3V3(OUT), GND. Four lines:
- **Top (big):** the button whose job is running: GO or HOME until the arm has finished (or 3 s if it never starts), RESUME and SELECT for 1.5 s. STOP while this box is stopped. Otherwise the status: the supervisor's `safety/state` (RUN, SLOW, STOP), or `----` when none came for 2.5 s (supervisor not running, so the arm will not move). The box listens only to `safety/display` for this: the supervisor's state plus the arm's busy flag, sent on change and otherwise once a second, so the box's Wi-Fi stays quiet.
- **Top right, next to the word:** a little animation (about 6 frames a second, one screen write each, so the heartbeat waits at most ~25 ms): a gripper opening and closing its jaws while the arm moves (`arm_busy` in `safety/display`), otherwise a pizza with its pepperoni going round, standing still while safety isn't RUN or SLOW. Hidden behind a 5-letter big word.
- The selected item (`> CUTTER`).
- What the last button did (`sent CUTTER`, `sent HOME`, `stop cleared`, `press RESUME`).
- **Bottom:** always the status: `safety: RUN`, `STOP: button`, `STOP: hand`, `STOP: no signal`, `no supervisor`, or a connection problem (`wifi...`, `no broker`).

## For E's code (safety + orchestrator)
- Handle the new intents `dance` and `home`.
- Check the payload format against `common/topics.md` (estop now matches it: `{"pressed": bool, "ts"}`). ts comes from NTP if the router has internet; the supervisor should judge age by receive time, not ts..

## Check it arrives (on the Mac)
`mosquitto_sub -h localhost -t '#' -v` → press STOP / GO and watch.
