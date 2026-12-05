# E — Safety

Runs on the Mac (supervisor, USB bridge) and a Pico 2 W (stopbox/). Publishes safety/state from the fail-safe rules in common/topics.md.

Tasks: E3, E5, E6, E10 in the build plan. Code against `common/topics.md`; test alone with `common/fake_bus.py`.

## Supervisor (`supervisor.py`, E6 + E10)

Also sends `safety/display` (state, reason, arm busy; on change, else once a second) for the stop box's screen only. Sends `safety/state` at 10 Hz: STOP when the stop box says pressed, when the box or (with vision) `vision/hand` has been quiet for 0.5 s, or when a hand is in the work zone outside a hand-over. Otherwise RUN. Message age is measured on arrival, not from `ts` (the box's clock can be wrong).

**Never run it together with `fake_bus.py --fake safety`**: both send `safety/state` and `safety/estop`, and the arm obeys whichever came last, so the stop box would be ignored. The supervisor warns if it sees another sender.

```bash
uvx --with paho-mqtt python safety/supervisor.py --no-vision   # stop box only, until C's vision/hand runs
uvx --with paho-mqtt python safety/supervisor.py               # the demo: stop box + vision
uvx --with paho-mqtt python safety/supervisor.py --dry-run     # sends safety/state_dryrun; the arm ignores it
uvx --with paho-mqtt --with pyserial pytest safety/            # tests
```

## USB bridge (`usb_bridge.py`)

The stop box sends its heartbeat over Wi-Fi **and** prints it on its USB cable (`HB <boot> <seq> <pressed>`). The bridge passes the USB copy on to `safety/estop`, so Wi-Fi lag no longer causes STOPs. It only passes messages on, never makes one up; with the cable out, the Wi-Fi copies still count, and with both gone the supervisor stops the arm after 0.5 s as before. Run it next to the supervisor, with the box plugged into the Mac:

```bash
uvx --with paho-mqtt --with pyserial python safety/usb_bridge.py
```

Stop it before flashing the box (`mpremote` needs the same USB port), then start it again.

## Stop box (`stopbox/`, E5)

Code, pins, network and status: [stopbox/README.md](stopbox/README.md). The real Wi-Fi password is only on the Pico; the repo has a placeholder.

Notes:
- The box has a watchdog: if its loop stops for 8 s (a hang, a crash, or Ctrl-C from `mpremote` or Thonny) the Pico restarts itself. So `mpremote` commands that take longer than 8 s get cut off by a restart.
- Sat 5 Dec: the box hung inside the MQTT library, waiting forever for the rest of a `safety/state` message cut off by Wi-Fi. Fixed: reads now wait at most 2 s, then the box reconnects; plus the watchdog. Reproduced and checked in a simulation with the Pico's own `umqtt/simple.py`.
- Sat 5 Dec: with the screen listening to `safety/state` and `arm/status` (20 messages/s), the heartbeat had gaps of 0.9–1.3 s, several a minute: umqtt's `check_msg` waits for the rest of a half-arrived message. Fixed: the box reads with its own never-waiting reader (`poll_mqtt`). Simulation with messages split 0.8 s apart: longest gap 0.90 s before, 0.10 s after.
- Sat 5 Dec: on the real box, gaps of 0.9–2.9 s remained: heartbeats left late in bursts while 20 messages/s came in over Wi-Fi. Fixed: the box listens only to `safety/display` (about 1 message/s). On the Pico, 2 min: 1182 heartbeats, longest gap 0.51 s, 2 gaps over 0.5 s (was several a minute at 0.9–2.9 s).
- At start-up the box syncs its clock over the internet; while it does, the buttons and heartbeat pause, so the supervisor briefly sends STOP. Safe, only once per boot.
- Sat 5 Dec, 22:00: Wi-Fi lag came back (ping up to 165 ms, heartbeat gaps up to 1.05 s, a STOP every few seconds). Fixed: heartbeat over the USB cable too (`usb_bridge.py`), each message numbered so a late Wi-Fi copy is dropped. 90 s with both: 9.9/s each way, no gap over 0.3 s, no STOP.
- Sat 5 Dec: at 5x per second the heartbeat dropped out for over 0.5 s about every 30 s (3 times in 90 s), each giving a ~0.1 s STOP; a move caught by one fails. Fixed: `main.py` now sends 10x per second with Wi-Fi power saving off. On the Pico, 2 min: 9.7 msgs/s, longest gap 0.33 s, no dropouts.
