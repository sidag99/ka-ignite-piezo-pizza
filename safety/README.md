# E — Safety

Runs on the Mac (supervisor) and a Pico 2 W (stopbox/). Publishes safety/state from the fail-safe rules in common/topics.md.

Tasks: E3, E5, E6, E10 in the build plan. Code against `common/topics.md`; test alone with `common/fake_bus.py`.

## Supervisor (`supervisor.py`, E6 + E10)

Sends `safety/state` at 10 Hz: STOP when the stop box says pressed, when the box or (with vision) `vision/hand` has been quiet for 0.5 s, or when a hand is in the work zone outside a hand-over. Otherwise RUN. Message age is measured on arrival, not from `ts` (the box's clock can be wrong).

**Never run it together with `fake_bus.py --fake safety`**: both send `safety/state` and `safety/estop`, and the arm obeys whichever came last, so the stop box would be ignored. The supervisor warns if it sees another sender.

```bash
uvx --with paho-mqtt python safety/supervisor.py --no-vision   # stop box only, until C's vision/hand runs
uvx --with paho-mqtt python safety/supervisor.py               # the demo: stop box + vision
uvx --with paho-mqtt python safety/supervisor.py --dry-run     # sends safety/state_dryrun; the arm ignores it
uvx --with paho-mqtt pytest safety/                            # tests
```

## Stop box (`stopbox/`, E5)

Code, pins, network and status: [stopbox/README.md](stopbox/README.md). The real Wi-Fi password is only on the Pico; the repo has a placeholder.

Notes:
- After `mpremote` connects, the box's program stops until the Pico is reset (`mpremote reset`, or unplug and replug). Check the LED afterwards.
- At start-up the box syncs its clock over the internet; while it does, the buttons and heartbeat pause, so the supervisor briefly sends STOP. Safe, only once per boot.
- Sat 5 Dec: at 5x per second the heartbeat dropped out for over 0.5 s about every 30 s (3 times in 90 s), each giving a ~0.1 s STOP; a move caught by one fails. Fixed: `main.py` now sends 10x per second with Wi-Fi power saving off. On the Pico, 2 min: 9.7 msgs/s, longest gap 0.33 s, no dropouts.
