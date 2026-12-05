# KA:IGNITE — Piezo Pizza · B: Gripper

Dec 4, 2026 · @Siddharth Agarwal

## Your job

Design and 3D-print new jaws for the arm's own gripper, and write the code that grips each tool gently and lets go only when a person pulls it. This is the hardware the judges look at most closely.

**Your parts:** the arm's gripper (part of the ElRobot kit), the venue's 3D printers, building supplies (screws, heat inserts, wire, heat-shrink, hot glue), modeling clay, the BNO055 motion sensor (an extra, task B11). Spare servos are set aside in case the gripper servo fails.

**Your folder:** `gripper/` (CAD files in `gripper/cad/`)

**You also:** run the 3D printer queue for the team. Others send you their files (E: tool holders and stop-box case, C: camera mount).

**You work with:** A (the gripper is part of their arm, and your code shares Station on the Mac with theirs), E (they tell the gripper when to close and when to release).

**How the gripper works:** the ElRobot has a parallel gripper: two fingers that open 0–50 mm, about 45 mm deep. Its servo is on the arm's servo chain, so only Station on Siddharth's Mac talks to it. Your code runs on the Mac and uses Station's Python client to read the servo's load and move it. No separate servo, servo board or power supply is needed. The arm's 3D model (STEP files) is in the [norma-core repo](https://github.com/norma-core/norma-core/tree/main/hardware/elrobot): design your jaws from the real gripper parts.

**From A (Sat 5 Dec):** the arm is built, calibrated and moves from code on the Mac (B0 done).

- The gripper is **servo 8** on the arm's chain. Its calibrated range is 0 to 126.2°. Fully open it strains against its end stop, so stop just short (the IK API uses `open: 0.95`).
- You can also open and close it through A's IK API: `POST /api/v1/arms/5B61034636/gripper` with `open` 0 to 0.95.
- **Never send Station a mirroring stop, and send torque commands only for servo 8.** Station answers a mirroring stop by turning torque off on every motor, and the arm drops. This happened once; A's copy of the IK API is patched so it no longer does it.

## Tonight, before G0 (Fri 23:00)

### B0 · Help A build the arm (first thing)

**Do:** the arm comes as a kit and everything waits on it. Work next to A (task A2): sort parts, check each servo answers, route cables. While the gripper is open, do your measurements (B2). Book the printer (B1) before you start.

**Done when:** the arm is assembled and every servo answers on its ID.

- [x] B0 done

### B1 · Book the 3D printer

**Do:** find the KIT nova team (yellow badge) and ask for printer time tonight and Saturday morning. Ask if they have TPU (soft, rubbery filament).

**Done when:** you know which printer you have and when.

- [ ] B1 done

### B2 · Measure everything

**Do:** with a caliper (ask the venue if we don't have one), measure and write into `gripper/measurements.md`:

1. Each demo tool's handle where the gripper will hold it: width and thickness.
2. The gripper's fingers: how they attach (hole spacing, screw size), the gap fully open and fully closed, and the finger depth.
3. Check these against the gripper parts in the STEP files.

**Done when:** the file has all the numbers.

- [ ] B2 done

### B3 · Design the jaws (you're on this now)

**Do:** in CAD, design two jaws that fit where the kit's fingers go. Each jaw gets a pad with a V-shaped groove, so round and flat handles centre themselves. The widest handle must fit with about 10 mm to spare inside the 50 mm opening. Keep the arm camera's view clear. Start printing the first version as soon as it's ready.

**Done when:** the first print is running.

- [ ] B3 done

## Before G1 (Sat 12:00)

### B4 · Heat inserts and pads

**Do:** for every screw hole in the printed jaws: soldering iron at about 220 °C with the pointed tip, set the brass insert on the hole, press straight down slowly until it's flush, hold 3 seconds, let it cool. Then fit the pads: TPU if you have it, otherwise PLA pads with a thin layer of hot glue for grip.

**Done when:** every insert is straight and a screw turns in smoothly.

- [ ] B4 done

### B5 · Fit the jaws (with A, Sat morning)

**Do:** swap the kit's fingers for your jaws. Open and close the gripper slowly from Station's web page, then move the arm through all its positions.

**Done when:** the jaws close evenly on each tool, and nothing wobbles, catches or pulls tight.

- [ ] B5 done

### B6 · Read the gripper from code

**Do:** on the Mac, use Station's Python client (`software/station/shared/station_py` in the norma-core repo; a full example is `software/station/examples/so101-autocalibration-py`) to read the gripper servo's position and load, and to move it. The gripper is servo 8. Publish `gripper/state` 20 times a second.

**Done when:** holding a jaw still by hand makes the load number in `gripper/state` go up.

- [ ] B6 done

### B7 · Close gently

**Do:** write `close_gentle`: close slowly until the servo's load reaches that tool's limit (in `gripper/limits.json`) or the jaws stop moving, then hold.

**Done when:** the gripper holds each tool firmly through an arm move but doesn't squeeze hard.

- [ ] B7 done

### B8 · Let go when someone pulls

**Do:** only after E sends `gripper/cmd` `release_on_tug`: watch the load (average of the last 0.5 s). If it jumps for 0.15 s, open the jaws. Otherwise the gripper never opens on its own.

**Test:** have a teammate pull the tool 20 times; also move the arm around without pulling.

**Done when:** it lets go on every pull and never while just moving.

- [ ] B8 done

**At G1:** the arm holds out the screwdriver and lets go when you pull, 10 out of 10 times.

## Before G2 (Sat 17:00)

### B9 · Tune each tool and the "holding" signal

**Do:** find the right grip limit for each tool. Make the `holding` value in `gripper/state` true only when something is actually between the jaws (A uses it to retry a missed grab).

**Done when:** `holding` is right 10/10 times, with and without a tool.

- [ ] B9 done

### B10 · Proof for the judges

**Do:** press the closed jaws into modeling clay twice: once at the screwdriver's gentle limit, once at full force. Keep both dents for the demo table.

**Done when:** two clay pieces with clearly different dents.

- [ ] B10 done

### B11 · Extra: the motion sensor (IMU)

**Do:** only if B8 misses pulls. Fix the BNO055 flat on the gripper. Solder 4 wires (22 AWG, twisted together) and run them along the arm to the Pi, with a loose loop at every joint: 3.3 V → pin 17, GND → pin 9, SDA → pin 16, SCL → pin 18 (not pins 3 and 5: C's thermal camera uses those). On the Pi, add `dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=23,i2c_gpio_scl=24` to `/boot/firmware/config.txt` and reboot. A small script on the Pi then reports a jerk; ask E to add a topic for it to `common/topics.md` first.

**Done when:** `i2cdetect -y 3` shows `28`, and a pull shows up in the readings.

- [ ] B11 done

**After G2:** help with the full demo runs (G3, Sat 23:00), and fix anything that breaks on the gripper.
