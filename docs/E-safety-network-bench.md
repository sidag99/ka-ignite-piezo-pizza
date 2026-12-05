# KA:IGNITE — Piezo Pizza · E: Safety, network and bench

Dec 4, 2026 · @Siddharth Agarwal

## Your job

You're the glue and the brakes. You set up the network everyone needs first, build the stop button, write the safety code that can always stop the arm, set up the bench, and write the "brain" that runs the demo steps in order. You also run the team meetings at each gate.

**Your parts:** Cudy router, switched power strip, the Pico, the small OLED screen (Joy-IT SBC-OLED01 V2), 5 push buttons, building supplies (more from the venue), cables, powered USB hubs, ESD mat, the demo tools (check we have them: screwdriver set, flush cutter, pliers, wire stripper). You also need a **micro-USB cable** for the Pico (get one at the help desk).

**Your folders:** `safety/`, `orchestrator/`, and the shared `common/` (only you change it).

**You work with:** everyone. Each person's messages come to your code; your code tells the arm and gripper what to do.

## We are 4: you also do D (voice and screen)

You own this doc and the [D: Voice and screen](https://claude.ai/artifact/HeoVM4BgMCLBaEMrXGMwFB) doc. Work in this order, jumping between the two docs:

1. **Tonight:** E1 network → E2 broker on the Mac → E3 off switch → E4 repo → D1 → D2 → D3.
2. **Saturday morning:** E5 stop box (send the box file to B early) → D4 → D5 → D6 (the keyboard backup is needed for G1) → E6 safety code → E7 bench (once C's markers are down) → E8 fetch flow → E9 run G1.
3. **Saturday afternoon:** E10 hand stop → D7 → E11 tidy flow → D8 status screen → D9 noise test → E12 run G2.
4. **Saturday evening:** E12 run G3 and film the backup video.

If you fall behind, drop D8 (status screen) first, then D9: the keyboard works for the demo.

## Tonight, before G0 (Fri 23:00)

### E1 · Network (do this first, everyone waits on it)

**Do:**

1. Plug in the Cudy router. Name its Wi-Fi `piezo-pizza`, set a password, post it in the team chat.
2. If its setup page has a "WISP" or "repeater" mode, connect it to KA-Wlan: then our whole network has internet. If not, D's laptop uses venue Wi-Fi for internet.
3. Give fixed addresses in the router settings: Siddharth's Mac (arm and message hub) ends in .10, the Pi (cameras) .11, D's laptop .12, stop box .13. On the Mac, turn off "Private Wi-Fi address" for piezo-pizza (Wi-Fi settings → Details), or its address keeps changing.

**Done when:** everyone's laptop, the Mac and the Pi are on `piezo-pizza`.

**As set up (Sat 5 Dec):** Wi-Fi `Piezo`; the Mac (broker) is **192.168.10.27**, the Pi .30, the stop box .76 (table in `common/topics.md`). Reserve them in the router.

- [ ] E1 done

### E2 · Message broker on the Mac

**Do:** on Siddharth's Mac, install Mosquitto (brew install mosquitto). In /opt/homebrew/etc/mosquitto/mosquitto.conf add four lines: listener 1883 0.0.0.0, allow\_anonymous true, listener 9001, protocol websockets. Start it with brew services start mosquitto, and click Allow if the Mac's firewall asks.

**Done when:** `python common/fake_bus.py --fake all --host <Mac address>` on one laptop shows up in `fake_bus.py --listen` on another.

- [ ] E2 done

### E3 · The hard off switch

**Do:** put the switched power strip at the front edge of the bench where anyone can reach it. Only the arms' power supplies (main arm and leader arm) plug into it. The Mac, the Pi, the router and laptops plug in elsewhere so they stay on.

**Done when:** switching the strip off stops the arm instantly.

- [ ] E3 done

### E4 · Share the repo

**Do:** put the `ka-ignite-piezo-pizza` repo on GitHub (private) and add your teammates.

**Done when:** everyone has cloned it.

- [ ] E4 done

**At G0 (you run it):** everyone shows their piece working alone, and every device is on the network.

## Before G1 (Sat 12:00)

### E5 · Build the stop box

**Do:**

**What the buttons do:**

| Button | Cap | What it does | Message sent |
| --- | --- | --- | --- |
| STOP | Big red, about 30 mm | Stops the arm. Stays on until RESUME is pressed. | `safety/estop` "pressed", 5 times a second |
| RESUME | Green | Clears STOP. Nothing moves until a new command. | `safety/estop` "released" |
| SELECT | Plain | Steps the screen through screwdriver → cutter → tool 3 → tidy → dance. Moves nothing. | none |
| GO | Plain | Runs what the screen shows. Does nothing while STOP is on. | `voice/intent` (same as D's keyboard keys) |
| HOME | Plain | Ends the current job and sends the arm home. Not a safety stop. | `voice/intent` home |

STOP and RESUME go to the safety code; SELECT, GO and HOME go through the brain, so they can never override a STOP. E adds `home` and `dance` to `common/topics.md`. Build STOP and RESUME first: the box must work as a stop box even if the rest isn't done.

**Wiring (Pico 2 W):**

| Part | Part pin | Pico pin (GP) | Physical pin |
| --- | --- | --- | --- |
| STOP button | one leg / other leg | GP14 / GND | 19 / 18 |
| RESUME button | one leg / other leg | GP15 / GND | 20 / 18 |
| SELECT button | one leg / other leg | GP16 / GND | 21 / 23 |
| GO button | one leg / other leg | GP17 / GND | 22 / 23 |
| HOME button | one leg / other leg | GP18 / GND | 24 / 23 |
| Screen (Joy-IT SBC-OLED01 V2) | SDA | GP4 | 6 |
| Screen | SCL | GP5 | 7 |
| Screen | VCC | 3V3(OUT) | 36 |
| Screen | GND | GND | 38 |

Buttons need no resistors: turn on the Pico's internal pull-up (`Pin(14, Pin.IN, Pin.PULL_UP)`); a pressed button reads 0. GND pins can be shared (run one GND wire along the stripboard). For the screen, go by the labels printed on its board, not the pin order.

**Steps:**

1. Design a small box with five button holes and a window for the screen; send the file to B to print. Print the caps too: STOP clearly the biggest.
2. Solder all five buttons onto a piece of stripboard with a wire to each leg. Cover the joints with heat-shrink.
3. Wire everything to the Pico as in the table, with jumper wires.
4. Power the Pico with the micro-USB cable from a USB hub or power bank.
5. Check the screen (MicroPython): install the driver (`mpremote mip install ssd1306`), then `i2c = I2C(0, sda=Pin(4), scl=Pin(5))` and `oled = SSD1306_I2C(128, 64, i2c)`. `i2c.scan()` should print `[60]` (address 0x3C). Screen layout (128×64): RUN or STOP at 3× size on top (draw each pixel of the 8×8 font as a 3×3 block), "> CUTTER" below in the normal font (16 characters fit), and a small last line such as "GO sent" or "press RESUME".
6. Program it (MicroPython): join `piezo-pizza` and send the messages in the button table. **Debounce:** after a press, ignore that button for about 50 ms, and act on the press, not while it's held, or one SELECT press can skip two choices. Check our Pico is a Pico W ("W" is printed on the board). If it's a plain Pico, plug it into the Mac by USB and send the same messages over USB serial instead.
7. Hot-glue everything inside the box.

**Done when:** 20 presses in a row each show up correctly, and SELECT + GO fetches each tool, tidies and starts the dance.

**Status (Sat 5 Dec):** built and running (`safety/stopbox/`). All 5 buttons and the screen work; heartbeat 10 times a second. Fixed today: the box froze inside the MQTT library (reads now time out after 2 s, plus a watchdog restart), and heartbeat gaps of 0.9–2.9 s (the box now listens only to the slow `safety/display`): 2 min on the Pico, longest gap 0.51 s. Not yet checked: the 20-press test and SELECT + GO for every item. Open: HOME pressed during STOP runs on RESUME.

- [ ] E5 done

### E6 · Safety code

**Do:** on the Mac, write the safety supervisor (it runs next to the arm, so no network sits between them). It sends `safety/state` 10 times a second: STOP if the stop box is pressed, or if no stop-box message came for 0.5 s. Otherwise RUN. (Hand detection comes in E10.)

**Done when:** pressing STOP, and unplugging the stop box, each send STOP within 0.5 s.

**Status (Sat 5 Dec):** `safety/supervisor.py` written, 16 tests (also covers E10's hand rule once `vision/hand` runs; `--no-vision` until then). On the real arm: STOP pressed mid-move froze it within about 0.15 s. Not yet tested: unplugging the stop box, and the power strip.

- [ ] E6 done

### E7 · Set up the bench

**Do:**

1. Lay the ESD mat flat and tape its corners. (C tapes the 4 markers on it first thing Saturday.)
2. Design 3 tool holders (a raised cradle with a V-slot and sloped sides, so a tool lowered a bit off-centre slides into place); send them to B to print.
3. Tape the holders down within the arm's reach. Measure their positions on the mat and write them in `common/holders.json`.
4. Put coloured tape on the tool handles: red screwdriver, blue cutter, green tool 3, away from where the gripper holds.
5. Tape an outline of the work area and mark the hand-over spot.

**Done when:** holders are fixed and `holders.json` is filled in.

**Status (Sat 5 Dec):** no holders (tools lie on the mat). Hand-over spot measured: mat (88, 226, 55) mm in `common/handover_spot.json`, with the arm's `handover` pose re-taught to match. Drop spot for tidy (`common/drop_spot.json`) not measured yet.

- [ ] E7 done

### E8 · The fetch flow

**Do:** in `orchestrator/`, write the fetch steps: command "fetch screwdriver" → tell arm `pick_from_holder` → `go_handover` (slow) → tell gripper `release_on_tug` → once released, say "Here you go" (`ui/say`) → arm `home`. If nobody takes it within 20 s, say so and put it back.

**Done when:** with fake messages, the steps run in the right order.

**Status (Sat 5 Dec):** written in `orchestrator/orchestrator.py` for the no-holder plan; needs `gripper/state` (`--no-gripper` for bench tests); gives up a hand-over after 60 s. Waits for A11 `pick_at` and B's gripper node. `orchestrator/rehearse.py` runs the whole demo with fake parts. Home and dance work on the real arm.

- [ ] E8 done

### E9 · Run G1

**Do:** at 12:00, test with A and B: key 1 → arm fetches the screwdriver, holds it out, lets go when pulled, goes home. Test the stop box and the power strip too.

**Done when:** 5 out of 5 runs work, and both stops work every time.

- [ ] E9 done

## Before G2 (Sat 17:00) and G3 (Sat 23:00)

### E10 · Stop for hands

**Do:** add to the safety code: STOP if C reports a hand in the work area while the arm is moving (except at the hand-over spot during a hand-over), or if C's hand messages stop for 0.5 s.

**Done when:** putting your hand in the work area stops the arm within 0.3 s.

- [ ] E10 done

### E11 · The tidy flow

**Do:** when C sees a tool on the mat and no hand for 2 seconds (or someone says "tidy up"): arm `pick_at` the tool's position → `place_in_holder` → `home`. If the grab fails twice, say "I couldn't pick up the cutter, please put it back." After STOP and RESUME, the arm goes home first, then continues.

**Done when:** a tool dropped on the mat goes back 4 times out of 5.

**Status (Sat 5 Dec):** tidy on request is written; off until `common/drop_spot.json` is measured, and needs A12 at the drop spot. The automatic tidy is not built.

- [ ] E11 done

### E12 · Run G2 and G3

**Do:** at 17:00, run G2: spoken fetch for each tool, tidy, hand stop. At 23:00, run G3: the whole demo script 5 times in a row without touching code, then film a backup video (ask anyone in the shot first).

**Done when:** both meetings pass and the video is saved in two places.

- [ ] E12 done
