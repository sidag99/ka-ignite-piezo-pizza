# KA:IGNITE — Piezo Pizza · C: Perception

Dec 4, 2026 · @Siddharth Agarwal

## Your job

Be the robot's eyes. Your code finds tools lying on the mat (where, and at what angle) and notices when a person's hand comes near. You only report what you see; you never move the arm.

**Your parts:** 1× Intel RealSense D435f depth camera (we have only one), our only Raspberry Pi 5 ("the Pi") + AI HAT+ and its official 27 W power supply, MLX90640 thermal camera, the arm kit's table camera (USB webcam), 2× powered USB hub, spare microSD.

**Your folder:** `vision/`

**You work with:** A and E need your markers on the mat early Saturday; A uses your tool positions; E uses your hand detection to stop the arm; B prints your camera clamp.

**One Pi for the team.** The arm and the message hub run on Siddharth's Mac, so the Pi is mostly yours. D's status screen (and, only if B needs it, B's motion sensor) also plug into it; each runs as its own program in its own folder. Keep the vision light so the Pi keeps up: RealSense at 640×480, 15 frames a second, and find tools by colour (no AI model needed). Use the official 27 W power supply (a weaker one cuts USB power and the RealSense drops out) and fit the active cooler.

## Tonight, before G0 (Fri 23:00)

### C1 · Set up the Pi and start the camera software

**Do:**

1. Flash the microSD with Raspberry Pi OS (64-bit); set username, password, SSH on.
2. Connect the Pi to our router with a Cat6 cable (E sets up the router).
3. Start building the RealSense camera library (librealsense) right away: it takes a long time on the Pi, so start it first and do C2 while it runs.

**Done when:** you can SSH into the Pi and the library build is running.

- [ ] C1 done

### C2 · Test the AI HAT+ (optional: only for the YOLO extra; skip it if you're behind)

**Do:** attach the AI HAT+ to the Pi, install its software, run its demo model once.

**Done when:** the demo shows it detecting something.

- [ ] C2 done

### C3 · See through every camera

**Do:** plug the RealSense into a blue USB 3 port. Connect the thermal camera to the Pi (I2C: SDA → pin 3, SCL → pin 5; check the unit's label for its supply voltage before wiring power). Plug the kit's table camera into a black USB port. (If the thermal unit plugs in by USB instead, skip its wiring.) Save one picture from each.

**Done when:** you have a colour + depth picture from the RealSense and a heat picture from the thermal camera.

- [ ] C3 done

**If the RealSense library still won't work by Sat 10:00:** plug the cameras into your laptop instead and run your code there. Nothing else changes.

## Before G1 (Sat 12:00)

### C4 · Markers on the mat (first thing Saturday: A and E are waiting)

**Do:**

1. Print 4 ArUco markers: dictionary DICT\_4X4\_50, IDs 0, 1, 2, 3, each exactly 50 mm wide (check with a ruler or B's caliper).
2. Tape them flat at the 4 corners of the mat: 0 bottom-left, 1 bottom-right, 2 top-right, 3 top-left (seen from the person's side).
3. Tell A and E they're down. Nobody moves them after this.

**Done when:** all 4 markers are taped and A and E know.

- [ ] C4 done

### C5 · Overhead camera stand

**Do:** ask the KIT nova team (yellow badge) for a tripod, boom arm or aluminium profile (otherwise send B a clamp to print). Mount the RealSense 70–90 cm above the mat, pointing straight down, so the whole mat, the holders and the hand-over spot are in view. It is our only depth camera, so it watches everything. Lock it tight.

**Done when:** the whole mat fills the picture and the camera doesn't move when you bump the table.

- [ ] C5 done

### C6 · Thermal camera at the hand-over spot

**Do:** mount the thermal camera at the bench edge, about 40 cm to the side of the spot where the arm holds out tools, tilted about 45° down at that spot. Put the kit's table camera next to it, aimed at the same spot, so it sees hands from the side. Run it at 640×480 to keep the Pi fast. Tape all cables to the stand; nothing may hang where the arm moves.

**Done when:** a hand reaching for a tool shows up in the overhead picture, the side camera and the thermal picture.

- [ ] C6 done

### C7 · Calibrate: camera pixels to mat position

**Do:** find the 4 markers in the overhead picture and work out how pixels map to millimetres on the mat (ask your Claude; OpenCV has an ArUco module). Save it to `vision/calib.json`.

**Done when:** you click a spot in the picture, and your code's position is within 5 mm of what a ruler says.

- [ ] C7 done

### C8 · Find the tools by colour

**Do:** each tool handle has coloured tape (red screwdriver, blue cutter, green tool 3). In the overhead picture, find each colour, take the biggest blob, get its centre and angle (OpenCV `minAreaRect`), its height from the depth picture, and convert to mat millimetres. Ignore tools sitting in their holders. Publish on `vision/tools` 5 times a second.

**Done when:** you put a tool on the mat and the message shows the right tool, position and angle.

- [ ] C8 done

## Before G2 (Sat 17:00)

### C9 · Accuracy test

**Do:** put each tool at 10 spots and angles you measure with a ruler. Compare with what your code says. Write the results in `vision/accuracy.md`.

**Done when:** every result is within 10 mm and 10°.

- [ ] C9 done

### C10 · Spot hands

**Do:** publish on `vision/hand` 10 times a second:

1. **Hand-over spot:** the side camera sees a hand (MediaPipe Hands) or the overhead depth picture shows something rising at the hand-over spot, AND it's warm (above about 30 °C) in the thermal picture = a hand.
2. **Work area (rest of the mat):** run a hand detector on the overhead picture (MediaPipe Hands is the easy start). If it's too slow on the Pi, use depth instead: anything that sticks up from the mat where no tool is = a hand.

**Done when:** your hand in either area shows up in the message within 0.2 s, and no hand shows when the area is empty.

- [ ] C10 done

### C11 · Fail safe

**Do:** if a camera stops, stop publishing (don't send "no hand"). E's safety code treats missing messages as "stop the arm".

**Done when:** unplugging a camera makes your messages stop.

- [ ] C11 done

**At G2:** tools you drop on the mat get found and put back by the arm; your hand in the way stops it.

**Extra if time (after G3):** train a small YOLO model on about 100 photos per tool and run it on the AI HAT+, keeping colour as the backup.
