# Piezo Pizza — Workshop Assistant Arm: Parts List

Dec 4, 2026 · @Siddharth Agarwal

## Project

A voice-controlled workshop assistant: a robot arm that hands you tools on request and puts them back when you set them down. Built for the KA:IGNITE Robotics Challenge (delicate manipulation with a robot arm), 04.–06.12.2026 at KIT nova, Karlsruhe.

- **Fetch:** you say "screwdriver", the arm takes it from its holder.
- **Hand over:** handle first, sharp end away; it lets go only when it feels you pull (servo load + IMU).
- **Tidy up:** you put a tool down anywhere; cameras find it and its angle, and the arm returns it to its 3D-printed holder.
- **Safety:** no motion while a hand is in the work area (depth + thermal check), slow near hands, physical stop button. The safety rules run as plain code on the Mac, next to the arm.

**Updated Friday evening:** this is what we actually have. We didn't get every part we asked for, so the plan now runs on one Raspberry Pi plus Siddharth's Mac.

## Parts

The arm kit is NormaCore's **ElRobot** (details and assembly manuals in the [norma-core repo](https://github.com/norma-core/norma-core/tree/main/hardware/elrobot)). Everything else is what we were given from the hardware form.

| Group | Part | Qty | Used for |
| --- | --- | --- | --- |
| Arm kit | ElRobot follower arm (7 joints + gripper, 8× ST3215 12 V servos, 12 V power supply) | 1 | The robot: fetches, hands over and puts back tools. Our printed jaws go on its gripper |
| Arm kit | ElRobot leader arm with pistol grip (8× ST3215 7.4 V servos, 5 V power supply) | 1 | Moving the arm by hand to record and teach positions |
| Arm kit | Servo driver boards (one per arm) + 1 extra | 3 | Connect each arm's servos to the computer by USB |
| Arm kit | Arm camera (on the gripper) | 1 | Close-up view for the last few cm of each grab |
| Arm kit | Table camera (USB webcam) | 1 | Side view of the hand-over spot, to see hands |
| Computing | Siddharth's Mac | 1 | Runs the arm (NormaCore Station), message hub, safety rules, demo control |
| Computing | Raspberry Pi 5 + AI HAT+ | 1 | Cameras: finds tools on the mat and spots hands |
| Computing | Raspberry Pi Pico | 1 | Stop box (buttons and small screen) |
| Seeing | Intel RealSense D435f depth camera | 1 | Overhead: finds tools put down, with position, angle and height; spots hands on the mat |
| Seeing | Thermal camera | 1 | At the hand-over spot: confirms a hand by body heat |
| Feeling | BNO055 motion sensor (IMU) | 1 | On the gripper: feels the tug when someone takes a tool (optional: the servo load alone can do it) |
| Feeling | Spare servos + spare servo driver board | a few | Kept aside as replacements if a servo fails |
| Talking and status | Microphone sensor board (bare board) | 1 | Analog, so it can't plug into the Mac or Pi directly. Voice uses the laptop's microphone; this board is a backup |
| Talking and status | Speakers | 1 | Spoken replies ("here's the screwdriver", "stopping, hand detected") |
| Talking and status | 7" touch display | 1 | Status screen for the judges: what it heard, what it sees, safety state |
| Talking and status | Small OLED screen (Joy-IT SBC-OLED01 V2, 0.96", 128×64, I2C) | 1 | RUN / STOP and the selected command on the stop box |
| Talking and status | Push button | 5 | STOP, RESUME, SELECT, GO and HOME on the stop box |
| Talking and status | Xbox controller | 1 | Driving the arm by hand while teaching positions |
| Power and network | Cudy router | 1 | Our own network for the Mac, the Pi, laptops and the stop box |
| Power and network | Power strip with switch | 1 | Hard off switch: cuts the arm's power at once |
| Power and network | Powered USB hubs | 2 | Cameras need more USB power than the Pi or Mac ports give |
| Power and network | Cables (USB-C, micro-HDMI, Cat6) | several | Connecting everything |
| Building | ESD mat | 1 | Demo work area with ArUco markers and fixed holder spots |
| Building | Building supplies (screws, heat inserts, wire, heat-shrink, hot glue) | some | Jaws, holders, stop box, cable runs |

**Available on request at the venue:** 3D printers, soldering irons and other tools, resistors, capacitors, more push buttons and more building supplies. Ask the KIT nova team when we need something.

**Still to check:** the demo tools (screwdriver set, flush cutter, pliers, wire stripper).

## Still to sort out

- [ ] Check we have the demo tools
- [ ] TPU filament for soft jaw pads (makerspace)
- [ ] Coloured tape for tool handles (help desk)
- [ ] Find out how much the ElRobot can carry; drop the pliers and wire stripper if they're too heavy
- [ ] Return all hardware complete by Sunday 16:30
