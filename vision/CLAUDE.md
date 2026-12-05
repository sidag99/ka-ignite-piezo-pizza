# Vision (C) — working notes for coding agents

Owner: KD (GitHub `phoenix-kd`). Workstream C only; follow the root `CLAUDE.md` and `common/topics.md`. Task list: `docs/C-perception.md`.

## Pi setup (as of Sat 15:30)

- Raspberry Pi 5, 8 GB, Raspberry Pi OS Trixie 64-bit, user `piezo`. Currently on Wi-Fi at 192.168.10.30; contract wants Ethernet at `.11` (Mac broker at `.10`).
- Python venv: `~/vision-venv` (created with `--system-site-packages`). `~/vision` is a symlink to `~/ka-ignite-piezo-pizza/vision`.
- librealsense built from source with `-DFORCE_RSUSB_BACKEND=ON`, Python bindings copied into the venv. `rs-enumerate-devices` works.
- RealSense D435F (serial 327122071982, FW 5.15.0.2) runs at USB 2.1 because of the cable; 640x480 @ 15 fps depth + colour works. Swap to a USB 3 cable when one is found.
- Two identical KD-USB webcams (Sonix 2c7f:4a60). They share one USB ID, so `/dev/v4l/by-id/` shows only one of them and `/dev/videoN` numbers can swap on reboot. Use the by-path names (fixed per USB port; keep each webcam in its port). RealSense owns `/dev/video0-5`. As of Sat 17:30:
  - Table camera (low view of the table and markers): `/dev/v4l/by-path/platform-xhci-hcd.0-usb-0:2:1.0-video-index0` (was `/dev/video8`).
  - Gripper camera (looks between the jaws, on the arm's wrist): `/dev/v4l/by-path/platform-xhci-hcd.1-usb-0:1:1.0-video-index0` (was `/dev/video6`).
- MLX90640 thermal: 5 V breakout on I2C bus 1, address 0x33. VIN pin 2/4 (5 V), GND pin 6, SDA pin 3, SCL pin 5. 400 kHz works.
- AI HAT+ (Hailo-8): `hailo-all` installed. Detection demo works with `python basic_pipelines/detection.py --input /dev/video6` (then the table cam; now use the table cam's by-path name above) in `~/hailo-rpi5-examples` after symlinking the system `libyolo_hailortpp_post.so` to `/usr/local/hailo/resources/so/libyolo_hailortpp_postprocess.so` (the repo's C++ build fails against hailort 4.23). Optional (YOLO extra only).
- Fan curve set in `/boot/firmware/config.txt` (fan from 40 °C); I2C enabled there too.
- Display windows (`--show`, `*_live.py`) need VNC; SSH/VS Code for everything else. VS Code Remote-SSH on the Mac needs the macOS Local Network permission.

## Auto-sync (git)

`vision/autosync.sh` runs every minute (systemd user timer `vision-autosync.timer` on the Pi): commits anything changed under `vision/` as "vision: auto-sync …", pulls teammates' commits with rebase, pushes to `main`. It never stages files outside `vision/`. It skips while a rebase/merge is in progress or off `main`; on a conflict it aborts and logs.
- Last runs: `systemctl --user status vision-autosync.service` (the user journal isn't kept, so only recent lines show)
- Pause / resume: `systemctl --user stop vision-autosync.timer` / `systemctl --user start vision-autosync.timer`
- So half-finished edits get pushed within a minute; pause it for risky changes.
- `calib.json` is committed: it matches the camera's current position only.

## Task status

| Task | Status |
|---|---|
| C1 Pi + librealsense | done |
| C2 AI HAT+ demo | done |
| C3 every camera | done (images in `images/`) |
| C4 markers | printed from the exact-50 mm vector PDF (an earlier print shrank to 48 mm from printer scaling); confirm 50.0 mm and taped |
| C5 overhead stand | open |
| C6 thermal + table cam at hand-over spot | open |
| C7 calibration (`calibrate.py`) | done Sat 18:00: `python calibrate.py 554 400` (tape: W 0→1 = 554 mm, H 0→3 = 400 mm). All 4 markers map within 0.6 mm. Camera still at an angle, not straight down; re-run if it moves |
| C8 tools (`tools.py`) | runs on hardware at 5 Hz (dry run). Ignores blobs off the mat (MAT_MARGIN_MM 40). Heights and parallax use a 3D mat plane fitted from depth at start-up (camera is tilted ~40°; one mat distance gave 38 mm for flat pliers, now ~3 mm). Sat 18:15 test: needle-nose pliers with red/black handles and no green tape are reported as `screwdriver` (one handle only) at (300, 236) mm; tape them green to be `tool3`. HSV ranges still untuned |
| C9 accuracy | open |
| C10 hands (`hands.py`) | written Sat 18:30, run through `vision_node.py`: depth person-edge rule (raised > 40 mm, connected past the 0→1 edge; robot arm on the far side never counts) + MediaPipe Hands 1.3.0 on the overhead colour; side cam + thermal only once the hand-over spot is set. Empty mat: no false hand in 86 s at 10 Hz. **Not yet tested with a real hand** |
| C11 fail-safe | `vision_node.py` exits when the RealSense, side cam or thermal (when in use) stops, so both topics stop. Not yet tested by unplugging |

## Open items

- Hand-over spot position in the mat frame (from E or measure it) for `vision/hand` zone logic.
- `common/holders.json` is filled by E (E5); `tools.py` reads it and skips tools within 40 mm of their holder.
- Fixed IPs / Ethernet with E before G2.
- MediaPipe 1.3.0 installs and runs on Python 3.13 (Trixie).
- One process must own the RealSense: run `vision_node.py`, not separate tools/hands scripts.
- `dist_mm` in vision/hand = mat distance from the closest hand point to the arm base (null until `common/arm_base.json` is set); not defined in the contract, nobody reads it yet.
