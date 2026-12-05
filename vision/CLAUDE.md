# Vision (C) — working notes for coding agents

Owner: KD (GitHub `phoenix-kd`). Workstream C only; follow the root `CLAUDE.md` and `common/topics.md`. Task list: `docs/C-perception.md`.

## Pi setup (as of Sat 15:30)

- Raspberry Pi 5, 8 GB, Raspberry Pi OS Trixie 64-bit, user `piezo`. Currently on Wi-Fi at 192.168.10.30; contract wants Ethernet at `.11` (Mac broker at `.10`).
- Python venv: `~/vision-venv` (created with `--system-site-packages`). `~/vision` is a symlink to `~/ka-ignite-piezo-pizza/vision`.
- librealsense built from source with `-DFORCE_RSUSB_BACKEND=ON`, Python bindings copied into the venv. `rs-enumerate-devices` works.
- RealSense D435F (serial 327122071982, FW 5.15.0.2) runs at USB 2.1 because of the cable; 640x480 @ 15 fps depth + colour works. Swap to a USB 3 cable when one is found.
- Table camera (arm kit webcam): `/dev/video6` (RealSense owns `/dev/video0-5`); numbers can change, prefer `/dev/v4l/by-id/`.
- MLX90640 thermal: 5 V breakout on I2C bus 1, address 0x33. VIN pin 2/4 (5 V), GND pin 6, SDA pin 3, SCL pin 5. 400 kHz works.
- AI HAT+ (Hailo-8): `hailo-all` installed. Detection demo works with `python basic_pipelines/detection.py --input /dev/video6` in `~/hailo-rpi5-examples` after symlinking the system `libyolo_hailortpp_post.so` to `/usr/local/hailo/resources/so/libyolo_hailortpp_postprocess.so` (the repo's C++ build fails against hailort 4.23). Optional (YOLO extra only).
- Fan curve set in `/boot/firmware/config.txt` (fan from 40 °C); I2C enabled there too.
- Display windows (`--show`, `*_live.py`) need VNC; SSH/VS Code for everything else. VS Code Remote-SSH on the Mac needs the macOS Local Network permission.

## Task status

| Task | Status |
|---|---|
| C1 Pi + librealsense | done |
| C2 AI HAT+ demo | done |
| C3 every camera | done (images in `images/`) |
| C4 markers | printed from the exact-50 mm vector PDF (an earlier print shrank to 48 mm from printer scaling); confirm 50.0 mm and taped |
| C5 overhead stand | open |
| C6 thermal + table cam at hand-over spot | open |
| C7 calibration (`calibrate.py`) | code done, not run yet (needs measured W/H) |
| C8 tools (`tools.py`) | code done per contract, untested on hardware; HSV ranges need tuning |
| C9 accuracy | open |
| C10 hands (`hands.py`) | not written; needs the hand-over spot's mat coordinates |
| C11 fail-safe | `tools.py` exits on camera loss; same rule needed in `hands.py` |

## Open items

- Hand-over spot position in the mat frame (from E or measure it) for `vision/hand` zone logic.
- `common/holders.json` is filled by E (E5); `tools.py` reads it and skips tools within 40 mm of their holder.
- Fixed IPs / Ethernet with E before G2.
- MediaPipe may not install on Python 3.13 (Trixie); fall back to depth-only hand detection for C10.
