# Vision (C) — working notes for coding agents

Owner: KD (GitHub `phoenix-kd`). Workstream C only; follow the root `CLAUDE.md` and `common/topics.md`. Task list: `docs/C-perception.md`.

## Pi setup (as of Sat 15:30)

- Raspberry Pi 5, 8 GB, Raspberry Pi OS Trixie 64-bit, user `piezo`. Ethernet 192.168.10.29 (use this for SSH/VNC; traffic to the Mac goes over it), Wi-Fi 192.168.10.30 as a spare. Mac broker 192.168.10.27.
- Python venv: `~/vision-venv` (created with `--system-site-packages`). `~/vision` is a symlink to `~/ka-ignite-piezo-pizza/vision`.
- librealsense built from source with `-DFORCE_RSUSB_BACKEND=ON`, Python bindings copied into the venv. `rs-enumerate-devices` works.
- RealSense D435F (serial 327122071982, FW 5.15.0.2) runs at USB 2.1 because of the cable; 640x480 @ 15 fps depth + colour works. Swap to a USB 3 cable when one is found.
- Two identical KD-USB webcams (Sonix 2c7f:4a60). They share one USB ID, so `/dev/v4l/by-id/` shows only one of them and `/dev/videoN` numbers can swap on reboot. Use the by-path names (fixed per USB port; keep each webcam in its port). RealSense owns `/dev/video0-5`. As of Sat 17:30:
  - Table camera (low view of the table and markers): `/dev/v4l/by-path/platform-xhci-hcd.0-usb-0:2:1.0-video-index0` (was `/dev/video8`).
  - Gripper camera (looks between the jaws, on the arm's wrist): `/dev/v4l/by-path/platform-xhci-hcd.1-usb-0:1:1.0-video-index0` (was `/dev/video6`). It is A's "arm camera" (close-up for the last cm of a grab). Back on the Pi at its old port since Sat 23:10; `cam_server.py` streams it on `cam/gripper` (5 Hz) for the Mac's detector (`gripper/seen`). Watch it with `gripper_view.py` (reads `cam/gripper`; `--direct` opens the camera and only works while cam-server is stopped: one program per camera).
- MLX90640 thermal: 5 V breakout on I2C bus 1, address 0x33. VIN pin 2/4 (5 V), GND pin 6, SDA pin 3, SCL pin 5. 400 kHz works.
- AI HAT+ (Hailo-8): `hailo-all` installed. Detection demo works with `python basic_pipelines/detection.py --input /dev/video6` (then the table cam; now use the table cam's by-path name above) in `~/hailo-rpi5-examples` after symlinking the system `libyolo_hailortpp_post.so` to `/usr/local/hailo/resources/so/libyolo_hailortpp_postprocess.so` (the repo's C++ build fails against hailort 4.23). Optional (YOLO extra only).
- Fan curve set in `/boot/firmware/config.txt` (fan from 40 °C); I2C enabled there too.
- Display windows (`--show`, `*_live.py`) need VNC; SSH/VS Code for everything else. VS Code Remote-SSH on the Mac needs the macOS Local Network permission.

## Vision node service

- Sat 22:20: at 29 Hz the node used ~2.9 of 4 cores and the Pi reached 84 °C with the fan at max, throttling to 1.5 GHz (the AI HAT on top traps the fan's air). Now capped: `--hand-hz` (default 19) limits vision/hand, the overhead MediaPipe and the webcam MediaPipe; 19.1 Hz measured. `pi_monitor.py [min] [every_s]` logs temperature, clock, throttling, node CPU and the vision/hand rate (/tmp/pi_monitor.log).

- LIVE on the team broker (192.168.10.27) since Sat 20:55. Sat 20:50 check: E's supervisor sent `safety/state` RUN while no vision/hand existed at all, i.e. it ignored the 500 ms vision rule then; told the user to raise it with E.
- Sat 23:20, ALL VISION TO THE MAC (decided by the user, who is also E): plan + results in `mac/ALL_ON_MAC.md`, E's task list in `mac/FOR_KD.md`. Pi: `cam_server.py` = systemd `cam-server`, ENABLED at boot since Sat 23:42 (`vision-node` disabled; Conflicts= keeps them apart), 52% CPU, Pi ~64 °C. Mac: `vision_node.py --remote` started by `mac/run_vision.sh` (also starts `mac/detector_node.py`; both restart 2 s after any exit). Tools: `--tools mac` (default) names + boxes from `vision/detections`, outline = what isn't white mat inside each box; no detections for 1 s -> `{"tools": []}`; `--tools hsv` = the old tape colours. Testing on the Pi: the Pi can't take all four cam/* streams back from the broker (paho falls behind, frames arrive late and are dropped): test with only cam/overhead subscribed. The 23:13 test stopped vision/hand for ~2 min. The 20:50 'supervisor ignored vision/hand' was `--no-vision`: supervisor.py does STOP after 500 ms.

- `systemctl --user enable --now vision-node` / `disable --now` / `restart` / `status`; log `/tmp/vision-node.log`. Args in `vision/node.env`.
- While it runs it owns the RealSense, webcam and thermal: stop it before running `calibrate*.py`, `thermal_readout.py` or `vision_node.py --dry`.

- Live view on VNC: the service runs with `--view /dev/shm/vision_view.jpg` (2x2: overhead, webcam, thermal, status; ~10 Hz; hand rate 25 Hz with it on). Open it from a desktop terminal: `cd ~/vision && ~/vision-venv/bin/python viewer.py` (over SSH prefix `WAYLAND_DISPLAY=wayland-0 XDG_RUNTIME_DIR=/run/user/1000 DISPLAY=:0 QT_QPA_PLATFORM=xcb`). The gripper cam is not in the view (not part of vision; B may use it).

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
| C7 calibration (`calibrate.py`) | done Sat 18:00, re-run Sat 20:00 (moved < 4 mm, markers within 0.4 mm): `python calibrate.py 554 400` (tape: W 0→1 = 554 mm, H 0→3 = 400 mm). All 4 markers map within 0.6 mm. Camera still at an angle, not straight down; re-run if it moves |
| C8 tools (`tools.py`) | runs on hardware at 5 Hz (dry run). Ignores blobs off the mat (MAT_MARGIN_MM 40). Heights and parallax use a 3D mat plane fitted from depth at start-up (camera is tilted ~40°; one mat distance gave 38 mm for flat pliers, now ~3 mm). Sat 18:15 test: needle-nose pliers with red/black handles and no green tape are reported as `screwdriver` (one handle only) at (300, 236) mm; tape them green to be `tool3`. HSV ranges still untuned |
| C9 accuracy | open |
| C10 hands (`hands.py`) | written Sat 18:30, run through `vision_node.py`: depth person-edge rule (raised > 40 mm, connected past the 0→1 edge; robot arm on the far side never counts) + MediaPipe Hands 1.3.0 on the overhead colour; side cam + thermal only once the hand-over spot is set. Empty mat: no false hand in 86 s at 10 Hz. **Not yet tested with a real hand** |
| C11 fail-safe | tested Sat 20:21 by unplugging, node running at 29 Hz: table webcam -> last message 0.45 s after the USB disconnect, exit 'side camera stopped'; RealSense -> last message 6 ms before the disconnect, the driver then hangs ~17 s, so `vision_node.py` has a 1.5 s no-frame watchdog (exit code 2, 1.7 s after); thermal SDA wire pulled -> exit 'thermal camera stopped' (stale limit now 1.0 s = 2 missed frames); webcam missing at start-up -> node refuses to start. Restart: systemd user service `vision-node` (`systemd/vision-node.service`, args in `node.env`), Restart=always after 2 s; killing the node -> publishing again ~7 s later (tested Sat 20:23). Output in /tmp/vision-node.log. LIVE since Sat 20:55: enabled at boot, `VISION_ARGS=--host 192.168.10.27`; the broker gets vision/hand 28.9/s (max gap 156 ms over Wi-Fi) and vision/tools 4.5/s. Never put `--dry` back in node.env while enabled (60 log lines/s into RAM). Stop it before calibrate*.py or dry tests (one process owns the cameras) |

## Open items

- Hand-over spot position in the mat frame (from E or measure it) for `vision/hand` zone logic.
- No holders since Sat 5 Dec (`common/holders.json` unused); `tools.py` reports every taped tool on the mat.
- Fixed IPs / Ethernet with E before G2.
- MediaPipe 1.3.0 installs and runs on Python 3.13 (Trixie).
- One process must own the RealSense: run `vision_node.py`, not separate tools/hands scripts.
- `dist_mm` in vision/hand = mat distance from the closest hand point to the arm base (null until `common/arm_base.json` is set); not defined in the contract, nobody reads it yet.

## Current work (Sat 18:45): fusing RealSense + table webcam + thermal for hand detection

- Hand test 1 (RealSense only): hand over the mat detected within ~0.1 s, zone `work`; hand off the mat and the robot arm reaching over the mat correctly NOT counted; no false hand on the empty mat. The user reached in across the 0→3 (top) edge, so the depth person-edge rule (0→1 edge) is still unproven; MediaPipe made the detections. Do not add the 0→3 edge: the robot arm crosses it near marker 3.
- `vision_node.py --dry` prints `hand detail` (which detector fired) after each vision/hand message.
- Table webcam + thermal now sit together on a stand near marker 0 (person's side, "in front of the arm"), looking across the mat at the arm. Webcam now sees all 4 markers (and background people: restrict to the mat). Thermal reads 18–24 °C with no hand.
- `calibrate_side.py` (done Sat 19:30 after moving the webcam: all 4 markers in view; corner error mean 1.4 mm, max 3.1 mm; grid in `calib_side_check.jpg` lines up): RealSense maps all 4 markers' corners to mat mm (`marker_corners.json`), then the webcam's homography is fitted from the corners of the markers it sees (2 are enough) -> `calib_side.json` + `calib_side_check.jpg`. First run failed because someone covered markers 0 and 3 in the RealSense view; re-run with the mat clear.
- Thermal sits on top of the table webcam and now sees the whole mat (hand reads 26–30 °C at this distance; room ~20 °C, so 'warm' = median + 4 °C, not a fixed 30 °C). Mounted upside down: calib_thermal.json maps thermal rows bottom-up (A[1,1] < 0), so fusion is already right; the live view flips its thermal panel by the signs of A. Re-run `calibrate_thermal.py` if the thermal is remounted or turned. `calibrate_thermal.py` (Sat 20:05, 4th run): 82 pairs, 49 inliers, mean 15 px / max 37 px (1 thermal px ~ 24 webcam px) -> `calib_thermal.json` (affine thermal px -> webcam px). Pairs only cover webcam rows 156–277 (far half; the user reached in from the right), and the largest warm blob is often the forearm, not the hand. Good enough to check 'is the webcam hand warm' in webcam-image space (allow ~1 thermal px); do NOT map thermal to mat mm (hand height = big parallax from this low camera). The script refuses to save a run that covers too little of the picture. `thermal_readout.py` = live max temp + blob position. Corrupt frames (median < 0 °C) happen at start-up; skip them.
- Next: (1) ~~run `calibrate_side.py`~~ done; (2) ~~thermal alignment~~ done (rough); (3) fusion written Sat 20:15 in `hands.py` (see its docstring): webcam MediaPipe over the mat (calib_side.json) counts as a hand on its own; thermal (median + 4 °C) is checked inside the webcam hand box (webcam pixels) and reported as `webcam_warm` in `hand detail`; hand-over zone only from overhead positions, an extra webcam hand forces `work`; source = depth / thermal (webcam only) / both. Webcam + thermal are on by default now (not tied to the hand-over spot); `--no-side` / `--no-thermal` turn them off. Empty-mat dry runs: 0 false hands in ~55 s. Loop gives vision/hand at 7.6 Hz (every 2nd RealSense frame at 15 fps; gaps <= 160 ms, supervisor needs < 500 ms). Real-hand test Sat 20:20 (36 s): hand reported in every message, overhead MediaPipe and webcam agreed (source `both` ~95 %), thermal confirmed the webcam hand as warm in ~75 % of frames (2 fps, lags when the hand moves). The depth person-edge rule fired for the first time (hand near marker 0). No 'no hand' gaps were seen: onlookers' hands at the far corner by marker 3 / the arm (inside the 60 mm margin) also count, so keep people away from the mat during the demo. With two MediaPipes + thermal the rate fell to 5.9 Hz. Fixed Sat 20:35: RealSense now 640x480 @ 30 fps (works on the USB 2 cable; `mat.FPS`), webcam MediaPipe and overhead MediaPipe each run in their own thread on the newest frame (each ~40 ms; results older than 0.5 s raise = fail-safe), vision/hand is published on every frame: full node (tools + hands, 3 cameras) measured 28 Hz, gaps median 35 ms / max 70 ms; tools 4.6 Hz. The Hailo HAT is not used: the camera's 30 fps is the limit now, and porting the hand models to Hailo would take hours. Hand test at 29 Hz (Sat 20:40): empty mat 0 false hands, hand detected within ~0.5 s and in every frame after (overhead MediaPipe + webcam + thermal mostly all agree, depth edge rule fired with the hand at marker 0); hands resting just outside the mat edge (within the 60 mm margin) still count; (4) hand-over spot from `common/handover_spot.json` or from the arm's `handover` pose once `common/arm_base.json` (A7) exists.
- Before arm integration: A7 `arm_base.json` (A can use markers 2 and 3, which the arm reaches more easily, plus H = 400 mm), `handover_spot.json` (E), green tape on the pliers (`tool3`).
