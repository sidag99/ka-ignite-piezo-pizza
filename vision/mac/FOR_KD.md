# For KD: what's left on the vision side (written Sat 5 Dec 23:45, E)

State right now (all checked live, Sat 23:30–23:45):

- Pi: `cam-server` **started** (not enabled), `vision-node` stopped. Rates: overhead 28–30, side 15–20, thermal
  2, gripper 4.9 /s.
- Mac: `vision_node.py --remote --hand-hz 30 --view /tmp/vision_view.jpg` runs in a restart loop (`nohup bash -c
  'while true; do ...; sleep 2; done'`, log `/tmp/mac-vision-node.log`). `vision/hand` 27.8/s, longest gap
  165 ms. Venv `vision/.venv-hands` (Python 3.12, MediaPipe 1.3.0), model in `vision/models/`.
- Mac: `mac/detector_node.py` runs and names all six items right, also after the items were moved to a new
  layout (0.95–0.98) and with a hand in view. `vision/detections` at ~4.5/s, `gripper/seen` at ~3.5/s.
- The hand detection works: the "hand in work zone" it reported was a real person standing by the arm with a
  hand over the mat's far corner.

**The one thing blocking picks: `vision/tools` still comes from the tape colours.** Live, it calls the pencil
"cutter", the lip balm "tool3" and a cutter handle "screwdriver". The orchestrator would send the arm to the
wrong item. Task 1 fixes this.

---

## Task 1 (must): `tools.py` takes the names and boxes from `vision/detections`

### What the detector sends

`vision/detections`, about 5 times a second (`common/topics.md`):

```json
{"frame_ts": 1796509951.58, "ts": 1796509951.65,
 "boxes": [{"id": "pencil", "conf": 0.96, "x0": 262.3, "y0": 201.9, "x1": 350.3, "y1": 211.8}, ...]}
```

- `x0, y0, x1, y1`: an axis-aligned box in the **640x480 colour frame** of `cam/overhead` (the same pixels as
  `col` in `ToolFinder.find`), padded only by the model, not by me.
- `id`: one of `screwdriver, cutter, tool3, pencil, lip_balm, forceps`; at most one box per id.
- `conf`: how close the crop is to that item's reference photos (0.80–1.0; under 0.80 the box is left out).
- `frame_ts`: the `ts` of the `cam/overhead` frame it came from (Pi clock). `ts`: when the Mac sent it.

### What to change

Add `--tools hsv|mac` to `vision_node.py` (default `mac`). In `mac` mode `ToolFinder.find(col, dep, draw)`
loops over the newest boxes instead of over `COLOURS`, and the rest of today's code stays the same:

1. **Get the boxes.** In `--remote` mode the node already has an MQTT `Feed` (`remote.py`): add
   `"vision/detections"` to `TOPICS` and read it with `feed.latest.get("vision/detections")` (no wait). On the
   Pi (no `--remote`) subscribe with a small paho client the same way. Keep only the newest message.
2. **Too old → nothing.** If the newest detections **arrived** more than 1.0 s ago (time on this machine, not
   `frame_ts`, the clocks differ), return `{"tools": [], "ts": now}`. An empty list is safe: the orchestrator
   says "I can't see it" and the arm doesn't move. Don't reuse old boxes: a moved tool would be picked at its
   old spot.
3. **Mask inside each box.** Cut the box from `col` (clip to the frame, pad 4 px). The mat is white, so the item
   is "what isn't white mat":
   ```python
   roi = col[y0:y1, x0:x1]
   hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
   g = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY).astype(np.int16)
   edge = np.concatenate([g[0], g[-1], g[:, 0], g[:, -1]])     # box border = mostly mat
   bg = int(np.median(edge))
   mask = ((hsv[..., 1] > 60) | (np.abs(g - bg) > 35)).astype(np.uint8) * 255
   mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)        # CLOSE, not OPEN: the pencil is ~8 px wide
   ```
   Take the largest contour, shift it back by `(x0, y0)` to frame pixels, and from there on **use today's code
   unchanged**: `_on_mat`, `minAreaRect`, the depth drop to the mat, the yaw (long axis, 0–180), the drawing.
   - **Tested by E on a live frame (Sat 23:45), all six items: every outline fit the item, including the
     silver forceps lying at a slant and the pencil** (picture: `mac/out/mask_check.jpg`, not committed). The
     forceps fill only 8% of their box (thin and diagonal), so don't judge a mask by its area.
   - If the threshold catches shadows, raise 35; if the forceps break up, lower it.
   - **Fallback** when there's no contour, or its minAreaRect's long side is shorter than half the box's
     diagonal: use the box itself (its centre; yaw 0 if wider than tall, else 90). A rough yaw is better than no
     tool.
4. **Id and conf.** `id` = the box's `id`. `conf` = the box's `conf` (drop `FULL_CONF_AREA_PX` in `mac` mode).
5. **Lay pliers and cutters closed.** Open handles make a V and minAreaRect turns across it.
6. `--tools hsv` keeps today's behaviour, as a fallback if the Mac detector is down.

### How to check it

```bash
cd vision
.venv-hands/bin/python vision_node.py --remote --host localhost --hand-hz 30 --dry --tools mac | grep tools
```

- All six on the mat → six entries with the right ids. Compare each `x_mm, y_mm` with a ruler on the mat, and
  `yaw_deg` by eye: a tool lying along the 0→1 edge is ~0, along 0→3 ~90.
- Stop the detector (`pkill -f detector_node.py`) → within ~1 s `{"tools": []}`.
- Move one item → its x/y follows within ~1 s.

Then stop the restart loop, change it to `--tools mac` (or rely on the default) and start it again.

---

## Task 2 (must before the demo): make the switch-over survive a reboot

At the moment a Pi reboot brings back the **old** setup: `vision-node` is still enabled at boot and
`cam-server` isn't, so the Mac would get no frames. The Mac's node runs from a shell loop that dies with the
terminal or a Mac restart.

1. Pi: `systemctl --user disable vision-node && systemctl --user enable cam-server` (then reboot once and
   check `systemctl --user is-active cam-server` and the rates in `/tmp/cam-server.log`).
2. Mac: start the node from a script in the repo (e.g. `vision/mac/run_vision.sh` with the loop) so anyone can
   restart it, and put it in the demo start-up checklist.
3. Run the switch-over checks from `ALL_ON_MAC.md` and write the results there:
   hand on the mat → STOP; kill the Mac's `vision_node.py` → STOP; pull the Pi's Ethernet → STOP within 0.5 s;
   unplug each camera → STOP. **The supervisor currently runs with `--no-vision`**, so these checks need E to
   restart it without that flag first (ask the user).

## Task 3: the gripper camera vs `gripper_view.py`

Only one program can open a camera. `gripper_view.py` (started 23:21) held the gripper camera, so `cam-server`
sent 0 gripper frames until I stopped the viewer (23:28, with the user's OK). Don't start `gripper_view.py`
while `cam-server` runs. To watch the gripper camera, read `cam/gripper` on the Mac, or change
`gripper_view.py` to subscribe to `cam/gripper` instead of opening the camera.

## Task 4 (small): housekeeping

- Add `.venv-hands/` to `vision/.gitignore` (it isn't ignored yet; the Pi's auto-sync commits only on the Pi,
  but a `git add vision` on the Mac would pick it up).
- `vision/CLAUDE.md` still says the gripper camera was moved to the Mac: it's back on the Pi at its old port
  and streams on `cam/gripper`.
- The table camera rate is 15–20/s, not 30 (the webcam's own MJPEG rate); `ALL_ON_MAC.md` says 30.

---

## Not KD's (for the record)

- **E:** restart the supervisor without `--no-vision` once Task 1 and Task 2's checks are done.
- **E:** teach gripper photos of each item (`detector_node.py teach <id> --cam gripper`, an item held between
  the jaws, 3–5 each) so `gripper/seen` can name what's held.
- **A:** first slow real pick; check `JAW_ACROSS_DEG` in `arm/mat_frame.py` and the grip on the thin items
  (pencil, forceps): the arm node calls a close below 0.20 "nothing in the jaws".

---

## Done (KD, Sat 23:50)

- **Task 1:** `tools.py` `--tools mac` (default) as described: newest `vision/detections`, arrival older than 1 s
  -> `{"tools": []}`, mask inside each box (S > 60 or |grey - border median| > 35, CLOSE), largest contour, the
  old geometry; box fallback when the outline is short. `--tools hsv` keeps the tape colours. Tested on a live
  frame (Pi, dry run): all six ids right (conf 0.92–0.99); pencil yaw 89 and lip balm 2 as laid; the pliers and
  the cutter lay open, so their yaw is rough (lay them closed). Stale/missing detections -> empty list (checked
  with a fake detector). **The Mac's node picks it up after `git pull` and a restart** (`mac/run_vision.sh`).
- **Task 2:** Pi: `cam-server` enabled at boot, `vision-node` disabled (Linger is on, so it starts without a
  login). Not rebooted yet: Claude runs on the Pi; reboot once when convenient and check `systemctl --user
  is-active cam-server`. Mac: `mac/run_vision.sh [start|stop|status]` starts the vision node (`--remote
  --hand-hz 30 --tools mac --view /tmp/vision_view.jpg`) and the detector, each in a 2 s restart loop; `start`
  first kills the old hand-typed loops. **Switch-over checks still open:** they need the supervisor without
  `--no-vision` and someone at the bench (hand, Ethernet, camera unplugs).
- **Task 3:** `gripper_view.py` now shows `cam/gripper` from the broker (Pi VNC or Mac with `--host localhost`)
  and never opens the camera; `--direct` is the old way, only with cam-server stopped. Checked on VNC, 4–5 fps.
- **Task 4:** `.venv-hands/` ignored; gripper camera note, table camera rate (15–20/s) and README fixed.
