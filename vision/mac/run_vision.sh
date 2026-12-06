#!/usr/bin/env bash
# All vision on the Mac (mac/ALL_ON_MAC.md): the hand + tools node and the tool detector, each restarted 2 s after
# any exit (a fail-safe exit when frames stop, a crash), like systemd does on the Pi.
#
#   vision/mac/run_vision.sh          start both in the background (logs below); safe to run again: restarts them
#   vision/mac/run_vision.sh stop     stop both
#   vision/mac/run_vision.sh status   are they running, last log lines
#
# Logs: /tmp/mac-vision-node.log (hands + tools), /tmp/mac-detector.log (tool names),
# /tmp/mac-handover-hand.log (hand under the tool at the hand-over), /tmp/mac-jaw-aim.log (gripper/aim). Live picture:
#   cd vision && .venv-hands/bin/python viewer.py /tmp/vision_view.jpg
# Needs: the Pi's cam-server running, the broker on this Mac, vision/.venv-hands (MediaPipe) and
# vision/mac/.venv (YOLO-World + CLIP), both set up as in ALL_ON_MAC.md / README.md.
set -u
MAC="$(cd "$(dirname "$0")" && pwd)"
VISION="$(dirname "$MAC")"
PIDS=/tmp/piezo-mac-vision.pids

stop() {
    if [ -f "$PIDS" ]; then
        while read -r pid; do kill "$pid" 2>/dev/null; done < "$PIDS"
        rm -f "$PIDS"
    fi
    pkill -f "vision_node.py --remote" 2>/dev/null
    pkill -f "detector_node.py --host" 2>/dev/null
    pkill -f "handover_hand.py --host" 2>/dev/null
    pkill -f "jaw_aim.py --host" 2>/dev/null
    return 0
}

loop() {   # loop <dir> <log> <command...>
    local dir=$1 log=$2; shift 2
    ( cd "$dir" || exit 1
      while true; do
          echo "=== start $(date '+%H:%M:%S')" >> "$log"
          "$@" >> "$log" 2>&1
          echo "=== exited with $? at $(date '+%H:%M:%S'), restarting in 2 s" >> "$log"
          sleep 2
      done ) &
    echo $! >> "$PIDS"
}

case "${1:-start}" in
    stop)
        stop; echo "stopped" ;;
    status)
        pgrep -fl "vision_node.py --remote" || echo "vision node: NOT running"
        pgrep -fl "detector_node.py --host" || echo "detector: NOT running"
        pgrep -fl "handover_hand.py --host" || echo "hand-over hand: NOT running"
        pgrep -fl "jaw_aim.py --host" || echo "jaw aim: NOT running"
        echo "--- /tmp/mac-handover-hand.log"; grep -v "^[WEI]0000" /tmp/mac-handover-hand.log 2>/dev/null | tail -n 3
        echo "--- /tmp/mac-vision-node.log"; tail -n 3 /tmp/mac-vision-node.log 2>/dev/null
        echo "--- /tmp/mac-detector.log"; tail -n 3 /tmp/mac-detector.log 2>/dev/null ;;
    start)
        stop
        loop "$VISION" /tmp/mac-vision-node.log \
            "$VISION/.venv-hands/bin/python" -u vision_node.py --remote --host localhost --hand-hz 30 --tools mac \
            --view /tmp/vision_view.jpg
        # Offline: the models are already cached; without this the start-up "check for a newer model" call to
        # Hugging Face can fail (venue Wi-Fi, no internet) and the detector exits before it loads anything.
        loop "$MAC" /tmp/mac-detector.log env HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
            "$MAC/.venv/bin/python" -u detector_node.py --host localhost
        # a hand under the tool held out (gripper + overhead + side cameras) -> handover/hand: the orchestrator lets go
        loop "$VISION" /tmp/mac-handover-hand.log \
            "$VISION/.venv-hands/bin/python" -u mac/handover_hand.py --host localhost
        # where the tool sits between the open jaws (gripper camera) -> gripper/aim: pick_at centres on it
        loop "$MAC" /tmp/mac-jaw-aim.log "$MAC/.venv/bin/python" -u jaw_aim.py --host localhost
        echo "started: hands + tools (/tmp/mac-vision-node.log), detector (/tmp/mac-detector.log)," \
             "hand-over hand (/tmp/mac-handover-hand.log), jaw aim (/tmp/mac-jaw-aim.log)"
        echo "check:   $0 status" ;;
    *)
        echo "usage: $0 [start|stop|status]"; exit 2 ;;
esac
