"""Watch the Pi while the vision node runs: temperature, CPU clock, throttling, node CPU use, vision/hand rate.

    python pi_monitor.py [minutes] [every_s]      default 10 min, a line every 20 s; also appended to /tmp/pi_monitor.log
"""
import subprocess, sys, time, threading
import paho.mqtt.client as mqtt

MIN = float(sys.argv[1]) if len(sys.argv) > 1 else 10
EVERY = float(sys.argv[2]) if len(sys.argv) > 2 else 20
BROKER = "192.168.10.27"


def sh(*a):
    return subprocess.run(a, capture_output=True, text=True).stdout.strip()


def node_pid():
    return sh("systemctl", "--user", "show", "-p", "MainPID", "--value", "vision-node")


def cpu_ticks(pid):
    try:
        f = open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()
        return int(f[11]) + int(f[12])                       # utime + stime
    except (OSError, IndexError):
        return None


ts, lock = [], threading.Lock()
c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
c.on_message = lambda cl, u, m: (lock.acquire(), ts.append(time.time()), lock.release())
c.connect(BROKER, 1883, 10); c.subscribe("vision/hand"); c.loop_start()
log = open("/tmp/pi_monitor.log", "a", buffering=1)
hz_ticks = int(sh("getconf", "CLK_TCK") or 100)
end = time.time() + MIN * 60
pid = node_pid(); t_prev, c_prev = time.time(), cpu_ticks(pid)
print("time      temp   clock    throttled  node_cpu  hand_hz  max_gap", flush=True)
while time.time() < end:
    time.sleep(EVERY)
    now = time.time()
    temp = sh("vcgencmd", "measure_temp").split("=")[-1]
    clock = int(sh("vcgencmd", "measure_clock", "arm").split("=")[-1]) / 1e9
    thr = sh("vcgencmd", "get_throttled").split("=")[-1]
    p2 = node_pid(); c_now = cpu_ticks(p2)
    cpu = (c_now - c_prev) / hz_ticks / (now - t_prev) * 100 if (p2 == pid and c_now and c_prev) else float("nan")
    pid, c_prev, t_prev = p2, c_now, now
    with lock:
        w = [t for t in ts if now - t < EVERY]; ts[:] = w
    gaps = [b - a for a, b in zip(w, w[1:])]
    line = (f"{time.strftime('%H:%M:%S')}  {temp:>6}  {clock:.1f} GHz  {thr:>9}  {cpu:6.0f} %  {len(w) / EVERY:6.1f}"
            f"  {max(gaps) * 1000 if gaps else float('nan'):5.0f} ms")
    print(line, flush=True); log.write(line + "\n")
c.loop_stop()
