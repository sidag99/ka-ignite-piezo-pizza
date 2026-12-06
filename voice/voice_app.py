"""The robot's ears and voice, on D's laptop (tasks D4, D5, D6, D7).

    python voice/voice_app.py --host <Mac address>

- Tap SPACE, speak, tap SPACE again; the words go to ElevenLabs speech-to-text, the
  matcher in intents.py turns them into a command, and it is published on voice/intent.
  No match -> nothing is sent and the laptop says "Sorry, which tool?".
- Keyboard backup: 1 screwdriver, 2 cutter, 3 tool3, T tidy, D dance, S stop, R resume, H home.
- Every ui/say message is spoken (ElevenLabs, or the laptop's voice when offline).

Key modes:
  (default)       keys are read from this terminal window only; needs no macOS permission.
                  A terminal cannot see a key being released, so SPACE toggles recording.
  --global-keys   hold SPACE to talk, release to send (pynput). Keys work in every app, and
                  macOS must allow the app under Privacy & Security > Accessibility and
                  Input Monitoring.
  --no-keys       type a sentence and press Enter (testing without the mic).
"""

import argparse
import json
import os
import queue
import select
import sys
import threading
import time

import numpy as np
import paho.mqtt.client as mqtt
import sounddevice as sd

import speech
from intents import match

KEYS = {
    "1": ("fetch", "screwdriver"),
    "2": ("fetch", "cutter"),
    "3": ("fetch", "tool3"),
    "t": ("tidy", None),
    "s": ("stop", None),
    "r": ("resume", None),
    "h": ("home", None),
    "d": ("dance", None),
}
SORRY = "Sorry, which tool?"
MIN_SECONDS = 0.3   # shorter recordings are ignored (accidental taps)
MAX_SECONDS = 8     # terminal mode: stop recording by itself after this long


class VoiceApp:
    def __init__(self, client):
        self.client = client
        self.say_queue = queue.Queue()
        self.recording = False
        self.chunks = []
        self.stop_hint = "release SPACE when done"
        self.last_offline_warning = 0.0
        threading.Thread(target=self._speaker, daemon=True).start()

    # --- publishing -------------------------------------------------------
    def publish_intent(self, intent, tool, text):
        payload = {"intent": intent, "tool": tool, "text": text, "ts": time.time()}
        info = self.client.publish("voice/intent", json.dumps(payload))
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            print(f"NOT SENT ({mqtt.error_string(info.rc)}): {intent} {tool or ''}")
            if time.time() - self.last_offline_warning > 5:  # say it once, not once per key
                self.last_offline_warning = time.time()
                self.say("I'm not connected to the robot.")
            return
        print(f"-> voice/intent {intent} {tool or ''}  ({text!r})")

    def handle_text(self, text):
        result = match(text)
        if result is None:
            print(f"no command in {text!r}")
            self.say(SORRY)
        else:
            self.publish_intent(result["intent"], result["tool"], text)

    # --- speaking ---------------------------------------------------------
    def say(self, text):
        self.say_queue.put(text)

    def _speaker(self):
        while True:
            text = self.say_queue.get()
            print(f"saying: {text}")
            speech.speak(text)

    def on_mqtt_message(self, client, userdata, msg):
        try:
            text = json.loads(msg.payload).get("text")
        except (ValueError, AttributeError):
            print(f"bad ui/say payload: {msg.payload!r}")
            return
        if text:
            self.say(str(text))

    # --- microphone -------------------------------------------------------
    def audio_callback(self, indata, frames, t, status):
        if self.recording:
            self.chunks.append(indata[:, 0].copy())

    def start_recording(self):
        if not self.recording:
            self.chunks = []
            self.recording = True
            print(f"listening... ({self.stop_hint})")

    def stop_recording(self):
        if not self.recording:
            return
        self.recording = False
        audio = np.concatenate(self.chunks) if self.chunks else np.zeros(0, np.int16)
        threading.Thread(target=self._recognize, args=(audio,), daemon=True).start()

    def _recognize(self, audio):
        if len(audio) < MIN_SECONDS * speech.SAMPLE_RATE:
            print("too short, ignored")
            return
        t = time.time()
        try:
            text = speech.transcribe(speech.to_wav(audio))
        except Exception as e:
            print(f"speech-to-text failed: {e}")
            self.say("I can't hear right now. Please use the keys.")
            return
        print(f"heard {text!r} in {time.time() - t:.2f} s")
        self.handle_text(text)

    # --- keyboard ---------------------------------------------------------
    def on_press(self, key):
        from pynput import keyboard
        if key == keyboard.Key.space:
            self.start_recording()
            return
        char = getattr(key, "char", None)
        if char and char.lower() in KEYS and not self.recording:
            intent, tool = KEYS[char.lower()]
            self.publish_intent(intent, tool, f"[key {char.upper()}]")

    def on_release(self, key):
        from pynput import keyboard
        if key == keyboard.Key.space:
            self.stop_recording()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default=os.environ.get("MQTT_HOST") or "localhost",
                        help="MQTT broker, the Mac (.10); default MQTT_HOST from .env")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--no-keys", action="store_true", help="no push-to-talk or key commands (typing only)")
    parser.add_argument("--global-keys", action="store_true",
                        help="hold-SPACE push-to-talk read in every app (needs macOS key permissions)")
    parser.add_argument("--no-mic", action="store_true", help="do not open the microphone")
    args = parser.parse_args()

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"voice-d-{os.getpid()}")
    app = VoiceApp(client)

    def on_connect(c, userdata, flags, reason, props):
        print(f"MQTT connected to {args.host}:{args.port} ({reason})")
        c.subscribe("ui/say")

    client.on_connect = on_connect
    client.on_disconnect = lambda c, u, f, reason, p: print(f"MQTT disconnected ({reason}), retrying...")
    client.on_message = app.on_mqtt_message
    client.connect_async(args.host, args.port, keepalive=10)
    client.loop_start()
    for _ in range(30):  # up to 3 s; keeps retrying in the background after that
        if client.is_connected():
            break
        time.sleep(0.1)
    else:
        print(f"WARNING: no broker at {args.host}:{args.port} yet; commands are not sent until it connects")

    stream = None
    if not args.no_mic:
        # The stream stays open; audio is kept only while recording, so no start-up delay.
        stream = sd.InputStream(samplerate=speech.SAMPLE_RATE, channels=1, dtype="int16",
                                callback=app.audio_callback)
        stream.start()

    print("Keys: SPACE talk, 1 screwdriver, 2 cutter, 3 tool3, T tidy, D dance, S stop, R resume, H home."
          if not args.no_keys else "Type a sentence and press Enter to send it through the matcher.")
    print("Ctrl+C quits.")

    try:
        if args.no_keys:
            for line in sys.stdin:
                if line.strip():
                    app.handle_text(line.strip())
            threading.Event().wait()  # stdin closed: keep speaking ui/say
        elif args.global_keys:
            from pynput import keyboard
            listener = keyboard.Listener(on_press=app.on_press, on_release=app.on_release)
            listener.start()
            if getattr(listener, "IS_TRUSTED", True) is False:
                print("WARNING: macOS is blocking key access; run without --global-keys instead.")
            print("Hold SPACE to talk.")
            threading.Event().wait()
        else:
            terminal_keys(app)
    except KeyboardInterrupt:
        pass
    finally:
        if stream:
            stream.stop()
        client.loop_stop()


def terminal_keys(app):
    """Read single keys from this terminal (no Enter, no echo). SPACE starts and stops recording."""
    import termios
    import tty

    if not sys.stdin.isatty():
        sys.exit("No terminal to read keys from: run in a terminal, or use --no-keys.")
    # A terminal sends no key-release, but a held key repeats. So: spaces repeating close
    # together = SPACE is held, and the recording ends when the repeats stop. A lone space
    # = a tap, and the next tap ends the recording.
    REPEAT_GAP = 0.6    # a space this soon after the last one is a key repeat
    RELEASE_GAP = 0.25  # held SPACE: no repeat for this long = released
    app.stop_hint = "release SPACE, or tap it again, when done"
    print("Hold SPACE while you talk (or tap to start, tap to send).")
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    started = last_space = ignore_until = 0.0
    held = False

    def stop():
        nonlocal ignore_until
        app.stop_recording()
        ignore_until = time.time() + 0.3  # swallow leftover repeats

    try:
        tty.setcbreak(fd)  # keys arrive one by one, no echo; Ctrl+C still quits
        while True:
            now = time.time()
            if app.recording and ((held and now - last_space > RELEASE_GAP) or now - started > MAX_SECONDS):
                stop()
            if not select.select([fd], [], [], 0.05)[0]:
                continue
            data = os.read(fd, 1024).decode(errors="ignore")
            if not data:  # terminal closed
                break
            for char in data:
                now = time.time()
                if char == " ":
                    if now < ignore_until:
                        continue
                    if not app.recording:
                        started = last_space = now
                        held = False
                        app.start_recording()
                    elif now - last_space < REPEAT_GAP:
                        held = True
                        last_space = now
                    else:
                        stop()
                elif char.lower() in KEYS and not app.recording:
                    intent, tool = KEYS[char.lower()]
                    app.publish_intent(intent, tool, f"[key {char.upper()}]")
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)


if __name__ == "__main__":
    main()
