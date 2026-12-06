"""The robot's ears and voice in a web page (D4-D8): serves the status screen and does voice for it.

    uvx --with paho-mqtt --with requests --with numpy python voice/voice_server.py

Replaces `python -m http.server 8000` in voice/dashboard. Then open:
    on the Mac:          http://localhost:8000            (the browser lets localhost use the mic)
    the Pi's screen:     http://<Mac address>:8000        (status only, no mic needed)
    another laptop:      http://<Mac address>:8000        mic only after Chrome is told to trust it:
                         chrome://flags/#unsafely-treat-insecure-origin-as-secure -> add http://<Mac address>:8000
Press "Voice here" on the page to talk from it and hear the robot there.

What the page asks of this server (the ElevenLabs key stays here, in .env, never in the page):
    POST /api/listen   WAV of what was said -> ElevenLabs speech-to-text -> intents.match (plain code)
                       -> voice/intent if it is a command. Answers {"heard", "intent", "tool"}.
                       ?wake=1 (always-listening mode): only with the wake word ("robot, ..."), except stop;
                       anything else is ignored quietly ({"ignored": true}).
    POST /api/intent   a button or key: {"intent", "tool"} -> voice/intent (only the contract's values)
    GET  /api/tts?text=...&page=id  ElevenLabs speech as WAV (cached on disk); 503 -> the page uses the browser's
                       voice; 409 -> another page is the speaker, so this one stays quiet (one voice, not several)
    POST /api/speaker  {"page": id}: this page speaks from now on (sent when voice is turned on or used)

Same rule as voice_app.py: AI only turns sound into words; the word lists in intents.py decide the command.
Run either this or voice_app.py for speaking ui/say, not both on the same speakers (it would talk twice).
"""
from __future__ import annotations

import argparse
import json
import os
import time
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import paho.mqtt.client as mqtt

import speech
from intents import has_wake_word, match

DASHBOARD = Path(__file__).resolve().parent / "dashboard"
INTENTS = {"fetch", "tidy", "stop", "resume", "home", "dance",          # common/topics.md, voice/intent
           "upright", "jaw_open", "jaw_close", "wrist_spin"}
TOOLS = {"screwdriver", "cutter", "tool3", "pencil", "lip_balm", "forceps", "clay_ball"}
MAX_AUDIO_BYTES = 4_000_000     # ~20 s of 48 kHz WAV: more is not a command
MAX_TTS_CHARS = 300


class Handler(SimpleHTTPRequestHandler):
    client: mqtt.Client = None   # set in main()
    speaker: str | None = None   # the one page that speaks the robot's lines: the last to turn voice on or use it

    def log_message(self, fmt, *args):            # keep the terminal for commands, not every file served
        if self.path.startswith("/api/"):
            print(time.strftime("%H:%M:%S"), self.address_string(), fmt % args, flush=True)

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")   # the page changes while we build it
        super().end_headers()

    def _json(self, code: int, obj: dict) -> None:
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _body(self) -> bytes:
        n = int(self.headers.get("Content-Length") or 0)
        if n > MAX_AUDIO_BYTES:
            raise ValueError("too long")
        return self.rfile.read(n)

    def _publish(self, intent: str, tool: str | None, text: str) -> bool:
        info = self.client.publish("voice/intent", json.dumps(
            {"intent": intent, "tool": tool, "text": text, "ts": time.time()}))
        ok = info.rc == mqtt.MQTT_ERR_SUCCESS and self.client.is_connected()
        print(f"{'->' if ok else 'NOT SENT'} voice/intent {intent} {tool or ''}  ({text!r})", flush=True)
        return ok

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            body = self._body()
        except ValueError:
            return self._json(413, {"error": "too long"})
        if path == "/api/listen":
            try:
                heard = speech.transcribe(body, timeout=10)
            except Exception as e:                  # no internet, key, quota...: the buttons still work
                print("speech-to-text failed:", e, flush=True)
                return self._json(502, {"error": "speech-to-text failed: use the buttons"})
            result = match(heard)
            wake_needed = "wake=1" in (urlparse(self.path).query or "")
            if wake_needed and not has_wake_word(heard) and (result or {}).get("intent") != "stop":
                print(f"(no wake word) {heard!r}", flush=True)
                return self._json(200, {"heard": heard, "intent": None, "tool": None, "ignored": True})
            if result is None:
                print(f"no command in {heard!r}", flush=True)
                return self._json(200, {"heard": heard, "intent": None, "tool": None})
            sent = self._publish(result["intent"], result["tool"], heard)
            return self._json(200 if sent else 503, {"heard": heard, **result, "sent": sent})
        if path == "/api/speaker":                  # a page with voice on claims the speaker: only one talks
            try:
                page = str(json.loads(body or b"{}").get("page") or "")[:40]
            except ValueError:
                page = ""
            if page and page != Handler.speaker:
                Handler.speaker = page
                print(time.strftime("%H:%M:%S"), "speaker is now page", page, "at", self.address_string(), flush=True)
            return self._json(200, {"speaker": Handler.speaker})
        if path == "/api/intent":
            try:
                msg = json.loads(body or b"{}")
            except ValueError:
                msg = {}
            intent, tool = msg.get("intent"), msg.get("tool")
            if intent not in INTENTS or (intent == "fetch") != (tool in TOOLS) or (tool is not None and tool not in TOOLS):
                return self._json(400, {"error": "not a command in the contract"})
            sent = self._publish(intent, tool, f"[button {intent}{' ' + tool if tool else ''}]")
            return self._json(200 if sent else 503, {"intent": intent, "tool": tool, "sent": sent})
        self._json(404, {"error": "unknown"})

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == "/api/tts":
            q = parse_qs(url.query)
            text = (q.get("text") or [""])[0].strip()[:MAX_TTS_CHARS]
            if not text:
                return self._json(400, {"error": "no text"})
            page = (q.get("page") or [""])[0]
            if page and Handler.speaker and page != Handler.speaker:
                return self._json(409, {"error": "another page is the speaker"})   # that page stays quiet
            try:
                wav = speech.to_wav(speech.np.frombuffer(speech._tts_pcm(text), dtype=speech.np.int16), speech.TTS_RATE)
            except Exception as e:
                print("text-to-speech failed:", e, flush=True)
                return self._json(503, {"error": "text-to-speech failed"})
            self.send_response(200)
            self.send_header("Content-Type", "audio/wav")
            self.send_header("Content-Length", str(len(wav)))
            self.end_headers()
            self.wfile.write(wav)
            return
        if url.path == "/api/health":
            return self._json(200, {"mqtt": self.client.is_connected(), "elevenlabs_key": bool(speech._key())})
        super().do_GET()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    # localhost, not MQTT_HOST from .env: this runs on the Mac next to the broker, and a connection to the Mac's
    # own Wi-Fi address died silently when the Wi-Fi dropped (Sun 6 Dec 01:00: buttons "sent" but nothing arrived).
    ap.add_argument("--host", default="localhost", help="MQTT broker (default: localhost, the broker on this Mac)")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--http", type=int, default=8000, help="web port")
    args = ap.parse_args()

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"voice-server-{os.getpid()}")
    client.on_connect = lambda c, u, f, rc, p: print("MQTT", "connected" if rc == 0 else f"refused ({rc})", flush=True)
    client.on_disconnect = lambda c, u, f, rc, p: print("MQTT disconnected:", rc, "(reconnecting)", flush=True)
    client.connect_async(args.host, args.port, keepalive=10)   # a dead link is noticed within ~15 s
    client.loop_start()
    Handler.client = client
    server = None
    for port in (args.http, 8080, 8081, 8082):     # the old `python3 -m http.server 8000` may still hold 8000
        try:
            server = ThreadingHTTPServer(("0.0.0.0", port), partial(Handler, directory=str(DASHBOARD)))
            break
        except OSError:
            print(f"port {port} is taken (the old `python3 -m http.server`?), trying the next", flush=True)
    if server is None:
        client.loop_stop()
        raise SystemExit("No free port: stop the old server (kill $(lsof -t -iTCP:8000 -sTCP:LISTEN)) and start this again.")
    args.http = server.server_address[1]
    print(f"voice server on http://localhost:{args.http} (broker {args.host}:{args.port}); "
          f"ElevenLabs key {'found' if speech._key() else 'MISSING: only buttons and the browser voice'}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        client.loop_stop()


if __name__ == "__main__":
    main()
