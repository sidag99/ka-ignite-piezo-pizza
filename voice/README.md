# D — Voice and screen

Runs on the laptop (voice) and on the Pi's 7" display (status screen, served from the Mac).

| File | Task | What it does |
|---|---|---|
| `intents.py` | D5 | Fixed word lists → `{"intent", "tool"}`; no match → "Sorry, which tool?" |
| `test_intents.py` | D5 | `python voice/test_intents.py` checks 22 phrasings + 7 rejects |
| `speech.py` | D2, D7 | ElevenLabs speech-to-text / text-to-speech, laptop voice as fallback, TTS cache |
| `check_elevenlabs.py` | D2, D3 | Record 3 s → text; say "Here's the screwdriver" |
| `voice_app.py` | D4, D6, D7 | Push-to-talk (tap SPACE to start/stop), keys 1/2/3/T/S/R/H, publishes `voice/intent`, speaks `ui/say` |
| `dashboard/index.html` | D8, D10 | Status screen: safety, hand, heard + command, tools on the mat, the arm live in 3D (`arm/joints`), arm, gripper, robot says |

## Setup

```bash
pip install -r voice/requirements.txt
cp .env.example .env   # then fill in ELEVENLABS_API_KEY and MQTT_HOST (the Mac, .10)
python voice/check_elevenlabs.py
python voice/voice_app.py                 # --host <mac-ip> to override .env
python voice/voice_app.py --no-keys --no-mic   # type sentences instead, for testing
```

Keys are read only from the terminal window the app runs in (click it first); no macOS key permission needed.
`--global-keys` gives hold-SPACE-to-talk in every app instead, but needs Accessibility + Input Monitoring.

Speak a `ui/say` by hand (D7 check):

```bash
python -c "import paho.mqtt.publish as p, json, time; p.single('ui/say', json.dumps({'text': \"Here's the screwdriver\", 'ts': time.time()}), hostname='<mac-ip>')"
```

## Status screen

On the Mac: `cd voice/dashboard && python3 -m http.server 8000`. On the Pi, full screen:
`chromium-browser --kiosk http://<mac-ip>:8000/`. It needs Mosquitto's WebSocket listener on 9001 (E).
Options: `?broker=<ip>` `?port=9001` `?mat=600x400` (mat size in mm, x by y; measure and set it).
Safety shows NO SIGNAL when `safety/state` is older than 1 s.
