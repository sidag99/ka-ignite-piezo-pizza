# D — Voice and screen

Runs on the laptop (voice) and on the Pi's 7" display (status screen, served from the Mac).

| File | Task | What it does |
|---|---|---|
| `intents.py` | D5 | Fixed word lists → `{"intent", "tool"}`; no match → "Sorry, which tool?" |
| `test_intents.py` | D5 | `python voice/test_intents.py` checks 22 phrasings + 7 rejects |
| `speech.py` | D2, D7 | ElevenLabs speech-to-text / text-to-speech, laptop voice as fallback, TTS cache |
| `check_elevenlabs.py` | D2, D3 | Record 3 s → text; say "Here's the screwdriver" |
| `voice_server.py` | D4–D8 | **Voice in the status page.** Serves `dashboard/`; the page records, the Mac does ElevenLabs speech-to-text + `intents.py` and publishes `voice/intent`; speaks `ui/say` in the page. The key stays on the Mac |
| `voice_app.py` | D4, D6, D7 | Terminal version: push-to-talk (tap SPACE to start/stop), keys 1/2/3/T/D/S/R/H, publishes `voice/intent`, speaks `ui/say` |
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

## Voice in the status page (easiest)

On the Mac, instead of `python3 -m http.server 8000`:

```bash
uvx --with paho-mqtt --with requests --with numpy python voice/voice_server.py
```

Then open **http://localhost:8000** in a browser on the Mac and press **Voice here** (top right). Hold the big button or SPACE, speak, let go. Keys and buttons: 1 screwdriver, 2 cutter, 3 pliers, T tidy, D dance, H home, S stop job, R resume. **M** (or the Pause mic button) pauses the microphone: nothing is recorded and the browser lets go of the mic until you turn it on again; the buttons keep working. What the robot says (`ui/say`) is spoken in that page.

- **Always listen (A):** hands-free. The page hears when someone starts and stops talking and sends each sentence. A command counts only with the wake word **"robot"** ("Robot, cutter please"), so people talking near the bench don't move the arm; **"stop" works without it**. The page is deaf while the robot speaks (and 0.6 s after), so it doesn't hear its own "Here's the cutter". Every sentence goes to ElevenLabs (costs credits); in a loud hall prefer hold-to-talk. Wake words: `WAKE_WORDS` in `intents.py`.
- **Mic from another device:** browsers allow the microphone only on `localhost` or `https`. In Chrome on that device open `chrome://flags/#unsafely-treat-insecure-origin-as-secure`, add `http://192.168.10.27:8000`, relaunch. Without it the buttons still work.
- **Only one place speaks:** press Voice here in one browser only, and don't run `voice_app.py` on the same speakers, or the robot talks twice. The Pi's screen stays silent unless someone presses it there.
- **Commands are live:** a spoken or clicked command really moves the arm. Keep the stop box in hand.
- Tested Sat 5 Dec on a separate test broker: buttons, keys, ElevenLabs round trip from the page's own 48 kHz recorder ("Screwdriver, please." → fetch screwdriver, 0.4 s), `ui/say` spoken in the page. Always-listening wake rules tested the same way ("Pass me the cutter" ignored, "Robot, cutter please" sent, "Stop" sent). Not yet tested with a real voice into the mic.

## Status screen

On the Mac: `voice_server.py` above (or, without voice, `cd voice/dashboard && python3 -m http.server 8000`). On the Pi, full screen:
`chromium-browser --kiosk http://<mac-ip>:8000/`. It needs Mosquitto's WebSocket listener on 9001 (E).
Options: `?broker=<ip>` `?port=9001` `?mat=554x400` (mat size in mm, x by y; 554×400 is the default, from C's calibration) `?voice=1` (voice panel open at start).
Safety shows NO SIGNAL when `safety/state` is older than 1 s.

## Status page, Sun 6 Dec 01:10
- Buttons/keys for all six tools (1-6: screwdriver, cutter, pliers, pencil, lip balm, forceps) and the arm tests
  (U upright, O open jaws, C close jaws, W spin wrist), as on the stop box menu.
- **Cameras** (header button, `?cams=1`): the overhead camera with the Mac detector's boxes (`vision/detections`) and the
  gripper camera with what it sees between the jaws (`gripper/seen`). Its own broker connection, opened only while on,
  so the Pi's screen doesn't take 30 frames a second.
- Gripper panel also shows `gripper/seen` and the piezo pad (`gripper/piezo`: quiet / contact / touched / pressed).
- `voice_server.py` now uses the broker on `localhost` (not `MQTT_HOST`): its link to the Mac's Wi-Fi address died
  silently when the network changed, and buttons "sent" into nothing. A lost link now shows as NOT SENT.
- The mic needs the internet (ElevenLabs speech-to-text). Without it the page says so; use the buttons.
