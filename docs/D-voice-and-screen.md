# KA:IGNITE — Piezo Pizza · D: Voice and screen

Dec 4, 2026 · @Siddharth Agarwal

## Your job

Be the robot's ears, voice and face. A person says "cutter, please"; your code turns that into a fixed command. When the robot has something to say, you speak it. And you build the status screen the judges watch during the demo.

**Your parts:** your laptop, the speakers, the 7" touch display. (Our microphone board is analog and can't plug into a computer directly, so use the laptop's microphone.)

**Your folder:** `voice/`

**You work with:** E (they receive your commands and send you text to speak). Everyone's messages show up on your screen.

## Tonight, before G0 (Fri 23:00)

### D1 · Get your laptop on both networks

**Do:** connect your laptop to our router (E sets it up) and keep internet access for ElevenLabs. Ask E which way works (our router may share the venue internet; otherwise use a USB Ethernet adapter for our router and venue Wi-Fi for internet).

**Done when:** `python common/fake_bus.py --listen --host <Mac address>` shows messages, and a web page loads.

- [x] D1 done

### D2 · ElevenLabs works

**Do:** create an ElevenLabs account, make an API key, put it in a `.env` file (never in the repo). Make one speech-to-text call and one text-to-speech call from Python.

**Done when:** you record "screwdriver please" and get the text back; you send "Here's the screwdriver" and hear it.

- [x] D2 done

### D3 · Speakers on

**Do:** plug the Hama speakers in (USB for power, the audio jack into the laptop).

**Done when:** the ElevenLabs voice plays through them.

- [x] D3 done

Note: the Hama speakers are not used; the Mac's built-in speakers are loud enough.

## Before G1 (Sat 12:00)

### D4 · Push-to-talk

**Do:** while the space bar is held, record from the laptop's microphone; on release, send the recording to ElevenLabs speech-to-text.

**Done when:** holding space and speaking prints the right words.

- [x] D4 done

### D5 · Words to commands (plain code, no AI deciding)

**Do:** match the words against fixed lists and publish on `voice/intent` (format in `common/topics.md`):

| Words heard (examples) | Command sent |
| --- | --- |
| screwdriver, driver | fetch, tool `screwdriver` |
| cutter, side cutter, snips | fetch, tool `cutter` |
| pliers (or whatever tool 3 is) | fetch, tool `tool3` |
| tidy up, put it back, clean up | tidy |
| stop, wait, hold | stop |
| go on, continue, resume | resume |

No match → send nothing and say "Sorry, which tool?".

**Done when:** 10 different phrasings each give the right command.

- [ ] D5 done

### D6 · Keyboard backup

**Do:** keys 1, 2, 3 fetch the three tools, T = tidy, S = stop, R = resume. They send the same `voice/intent` messages.

**Done when:** every key sends the right message (check with `fake_bus.py --listen`).

- [x] D6 done

**At G1:** E uses your keyboard backup to drive the first hand-over test.

## Before G2 (Sat 17:00)

### D7 · Speak what the robot says

**Do:** listen on `ui/say` and speak each message with ElevenLabs. If the internet is down, fall back to the laptop's built-in voice.

**Done when:** a `ui/say` message you publish by hand (ask your Claude for a one-line command) is spoken out loud.

- [x] D7 done

### D8 · Status screen

**Do:**

1. Plug the 7" display into the Pi (C's Pi; micro-HDMI cable, plus its USB cable for touch and power). Stand it at the bench edge facing the audience. Serve your page from the Mac and open it full screen in the Pi's browser.
2. Your page reads messages from the broker on the Mac through its WebSocket port (9001; E turns it on).
3. Build a simple web page that shows: the words heard, the command, the safety state in big letters (RUN / SLOW / STOP, word + colour), the tools seen on a small map of the mat, and what the arm is doing.

**Done when:** running `fake_bus.py --fake all` and typing `stop`, `hand`, `fetch cutter` changes the screen live.

- [ ] D8 done

### D9 · Noise test

**Do:** in the hall at normal noise, give 20 spoken commands.

**Done when:** at least 18 are right and none picks the wrong tool. If not: speak closer, add more word variants, or plan to use the keyboard in the demo.

- [ ] D9 done

**At G2:** saying "cutter, please" makes the arm fetch it; the screen shows everything live.

### D10 · Extra: the arm on a laptop screen (after G2, only if it stays simple)

**Do:** on a laptop facing the judges, open Station's web page from the Mac (`http://<Mac address>:8889`) full screen next to your status page. It already shows the arm and its joints live, so this needs no code. Ask A to check Station allows connections from other computers (it was started with `--web`). If Station's page has no 3D view of the arm, stop there: a self-built 3D arm (three.js with the arm model from the IK API) is half a day of work, so only try it after G3.

**Done when:** moving the arm makes the picture on the laptop move with it.

**Status (Sat 5 Dec 20:05):** done on the status screen itself: "The arm, live" draws the arm in 3D from `arm/joints` (sent by `arm/arm_node.py` at 10 Hz). Station's page stays on the Mac only: opened to the network it could move the arm past the stop box. Not yet seen on the Pi's screen.

- [ ] D10 done

**Extra if time:** local speech-to-text (whisper.cpp) so voice works without internet.
