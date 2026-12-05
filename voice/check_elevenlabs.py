"""D2/D3 check: one speech-to-text call and one text-to-speech call.

    python voice/check_elevenlabs.py

Press Enter, say "screwdriver please" within 3 seconds, and it prints what it heard.
Then it says "Here's the screwdriver" through the speakers.
"""

import time

import sounddevice as sd

import speech
from intents import match

SECONDS = 3

input(f"Press Enter, then say 'screwdriver please' ({SECONDS} s)... ")
audio = sd.rec(int(SECONDS * speech.SAMPLE_RATE), samplerate=speech.SAMPLE_RATE,
               channels=1, dtype="int16")
sd.wait()
t = time.time()
text = speech.transcribe(speech.to_wav(audio[:, 0]))
print(f"heard: {text!r}  ({time.time() - t:.2f} s)  -> {match(text)}")

t = time.time()
how = speech.speak("Here's the screwdriver")
print(f"spoke with {how} ({time.time() - t:.2f} s incl. playback)")
