"""ElevenLabs speech-to-text and text-to-speech, with an offline voice as fallback (D2, D7).

Settings come from the repo's .env (see .env.example):
    ELEVENLABS_API_KEY   required for ElevenLabs; without it we use the laptop's voice
    ELEVENLABS_VOICE_ID  optional, default below
    ELEVENLABS_STT_MODEL optional, default scribe_v1
    ELEVENLABS_TTS_MODEL optional, default eleven_flash_v2_5 (lowest latency)
"""

import hashlib
import io
import os
import pathlib
import platform
import shutil
import subprocess
import wave

import numpy as np
import requests

API = "https://api.elevenlabs.io/v1"
SAMPLE_RATE = 16000          # microphone recording rate
TTS_RATE = 22050             # ElevenLabs pcm_22050 output, played with sounddevice
REPO = pathlib.Path(__file__).resolve().parent.parent
CACHE = pathlib.Path(__file__).resolve().parent / ".tts_cache"


def load_env(path=REPO / ".env"):
    """Tiny .env reader (KEY=value lines) so we need no extra package."""
    if not path.exists():
        return
    for line in path.read_text().splitlines():
        line = line.strip()
        if line and not line.startswith("#") and "=" in line:
            key, value = line.split("=", 1)
            os.environ.setdefault(key.strip(), value.strip().strip('"').strip("'"))


load_env()


def _key():
    return os.environ.get("ELEVENLABS_API_KEY", "").strip()


def to_wav(samples, rate=SAMPLE_RATE):
    """int16 mono numpy array -> WAV file bytes."""
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(np.asarray(samples, dtype=np.int16).tobytes())
    return buf.getvalue()


def transcribe(wav_bytes, timeout=10):
    """WAV bytes -> text heard. Raises on network or API errors."""
    if not _key():
        raise RuntimeError("ELEVENLABS_API_KEY missing in .env")
    r = requests.post(
        f"{API}/speech-to-text",
        headers={"xi-api-key": _key()},
        data={"model_id": os.environ.get("ELEVENLABS_STT_MODEL", "scribe_v1"),
              "language_code": "en", "tag_audio_events": "false"},
        files={"file": ("speech.wav", wav_bytes, "audio/wav")},
        timeout=timeout,
    )
    r.raise_for_status()
    return r.json().get("text", "").strip()


def _tts_pcm(text, timeout=10):
    """Text -> raw 16-bit PCM at TTS_RATE from ElevenLabs, cached on disk by text."""
    voice = os.environ.get("ELEVENLABS_VOICE_ID", "JBFqnCBsd6RMkjVDRZzb")
    model = os.environ.get("ELEVENLABS_TTS_MODEL", "eleven_flash_v2_5")
    # English only: the multilingual model otherwise guesses the language of short lines ("Stop!") and
    # reads them with another accent. "en" is in the key so clips made before this aren't reused.
    cached = CACHE / (hashlib.sha1(f"{voice}|{model}|en|{text}".encode()).hexdigest() + ".pcm")
    if cached.exists():
        return cached.read_bytes()
    if not _key():
        raise RuntimeError("ELEVENLABS_API_KEY missing in .env")
    r = requests.post(
        f"{API}/text-to-speech/{voice}",
        params={"output_format": f"pcm_{TTS_RATE}"},
        headers={"xi-api-key": _key(), "Content-Type": "application/json"},
        json={"text": text, "model_id": model, "language_code": "en"},
        timeout=timeout,
    )
    r.raise_for_status()
    CACHE.mkdir(exist_ok=True)
    cached.write_bytes(r.content)
    return r.content


def speak_offline(text):
    """The laptop's own voice: macOS say, Linux espeak, Windows SAPI."""
    system = platform.system()
    if system == "Darwin":
        subprocess.run(["say", text], check=False)
    elif system == "Windows":
        safe = text.replace("'", "''")
        subprocess.run(["powershell", "-Command",
                        "Add-Type -AssemblyName System.Speech; "
                        f"(New-Object System.Speech.Synthesis.SpeechSynthesizer).Speak('{safe}')"],
                       check=False)
    elif shutil.which("espeak-ng") or shutil.which("espeak"):
        subprocess.run([shutil.which("espeak-ng") or shutil.which("espeak"), text], check=False)
    else:
        print(f"(no offline voice) {text}")


def speak(text):
    """Say text out loud and wait until done. ElevenLabs first, laptop voice if that fails.
    Returns "elevenlabs" or "offline"."""
    try:
        import sounddevice as sd  # only here: the voice server needs no audio library
        pcm = _tts_pcm(text)
        sd.play(np.frombuffer(pcm, dtype=np.int16), TTS_RATE)
        sd.wait()
        return "elevenlabs"
    except Exception as e:  # no key, no internet, API error, audio error
        print(f"ElevenLabs voice failed ({e}); using the laptop's voice")
        speak_offline(text)
        return "offline"
