# Piezo Pizza: Workshop Assistant Arm

Team Piezo Pizza's project for the **KA:IGNITE hardware hackathon** (KIT nova, Karlsruhe, 4–6 Dec 2026), Robotics Challenge.

A voice-controlled robot arm that hands you tools on request, handle first, and lets go only when it feels you pull. When you put a tool down anywhere on the bench, it finds the tool and puts it back in its holder.

- **Start here (read first):** https://claude.ai/artifact/ABorjZKA41cYbF2B6YV6wB
- **Your task doc:** [A arm](https://claude.ai/artifact/GAAkVvno4hfbaVpN5C55Gx) · [B gripper](https://claude.ai/artifact/UFgj8UtdSuz3zbrRmrhVLz) · [C perception](https://claude.ai/artifact/MVpSU32Vcx1m5dmB1EgZ29) · [D voice and screen](https://claude.ai/artifact/HeoVM4BgMCLBaEMrXGMwFB) · [E safety, network and bench](https://claude.ai/artifact/7eACBNqpHcgAav3tuDzUwi)
- **Full technical plan (older, reference only):** https://claude.ai/artifact/T747uYeHvkMoywu7DhVyWe
- **Parts list:** https://claude.ai/artifact/MvY7aPLT7DX5bpV1KRd3u6
- **Snapshots in this repo:** [`docs/`](docs/) has Markdown copies of Start Here, A–E and the Parts List (Sat 5 Dec). The claude.ai docs are the ones we edit; these copies can be out of date.
- **Message contract:** [common/topics.md](common/topics.md)

## Workstreams and folders

Each workstream works only in its own folder. Changes to `common/` go through the owner of E.

| WS | Workstream | Folder | Owner |
|---|---|---|---|
| A | Arm and motion | `arm/` | |
| B | Gripper | `gripper/` | |
| C | Perception | `vision/` | |
| D | Voice and screen | `voice/` | |
| E | Safety, power, network, bench | `safety/`, `orchestrator/`, `common/` | |

## Gates

| Gate | When | Pass when |
|---|---|---|
| G0 | Fri 23:00 | Everyone on MQTT, each part works alone |
| G1 | Sat 12:00 | Hand-over by keyboard works 5/5, both stops work |
| G2 | Sat 17:00 | Voice fetch + vision tidy work; hand in work zone stops the arm within 300 ms |
| G3 | Sat 23:00 | Full demo 5 times in a row; backup video recorded |
| Freeze | Sun 12:00 | Code tagged, demo rehearsed twice |

## Quick start

```bash
pip install -r requirements.txt
# Fake the other workstreams while you build yours (the broker runs on the Mac, .10):
python common/fake_bus.py --host <mac-ip> --fake vision safety
```

Run `python common/fake_bus.py --help` for all options.

## Credits

List here every library, model and piece of code we reuse (event rule): NormaCore arm and SDK, ElevenLabs, OpenCV, librealsense, Mosquitto, paho-mqtt, YOLO-World (Ultralytics, AGPL-3.0; `yolov8s-worldv2.pt`) and OpenAI CLIP ViT-B/32 via Hugging Face Transformers + PyTorch for tool recognition on the Mac (`vision/mac/`), …
