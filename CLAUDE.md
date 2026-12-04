# Notes for coding agents

Team Piezo Pizza, KA:IGNITE hackathon, Robotics Challenge. The build plan is the single source of truth: https://claude.ai/artifact/T747uYeHvkMoywu7DhVyWe (PDF in `docs/`).

## Rules

- Each person owns one workstream (A arm, B gripper, C vision, D voice, E safety/orchestrator). Work only in that workstream's folder. Never edit `common/` unless you are E; draft the change for the user to send to E instead.
- Code strictly against `common/topics.md`: topic names, JSON payloads, the mat frame, the fail-safe rules. Do not invent topics.
- Safety: the arm holds still unless `safety/state` is RUN or SLOW and fresh (< 300 ms). Never weaken a fail-safe rule, never add a code path that moves the arm without it.
- AI (speech, detection) only reports what it hears and sees. Plain code decides every move.
- Test alone with `common/fake_bus.py` faking the other workstreams.
- Keep it simple and demo-reliable: build freeze is Sunday 12:00. Gates: G0 Fri 23:00, G1 Sat 12:00, G2 Sat 17:00, G3 Sat 23:00.
- Secrets (ElevenLabs key, Wi-Fi password) go in `.env`, never in the repo.
- Credit every library, model and code we reuse in the README's Credits section (event rule).
