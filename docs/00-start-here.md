# KA:IGNITE — Piezo Pizza: Start Here

Dec 4, 2026 · @Siddharth Agarwal

Read this page first (3 minutes). Then open only your own task doc and work through it top to bottom.

## How to use these docs

We are building a robot arm that hands you a tool when you ask for it and puts it back when you set it down. Each of us builds one piece, alone, and we connect the pieces at fixed times.

1. **Pick your letter** (A, B, C, or D+E) in the table below and write your name next to it.
2. **Open only your task doc.** It lists your parts and your tasks in order. You don't need to read anyone else's.
3. **Do the tasks top to bottom.** Each task says what to do, how, and how you know it's done. Tick its box when it's done.
4. **At each meeting time, stop and come to the bench**, even if you're not finished. We test the pieces together, then go back to work.
5. **Need something from someone else?** Your doc names who. Ask them directly; don't do their task.

The full technical plan is in the [Build Plan](https://claude.ai/artifact/T747uYeHvkMoywu7DhVyWe) if you want the big picture, but it's older: where it differs, this page and your task doc are right. What we actually have is in the Parts List: https://claude.ai/artifact/MvY7aPLT7DX5bpV1KRd3u6

## Who does what

Write your name in the Name column, then open your task doc.

| Letter | Piece | Name | In one line | Task doc |
| --- | --- | --- | --- | --- |
| A | Arm and motion |  | Makes the arm move from code: pick, hold out, put back | [A: Arm and motion](https://claude.ai/artifact/GAAkVvno4hfbaVpN5C55Gx) |
| B | Gripper |  | Designs, prints and builds the gripper; runs the 3D printer for everyone | [B: Gripper](https://claude.ai/artifact/UFgj8UtdSuz3zbrRmrhVLz) |
| C | Perception |  | Cameras: finds tools on the mat and spots hands | [C: Perception](https://claude.ai/artifact/MVpSU32Vcx1m5dmB1EgZ29) |
| D | Voice and screen |  | Same person as E. Turns speech into commands, speaks replies, builds the status screen | [D: Voice and screen](https://claude.ai/artifact/HeoVM4BgMCLBaEMrXGMwFB) |
| E | Safety, network and bench |  | Same person as D. Network, stop button, safety code, bench, runs the meetings | [E: Safety, network and bench](https://claude.ai/artifact/7eACBNqpHcgAav3tuDzUwi) |

**We are 4.** One person does both D and E and follows the combined order at the top of the E doc (network first tonight). Tonight A and B build the arm together first (task A2 and B0).

**Things only one person does** (so nobody does them twice): router and shared files → E · 3D printer → B · the arm's schedule → A · markers on the mat → C · ElevenLabs key → D.

**Our computers** (we have one Raspberry Pi):

| Computer | Address | Runs |
| --- | --- | --- |
| Siddharth's Mac | .10 | The arm (Station), message hub, safety code, demo brain, gripper code (A, B, E) |
| The Pi | .11 | Cameras and thermal camera (C), motion sensor if needed (B), status screen (D) |
| D's laptop | .12 | Voice and speakers (D) |
| Stop box (Pico) | .13 | The stop button (E) |

The Mac must stay awake and on its charger all weekend.

## When we meet

Four short meetings at the bench. At each one we check that the pieces work together; if something fails, we fix that before anything new.

| Meeting | Time | What must work |
| --- | --- | --- |
| G0 | Fri 23:00 | The arm is assembled and moves; everyone's laptop or Pi is on our network; each piece works on its own |
| G1 | Sat 12:00 | Press a key: the arm fetches the screwdriver and lets go when you pull it |
| G2 | Sat 17:00 | Say "cutter, please" and it works; drop a tool on the mat and it goes back; a hand in the way stops the arm |
| G3 | Sat 23:00 | The whole demo works 5 times in a row; we film a backup video |
| Freeze | Sun 12:00 | Hands off. Demos 13:30–15:00 |

If you finish your tasks early, help whoever is behind before the next meeting.

## Rules for everyone

- Code only in your own folder of the repo `ka-ignite-piezo-pizza`. The shared folder `common/` belongs to E.
- Use the message names in `common/topics.md` exactly. Need a new one? Ask E.
- Never make the arm move without the safety check. The arm must stop when told to.
- Secrets (API keys, passwords) go in `.env`, never in the repo.
- Write down any code or model you reuse in the README's Credits list (event rule).

## Using Claude

Export your task doc (doc name → Export → PDF or Markdown) and give it to your Claude together with `common/topics.md` and this message:

```
I'm on team Piezo Pizza at the KA:IGNITE hackathon. Attached is my task doc and our message contract. Help me do my tasks in order, one at a time. For each task, tell me exactly what to do, wait until I confirm the "Done when" check, then move on. Only write code in my folder and only use the message names in the contract.
```
