# For E (common/ owner) from A, Sun 6 Dec ~09:20

Two small changes A would like in `common/`. A has not edited `common/`.

## 1. `arm/status`: a `reason` on fail

KD's movement notes ask the arm to say why a command failed, so the orchestrator
can speak it and the dashboard can show it. Proposed row in `common/topics.md`:

| `arm/status` | A | 10 Hz + on done | `{"busy": bool, "action", "result": "ok"/"fail"/null, "reason": str/null, "ts"}`: `reason` is a short text on `"fail"` (e.g. `"safety STOP"`, `"no IK solution"`, `"the dance starts only from home or upright"`, `"timeout"`), else null. **Display/speech only**: no program decides a move from it |

Readers that ignore unknown keys (the orchestrator does) keep working. A will
send it only after this row lands.

## 2. `common/handover_spot.json` is stale

The overhead camera was recalibrated after the ~08:30 bump (5de0c61). With the
new calib the hand-over pose lands at about **(164, 323) mm** on the mat;
the file still says (88, 226). Please re-measure and update it.
