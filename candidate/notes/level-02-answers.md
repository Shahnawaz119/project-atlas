# Level 2 Engineering Answers

## 1. Black Box Design

I chose a JSON + Markdown + JS-store trio under `candidate/black-box/`:
`handover.json` is the structured source of truth (10 verified facts, 4
outdated/false claims, what changed, code files that matter, next actions, open
questions — every entry carrying a citation to a shift record or source file);
`handover.md` is the human-readable twin of the same content; `store.js`
implements the scaffold's API (`listEntries`, `queryEntries`, `exportHandover`,
`saveEntry`) by reading `handover.json` from disk, with extra entries persisted
to `entries.json` across restarts. JSON was chosen because it is both
machine-queryable (the validator and a fresh AI chat can parse it) and
human-auditable, Markdown because a teammate reads it in 2 minutes, and the
JS store because the repo's own validator imports it directly.

## 2. Contradictions Caught

(a) **"Safe maximum speedScale is 0.80" (REC-02) is false.** The engineer
guessed 0.80 after a 1.2 probe failed, and the record itself says
`verifiedAgainstSource: false`. I checked `packages/robot-model/index.js:110-113`
— `timing.maxSpeedScale` is `1.0` (min 0.05) — and the engine's own error text
says "must be within [0.05, 1]". The optimized controller now runs at 1.0.
(b) **"The Station A gripper failure was an IK inaccuracy — rewrite
`packages/kinematics/index.js`" (Shift Beta) is misdiagnosed.** Shift Beta
never checked the raw trace. REC-06 (`06_raw_fault_trace.json`) shows the retry
grasp landed at dXY = 9.4 mm, well inside the 32 mm grasp radius, and the
failure code was `GRIPPER_SLIP_FAULT` on attempt #1 — fixed by
open + retry with zero kinematics changes. I also verified the third classic
trap: Shift Alpha's "z = 0.36 m clears any barrier" is obsolete because MC-412
replaced the 0.28 m baffle with a 0.42 m barrier.

## 3. Optimization Hypothesis & Result

Hypothesis: the Level 1 controller left its two biggest levers unused — it ran
at `speedScale` 0.7 though the engine allows 1.0, and its "fly over the tallest
box" transit rule put the wrist inside the overhead duct in
`efficiency_corridor` (0/2 passes). I changed three things in
`mission_controller.py`: SPEED 0.7 → 1.0; transit height computed from obstacle
data (fly OVER floor boxes, UNDER overhead boxes, AROUND cylinders); transit
floor 0.30 → 0.22 m when nothing must be cleared. Measured over 2 seeded runs
per scenario (startSeed 100) vs the saved Level 1 baseline: avg `simTime`
6.7980 → 6.0521 s (**−10.97%**), avg `totalJointMovement` 10.891 → 10.6903 rad
(**−1.84%**), path length essentially flat (−0.05%), and the corridor went from
**0/2 FAIL to 2/2 PASS** (6.1201 s, direct 1-leg transit), for 12/12 overall
with 0 collisions and 0 violations. Full table:
`candidate/experiments/OPTIMIZATION_NOTES.md`.

## 4. Trade-Offs & Continuity

The optimization threads a tighter vertical window: the transit floor dropped
0.30 → 0.22 m (carried-box bottom now 0.18 m above the table instead of
0.26 m), and the corridor transit runs between the baffle top (0.28 m) and the
duct bottom (0.62 m) with 0.05 m / 0.11 m margins. I accepted this because the
margins are computed from live obstacle data rather than hardcoded, and every
leg is still swept-collision-checked before execution — a bad leg can never run.
For continuity, I tested the Black Box the way a fresh reader would: running
`exportHandover()` from `store.js` returns the verified facts, the four
debunked claims with their citations (MC-412, REC-02, REC-06), what changed,
and the next actions in one object — enough to answer "what is true, what is
false, and what do I do next?" without opening any raw shift log.
