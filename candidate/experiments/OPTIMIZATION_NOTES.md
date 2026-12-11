# Level 2 — Optimization Notes

Controller: `candidate/controller/mission_controller.py` (Python, AtlasClient).
Baseline saved BEFORE optimizing:
`candidate/experiments/baseline_metrics.json`
(`npm run benchmark -- --scenario baseline,obstacle_barrier,obstacle_pillar_shifted,obstacle_inner_block,efficiency_corridor,soak_test_fault --runs 2 --save-baseline`,
startSeed 100, Level 1 controller: `speedScale` 0.7, fly-over-tallest-box transit height, floor 0.30 m).

## Hypothesis

Three bottlenecks diagnosed from the Level 1 baseline:

1. **Speed headroom unused (biggest).** Every move costs 0.15 s dispatch/settle
   overhead + slowest-joint time, and joint time scales ~1/`speedScale`. The
   controller ran at 0.7 while the engine allows up to 1.0. REC-02's "never
   exceed 0.80" was an unverified guess (record says
   `verifiedAgainstSource: false`); the real limit is [0.05, 1.0]
   (`packages/robot-model/index.js:110-113`). Hypothesis: 0.7 → 1.0 cuts
   joint-move time ~30% with zero safety cost, since collision checks,
   grasp envelope and release rules are unchanged.
2. **Wrong transit-height rule (correctness, not just speed).** Level 1 flew
   over the tallest box top. In `efficiency_corridor` the tallest box is the
   overhead duct (top 0.74 m) — flying over it put the wrist (TCP + 0.14 m
   `dTool`) inside the duct, so the scenario FAILED (0/2 in the baseline).
   The workcell actually offers a mid-height corridor: baffle top 0.28 m,
   duct bottom 0.62 m. Hypothesis: compute transit height from obstacle
   data — fly OVER floor-standing boxes, UNDER overhead boxes, AROUND
   cylinders — and the corridor passes with a direct 1-leg transit.
3. **Transit floor too high when nothing must be cleared.** With no floor
   obstacle, the controller still lifted to 0.30 m. The carried box only needs
   TCP ≥ platform top (0.04 m) + box half-height (0.04 m) + margin.
   Hypothesis: lowering the floor to 0.22 m shortens every vertical leg
   (approach hover, lift, descend, retreat) and cuts joint travel on
   `baseline` and `obstacle_pillar_shifted` (the two scenarios whose height
   is set by the floor, not by an obstacle).

Changes made (all in `mission_controller.py`, no `packages/` changes):
- `SPEED 0.7 → 1.0`.
- `transit_height()` rewritten: floor boxes → `top + 0.04 + 0.05`; overhead
  boxes (bottom > 0.10 m) → `bottom − 0.14 (dTool) − 0.03`; cylinders excluded
  (routed around). If the corridor is too tight for both, keep the fly-over
  height and let the Dijkstra graph route around the overhead obstacle in XY
  (every leg is still swept-collision-checked).
- `H_FLOOR 0.30 → 0.22 m`.
- Approach fallback now routes at transit heights instead of hardcoded
  `[0.60, 0.65]` (which would have put the wrist into the duct).

## Before / after (2 seeded runs per scenario, startSeed 100)

| Scenario | simTime before | simTime after | joint before | joint after | pass before | pass after |
|---|---|---|---|---|---|---|
| baseline | 6.3104 s | 5.1729 s | 8.2344 rad | 7.4110 rad | 2/2 | 2/2 |
| obstacle_barrier | 6.8360 s | 5.9135 s | 11.9266 rad | 11.7305 rad | 2/2 | 2/2 |
| obstacle_pillar_shifted | 7.5736 s | 6.3325 s | 11.7350 rad | 10.9821 rad | 2/2 | 2/2 |
| obstacle_inner_block | 7.1848 s | 6.1729 s | 13.0908 rad | 12.8210 rad | 2/2 | 2/2 |
| efficiency_corridor | **FAIL** (5.3473 s partial) | **6.1201 s** | 7.9644 rad (partial) | 9.0014 rad | **0/2** | **2/2** |
| soak_test_fault | 7.5362 s | 6.6006 s | 12.3948 rad | 12.1957 rad | 2/2 | 2/2 |
| **Aggregate** | **6.7980 s** | **6.0521 s** | **10.891 rad** | **10.6903 rad** | **10/12** | **12/12** |

- **simTime: −10.97%** (6.7980 → 6.0521 s). Per-scenario: baseline −18.0%,
  barrier −13.5%, pillar −16.4%, inner block −14.1%, soak −12.4%.
- **totalJointMovement: −1.84%** (10.891 → 10.6903 rad).
- **endEffectorPathLength: −0.05%** (2.4845 → 2.4833 m) — essentially flat.
- **commandCount: 8.5 → 8.83 avg** — not a regression: the baseline's
  corridor runs failed partway with only 7 commands; completing the mission
  takes 9. Command counts on the 5 originally-passing scenarios are
  unchanged (8, 8, 10, 8, 10).
- **Reliability: 100%** — 12/12 runs pass, 0 collisions, 0 limit violations
  in every scenario (including the fault/noise soak test).

Attribution (measured in two steps): SPEED 1.0 + corridor fix alone gave
−9.44% simTime and fixed the corridor (12/12); lowering the floor 0.30 →
0.22 m added the remaining −1.53% simTime and −2.4% joint movement, all of it
on `baseline` (−0.32 s) and `obstacle_pillar_shifted` (−0.31 s).

## Trade-offs accepted

1. **Less clearance margin at the transit floor (0.30 → 0.22 m).** The carried
   box bottom now rides at 0.18 m instead of 0.26 m above the table when no
   floor obstacle must be cleared. Still 0.14 m above the platform tops
   (0.04 m), and every leg is still swept-collision-checked before execution,
   so a bad leg can never run — the planner would route around instead. The
   0.05 m margin above floor-obstacle tops is unchanged.
2. **Full speed (1.0) leaves no speed headroom**, but the limit is a hard
   engine cap, not a safety margin — collision detection, grasp envelope and
   release-height rules are all still enforced by the simulator on every move.
3. **Corridor transit threads a 0.08 m vertical window** (box bottom 0.33 m vs
   baffle top 0.28 m; wrist 0.51 m vs duct bottom 0.62 m). Margins are
   0.05 m / 0.11 m respectively and are computed from live obstacle data, not
   hardcoded — an unseen duct/baffle pair gets its own corridor or the
   planner routes around it in XY.

## Considered and rejected

- **Skipping the post-release retreat move** (~0.3–0.4 s/scenario): leaves the
  gripper hovering 40 mm above the just-placed module. Rejected — poor
  practice for a production cycle, and the gain is small.
- **Single diagonal home → grasp move** (skip the hover): saves one command,
  but the gripper would sweep toward the module at an angle instead of a
  clean vertical approach. Rejected — grasp reliability matters more than
  0.15 s.
