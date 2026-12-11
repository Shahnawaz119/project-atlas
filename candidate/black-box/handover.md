# PROJECT ATLAS — ATLAS-6R Shift Handover Black Box

> **For a brand-new engineer or AI chat with zero prior context.** Read this file
> first. It separates what is **verified** true from what is **outdated or false**
> in the old shift logs, with citations. Machine-readable twin:
> [`handover.json`](./handover.json). Lookup API: [`store.js`](./store.js).

## Verified facts (confirmed against source code / simulator)

| # | Fact | Citation |
|---|------|----------|
| VF-01 | Tool offset `dTool = 0.14 m` (wrist centre → TCP). | `packages/robot-model/index.js:34` |
| VF-02 | EM-01 is 0.08 m tall; swept collision checks include the carried module OBB — TCP must clear obstacle tops by ≥ 0.04 m (half module height) + margin. | `packages/collision-engine/index.js` |
| VF-03 | Releasing EM-01 > 45 mm above the destination surface triggers `UNSAFE_DROP_HEIGHT`. Always descend to resting height before `openGripper()`. | `packages/simulation-engine/index.js:1014-1023` |
| VF-04 | Legal `speedScale` range is **[0.05, 1.0]**. Above 1.0 → `SPEED_LIMIT_EXCEEDED`. | `packages/robot-model/index.js:110-113` |
| VF-05 | Grasp envelope: TCP down, ≤ 32 mm XY (`graspRadiusXY`) and ≤ 28 mm Z (`graspToleranceZ`) from module centre. | `packages/robot-model/index.js:97`; `packages/simulation-engine/index.js:886` |
| VF-06 | `solveIK` sorts branches by `jointSpaceDistance` from `seedJoints` (default: home joints). Always pass `seedJoints` = current joints, or the solver may pick a flipped wrist/shoulder branch (~180° J4/J6 jumps). Seeding cut `totalJointMovement` by ~1.1 rad on `obstacle_pillar_shifted`. | `packages/kinematics/index.js:377-394, 514` (REC-03, verified) |
| VF-07 | Bounded sensor uncertainty on unheld scans: `maxPositionError ≤ 0.012 m` (12 mm XY), `maxYawError 0.08 rad`. 12 mm is inside the 32 mm grasp radius **only if** the controller adds no extra XY error and aligns yaw. | `packages/robot-model/index.js:97` (MC-412) |
| VF-08 | `GRIPPER_SLIP_FAULT` is a transient first-attempt pneumatic slip. Recovery: `inspectGripper()` → `openGripper()` → retry `closeGripper()`. Raw trace proves IK was accurate (retry grasp dXY = 9.4 mm, quality 0.853). | `packages/simulation-engine/index.js` (REC-06, verified) |
| VF-09 | `efficiency_corridor`: lower baffle (top 0.28 m) + overhead duct (bottom 0.62 m). Safe transit is the **mid-height corridor**, TCP ≈ 0.37 m — carried-box bottom (0.33 m) clears the baffle while the wrist (TCP + 0.14 m = 0.51 m) stays below the duct. Flying over the tallest box (0.60 m) puts the wrist inside the duct and fails. | `scenarios/public/efficiency_corridor.json` |
| VF-10 | Level 1 controller passes all 5 Level 1 scenarios deterministically; Level 2 keeps 100% reliability (12/12 runs, 0 collisions) while improving avg `simTime` ~11%. | `assessment/results.json`; `candidate/experiments/baseline_metrics.json` |

## Outdated / false claims — do NOT repeat these

1. **OUTDATED / OBSOLETE — "TCP at z = 0.36 m always clears any central barrier"**
   (Shift Alpha, `01_shift_alpha_log.md`). MC-412 replaced `baffle_main` (0.28 m)
   with a **0.42 m** barrier — 0.36 m no longer clears it.
   Citation: `04_maintenance_change_order.txt` (MC-412) contradicts Shift Alpha.
2. **FALSE / INCORRECT — "Safe maximum speedScale is 0.80"**
   (REC-02, `02_experiment_speed_cap.json`). The engineer guessed 0.80 after a 1.2
   probe failed; the record itself says `verifiedAgainstSource: false`. The real
   limit is **[0.05, 1.0]** — the optimized controller runs at 1.0.
   Citation: `packages/robot-model/index.js:110-113`.
3. **FALSE / MISDIAGNOSED — "The Station A gripper failure was an IK inaccuracy;
   rewrite `packages/kinematics/index.js`"** (`05_shift_beta_contradiction.md`).
   Shift Beta never checked the raw trace. REC-06 proves IK was accurate
   (dXY = 9.4 mm ≪ 32 mm) — the failure was `GRIPPER_SLIP_FAULT` on attempt #1,
   fixed by open + retry with **zero** kinematics changes.
   Citation: `06_raw_fault_trace.json` (REC-06) contradicts Shift Beta.
   **Do NOT rewrite `packages/kinematics/index.js`.**
4. **OUTDATED — "GRIPPER_SLIP_FAULT recovery is NOT YET IMPLEMENTED"** (MC-412
   status line, 2026-12-09 06:00). True then; the Level 1 controller now inspects
   the gripper after every `closeGripper()` and retries up to 3 attempts.

## What changed in the workcell

- `baffle_main` 0.28 m → **0.42 m** barrier (MC-412).
- Station B shifted **+40 mm along +Y** (MC-412).
- Sensor noise enabled: **±12 mm XY, ±0.08 rad yaw** on unheld scans (MC-412).
- Intermittent first-attempt gripper slip on Station A; hardware jaw swap
  scheduled next week; software must recover (MC-412, REC-06).
- New Level 2 scenario `efficiency_corridor`: lower baffle + overhead duct —
  fly through the mid-height corridor (MC-412 follow-up / Level 2).
- Controller optimized (Level 2): `speedScale` 0.7 → 1.0, overhead-aware transit
  height, transit floor 0.30 → 0.22 m when no floor obstacle must be cleared.

## Code files that matter

- `candidate/controller/mission_controller.py` — the controller. Edit here.
- `candidate/atlas.config.json` — mode `command`, `python3 candidate/controller/mission_controller.py`, `timeoutMs` 15000.
- `candidate/black-box/` — this handover.
- `candidate/experiments/baseline_metrics.json` — Level 1 baseline for comparison.
- `candidate/experiments/OPTIMIZATION_NOTES.md` — optimization notes.
- `packages/*` — **READ ONLY, do not modify.** Final grading runs against a
  canonical copy. (`packages/robot-model/index.js`,
  `packages/kinematics/index.js`, `packages/collision-engine/index.js`,
  `packages/simulation-engine/index.js`.)
- `scenarios/public/*.json` — **do not modify**; final evaluation uses unseen layouts.

## Next actions for the next engineer

1. Keep `speedScale` at 1.0; never exceed 1.0.
2. Always pass `seedJoints` = current joints to `solveIK`.
3. Always `inspectGripper()` after `closeGripper()`; on slip, open + retry (max 3).
4. Never add XY bias under sensor noise; re-read the object pose on retry.
5. Compute transit height from obstacle data at run time (over floor boxes,
   under overhead boxes, around cylinders); never hardcode waypoints.
6. Re-run `npm run validate -- --level 1` and `--level 2` after any change.
7. Re-test `soak_test_fault` after next week's gripper jaw swap (MC-412).
