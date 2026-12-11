# Level 1 — Engineering Questionnaire Answers

## 1. Language & Routing Approach
Python, using the zero-dependency `AtlasClient` from `sdk/python/atlas_client.py`
(`candidate/atlas.config.json` mode `"command"`, `python3`). The controller reads
the object, destination, platforms and `env.obstacles` dynamically from
`scan_environment()` / `get_object_pose()` every run — no coordinates are
hardcoded. Transit height is computed from the tallest box obstacle
(top + 0.10 m, clamped to 0.30–0.60 m); cylinders are excluded from the
fly-over computation and routed around. The transit itself is a deterministic
waypoint-graph search (Dijkstra) over candidate poses sampled around obstacle
footprints (expanded by clearance) at two heights, plus midpoint offsets.
Every edge is validated before execution with `solve_ik` (seeded from the
parent node's joints, trying up to 4 branches) + swept `check_collision`
`{fromJoints, toJoints}`. Planning happens after the grasp, so the swept
checks include the carried box exactly as the simulator sees it.

## 2. Physical Limits & Swept Collisions
The rule that mattered most: a move that collides (or whose IK fails) is not
just rejected — it increments `collisionCount` / `constraintViolationCount`,
which permanently fails the `noCollisions` / `noConstraintViolations`
criteria. So the controller never executes a move it has not already proven
collision-free with `check_collision`. The second-most important was the
carried box geometry: the box hangs 40 mm below the TCP, so the transit
height must clear obstacle tops by box half-height + margin, not just by the
gripper. The grasp envelope (32 mm XY / 28 mm Z) and the 45 mm safe-release
height set the grasp/release poses: grasp exactly at the measured object
centre, release exactly at the destination centre (z = 0.08 m).

## 3. Fault & Uncertainty Recovery
`soak_test_fault` (seed 77) failed its first grasp with `GRIPPER_SLIP_FAULT`,
exactly as injected. The controller checks `close_gripper()` + `inspect_gripper()`
after every attempt; on slip (or no object held) it calls `open_gripper()`,
re-reads the object pose, and retries (bounded to 3 attempts) — attempt 2
succeeded with grasp quality 0.968. For sensor noise (±10 mm XY, ±0.08 rad
yaw, deterministic per seed) I added no XY bias: grasping at the measured
pose stays inside the 32 mm envelope, and the release uses the noise-free
destination from `scan_environment`, so the final placement error was only
2.05 mm against a 25 mm tolerance.

## 4. Custom Scenario & Verification
Added `candidate/experiments/custom_staggered_walls.json`: source
[0.52, −0.36] / destination [0.44, 0.36], module rotated 0.6 rad, two
staggered walls (tops 0.52 m and 0.46 m) plus a tall outer cylinder
(r = 0.06 m, h = 0.88 m) blocking the +X detour. It passes (2-leg transit
path, 0 collisions, dXY 0.00 mm) — the direct leg at the computed 0.60 m
transit height was rejected by the swept check and the graph routed around
instead. What could still break the solution: an obstacle layout where the
approach from home is blocked and no sampled waypoint clears it (the approach
graph only samples two heights near 0.60–0.65 m), or a wall spanning the full
workspace width with a top above ~0.56 m while both side detours are blocked
(transit height is clamped at 0.60 m, so the box could not clear it).
One detail I verified myself instead of trusting an assistant: I read
`packages/simulation-engine/index.js` and confirmed that a failed
`moveToPose`/`moveJoints` increments the collision/violation counters (which
is why every move is pre-validated), that `createTopDownPose` returns the raw
pose dict rather than an `{ok, data}` wrapper, and that the held object is
rigidly attached via `localOffset` and its Z is snapped to the resting surface
on release — the basis for grasping and releasing exactly at the measured /
destination centres.
