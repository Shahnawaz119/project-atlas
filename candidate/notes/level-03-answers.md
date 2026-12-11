# Level 3 Engineering Answers

## 1. Hybrid Architecture & Sampling Rate
Slow VLM grounding and the fast frame loop are fully decoupled: `VisionGrounder.ground_async`
runs the API/mock call on a daemon background thread and delivers the seed box/colour through a
callback, while `VisionPipeline.process_frame` (HSV histogram back-projection + morphology +
mask geometry) runs synchronously every frame and never waits for the VLM. Grounding is
requested once at startup and again only while the tracker is lost/re-acquiring, throttled to
at most once per 5 s, and a request already in flight is never duplicated. Measured on CPU at
640x480: mean per-frame latency 8.83 ms, p95 15.57 ms, i.e. ~113 FPS sustained — well above
the 15 FPS requirement.

## 2. Mask Image Processing
Each frame's back-projection is thresholded into a binary mask, cleaned with morphological
open (3x3, removes specks) and close (5x5, fills holes), then reduced to the largest
connected component. All geometry is computed directly from that cleaned mask, never copied
from a VLM box: centroid from image moments, tight axis-aligned box from `boundingRect`,
oriented box from `minAreaRect`, principal-axis angle from central moments (PCA), area from a
pixel count, plus frame-to-frame displacement/velocity. Verified against exact ground truth
on a synthetic rotated rectangle: centroid error 0.71 px, area error 0.83%, orientation
error 0.16 degrees.

## 3. Failure & Re-Acquisition Handling
A mask is only reported when a connected component above a minimum area is actually found;
otherwise the frame reports area_px = 0 and centroid null, so absence is never hallucinated
into a mask. A centroid jump larger than 30% of the frame width in one step is rejected as an
impossible teleport (mask discarded, status REACQUIRING). After 3 consecutive empty frames
the status becomes LOST; recovery uses full-frame back-projection plus a throttled async
re-grounding request, and a new seed is only accepted if it actually explains the current
frame (a stale box cannot corrupt a good model). The end-to-end test proves the cycle:
TRACKING (37/37 frames) → LOST during a 16-frame absence → TRACKING again (30/30) after
re-entry at a new position.

## 4. Live API Readiness
The evaluator copies `.env.example` to `.env`, sets `VISION_API_URL`, `VISION_API_KEY` and
`VISION_MODEL`, and runs `python runner.py --prompt "<plain English>" --video <file>` or
`--live <camera index | frame directory>` — zero code edits; the same `process_frame` core
serves both input modes. The main remaining edge case is the colour-histogram tracker itself:
two nearby objects of the same colour can confuse it, and a target whose colour shifts
strongly under new lighting (or a same-coloured distractor, as in the test clip's blue circle
— correctly ignored) may need a fresh grounding; long occlusions depend on the re-grounding
loop rather than on mask memory.
