# Level 3 — Live Prompt-Driven Object Segmentation & Localization

Locates and segments an arbitrary object described in plain English from a
video file **or** a live frame stream, at high FPS on a CPU-only machine.
A slow VLM/LLM does the *semantic grounding* (async, background thread);
a fast local tracker does the *per-frame segmentation* from a binary mask.

## Quick start (under 2 minutes)

```bash
cd candidate/vision
python3 -m venv /tmp/atlas-vision-venv        # or use your own venv
/tmp/atlas-vision-venv/bin/pip install -r requirements.txt
python test_and_benchmark.py                 # all checks + benchmark
```

## Run it

```bash
# Video file, offline mock grounding (no key needed):
python runner.py --prompt "the red rectangle" --video out/sample.mp4 \
  --mock-grounding '{"bbox": [0.094, 0.417, 0.141, 0.104], "color": "red", "confidence": 0.95}'

# Video file, live VLM key (evaluator drops the key in .env, zero code edits):
cp .env.example .env   # then fill VISION_API_URL / VISION_API_KEY / VISION_MODEL
python runner.py --prompt "the red coffee mug near the left edge" --video clip.mp4

# Live sources (same core API: process_frame(frame, timestamp, description)):
python runner.py --prompt "the silver wrench" --live 0            # webcam
python runner.py --prompt "the silver wrench" --live ./frames/    # frame directory

# Live preview window (press q to quit):
python runner.py --prompt "..." --video clip.mp4 --preview
```

Outputs go to `out/`: `tracks.jsonl` (one JSON object per frame) and
`annotated.mp4` (mask overlay, contour, centroid crosshair, orientation
arrow, status badge, FPS counter).

## How it works

| Module | Role |
|---|---|
| `grounder.py` | `VisionGrounder` — async plain-English grounding. Modes: `live` (OpenAI-compatible chat completions or Gemini REST, creds only from `VISION_API_URL` / `VISION_API_KEY` / `VISION_MODEL` env or `.env`), `mock` (canned JSON from `VISION_MOCK_GROUNDING` / `VISION_MOCK_GROUNDING_FILE`), `color` (local colour-word fallback, no key). Grounding runs on a daemon thread; the frame loop is never blocked. |
| `segmenter_tracker.py` | `SegmenterTracker` — seeds an HSV hue+saturation histogram from the grounding box, then per frame: histogram back-projection in a search window → threshold → morphological open/close → largest connected component → geometry computed **directly from the binary mask** (moments centroid, `boundingRect` tight box, `minAreaRect` oriented box, PCA angle from central moments, pixel-count area). Teleport rejection (>30% of frame width in one step), `LOST` after 3 empty frames (area_px = 0, no hallucinated mask), full-frame re-acquisition + throttled re-grounding. A new seed is only kept if it actually explains the current frame, so a stale box cannot corrupt a good model. |
| `runner.py` | `VisionPipeline.process_frame(frame, timestamp_ms, description)` — the single core API for both input modes — plus the CLI. |
| `test_and_benchmark.py` | Geometry unit test + end-to-end clip test + CPU benchmark. |

## Measured results (this machine, 640x480, CPU)

- Geometry unit test (rotated rectangle, exact ground truth): centroid
  error **0.71 px**, area error **0.83%**, orientation error **0.16°**.
- End-to-end synthetic clip (moving red rectangle, 16-frame absence,
  re-entry at a new position, static blue distractor): **37/37 TRACKING**
  while present, **LOST** (area_px = 0) during absence, **30/30 TRACKING**
  after re-entry; max frame-to-frame centroid jump **10.1 px**.
- Benchmark: mean latency **8.83 ms**, p95 **15.57 ms** → **113 FPS**
  (requirement: ≥ 15 FPS).

## Evaluator drop-in (live demo)

1. Copy `.env.example` to `.env`, set `VISION_API_URL`, `VISION_API_KEY`,
   `VISION_MODEL` (e.g. `gpt-4o-mini` or `gemini-2.5-flash`).
2. `python runner.py --prompt "<plain English description>" --video <file>`
   or `--live <camera index | frame directory>`.
3. Read `out/tracks.jsonl` / watch `out/annotated.mp4`.

Known limits (honest): the local tracker is colour-histogram based, so
two same-coloured objects close together can confuse it, and a target
that changes colour drastically under new lighting may need a fresh
grounding; heavy occlusion longer than a few seconds relies on the
re-grounding loop. See `../notes/level-03-answers.md`.
