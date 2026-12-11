"""Verification + FPS benchmark for the Level 3 vision pipeline.

Run:  python test_and_benchmark.py            (uses the venv python)
       python test_and_benchmark.py --keep     (keep generated sample video)

Three checks:
  1. Mask-geometry unit test — synthetic rotated rectangle: computed
     centroid / area / principal-axis angle vs exact ground truth.
  2. End-to-end test — synthetic 90-frame clip (moving red rectangle,
     16-frame absence, re-entry at a new position, static blue distractor):
     asserts the status sequence goes TRACKING -> LOST -> TRACKING again,
     LOST frames report area_px == 0, and every tracks.jsonl row carries
     all required fields. Produces out/tracks.jsonl + out/annotated.mp4.
  3. CPU benchmark — per-frame latency over the clip: mean, p95, FPS.
     Pass requires sustained >= 15 FPS at 640x480.

Exit code 0 = all checks pass.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from segmenter_tracker import clean_mask, extract_geometry  # noqa: E402

W, H = 640, 480
FPS = 30
OUT = os.path.join(HERE, "out")
SAMPLE = os.path.join(OUT, "sample.mp4")

FAILURES = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f" — {detail}" if detail else ""))
    if not ok:
        FAILURES.append(name)


# ---------------------------------------------------------------------------
# 1. Mask-geometry unit test (synthetic rotated rectangle, exact GT)
# ---------------------------------------------------------------------------
def test_geometry() -> None:
    print("== 1. Mask-geometry unit test ==")
    cx, cy, rw, rh, angle_deg = 320.0, 240.0, 160.0, 60.0, 30.0
    rect = ((cx, cy), (rw, rh), angle_deg)
    pts = cv2.boxPoints(rect).astype(np.float32)
    mask = np.zeros((H, W), dtype=np.uint8)
    cv2.fillPoly(mask, [pts.astype(np.int32)], 255)

    cleaned, area, _ = clean_mask(mask)
    geo = extract_geometry(cleaned)
    assert geo is not None

    gt_area = cv2.contourArea(pts)  # exact polygon area
    # PCA angle: principal axis = long side of the rectangle.
    err_c = math.hypot(geo.centroid_px[0] - cx, geo.centroid_px[1] - cy)
    err_a = abs(geo.area_px - gt_area) / gt_area * 100.0
    err_o = abs(((geo.orientation_deg - angle_deg + 90) % 180) - 90)
    print(f"     centroid err={err_c:.2f}px  area err={err_a:.2f}%  "
          f"angle got={geo.orientation_deg:.2f} deg (GT {angle_deg})")
    check("centroid within 1.0 px", err_c <= 1.0, f"err={err_c:.2f}px")
    check("area within 3% of exact polygon area", err_a <= 3.0, f"err={err_a:.2f}%")
    check("orientation within 2 deg", err_o <= 2.0, f"err={err_o:.2f} deg")
    check("tight bbox sane", geo.bbox[2] > rw * 0.8 and geo.bbox[3] > rh * 0.8,
          f"bbox={geo.bbox}")


# ---------------------------------------------------------------------------
# 2. Synthetic clip generator + end-to-end test
# ---------------------------------------------------------------------------
def make_sample_video() -> None:
    os.makedirs(OUT, exist_ok=True)
    writer = cv2.VideoWriter(SAMPLE, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    for i in range(90):
        frame = np.full((H, W, 3), 210, dtype=np.uint8)  # light-grey table
        # Static blue distractor (must NOT be tracked).
        cv2.circle(frame, (520, 90), 34, (255, 120, 0), -1)
        if i < 40:  # object present, moving right
            x = int(60 + 340 * i / 39)
            cv2.rectangle(frame, (x, 200), (x + 90, 250), (0, 0, 255), -1)
        elif i < 56:  # absence / occlusion segment — object gone
            pass
        else:  # re-enters at a new position, keeps moving right
            x = int(300 + 120 * (i - 56) / 33)
            cv2.rectangle(frame, (x, 300), (x + 90, 350), (0, 0, 255), -1)
        writer.write(frame)
    writer.release()


def test_end_to_end() -> None:
    print("== 2. End-to-end test (sample clip, mock grounding) ==")
    make_sample_video()
    mock = json.dumps({"bbox": [60 / W, 200 / H, 90 / W, 50 / H],
                       "color": "red", "confidence": 0.95,
                       "notes": "mock grounding, frame 0"})
    cmd = [sys.executable, os.path.join(HERE, "runner.py"),
           "--prompt", "the red rectangle",
           "--video", SAMPLE, "--out", OUT, "--mock-grounding", mock]
    proc = subprocess.run(cmd, capture_output=True, text=True, cwd=HERE)
    print(proc.stdout.strip().splitlines()[-1] if proc.stdout else proc.stderr[-500:])
    check("runner exit code 0", proc.returncode == 0, proc.stderr[-300:] if proc.returncode else "")

    tracks_path = os.path.join(OUT, "tracks.jsonl")
    rows = [json.loads(l) for l in open(tracks_path, encoding="utf-8") if l.strip()]
    check("90 tracks rows", len(rows) == 90, f"got {len(rows)}")
    required = {"frame_idx", "timestamp_ms", "status", "centroid_px", "centroid_norm",
                "bbox", "orientation_deg", "area_px", "area_pct", "fps_instant",
                "vlm_sync_age_ms"}
    check("all required fields present", all(required <= set(r) for r in rows))

    seq = [r["status"] for r in rows]
    # Frames 3..39 should be TRACKING (first frames may still be seeding).
    track_early = sum(s == "TRACKING" for s in seq[3:40])
    check("TRACKING while object present (frames 3-39)",
          track_early >= 30, f"{track_early}/37")
    # Absence segment must reach LOST with area_px == 0.
    lost_absent = [i for i in range(40, 56) if seq[i] == "LOST"]
    check("LOST during absence (frames 40-55)", len(lost_absent) >= 8,
          f"LOST frames: {lost_absent}")
    check("LOST frames report area_px == 0",
          all(rows[i]["area_px"] == 0 and rows[i]["centroid_px"] is None for i in lost_absent))
    # Re-entry must be re-acquired.
    track_late = sum(s == "TRACKING" for s in seq[60:90])
    check("TRACKING again after re-entry (frames 60-89)",
          track_late >= 25, f"{track_late}/30")
    # No teleport: consecutive TRACKING centroids never jump > 192 px.
    jumps = []
    for a, b in zip(rows, rows[1:]):
        if a["status"] == "TRACKING" and b["status"] == "TRACKING":
            jumps.append(math.hypot(b["centroid_px"][0] - a["centroid_px"][0],
                                    b["centroid_px"][1] - a["centroid_px"][1]))
    check("no centroid teleport (>192 px) between TRACKING frames",
          all(j <= 192 for j in jumps), f"max jump={max(jumps):.1f}px" if jumps else "n/a")
    check("annotated.mp4 exists",
          os.path.isfile(os.path.join(OUT, "annotated.mp4")))


# ---------------------------------------------------------------------------
# 3. CPU benchmark
# ---------------------------------------------------------------------------
def test_benchmark() -> None:
    print("== 3. CPU sampling-rate benchmark ==")
    from runner import VisionPipeline
    from grounder import VisionGrounder

    mock = json.dumps({"bbox": [60 / W, 200 / H, 90 / W, 50 / H],
                       "color": "red", "confidence": 0.95, "notes": "mock"})
    pipeline = VisionPipeline("the red rectangle",
                              grounder=VisionGrounder(mock_json=mock))
    cap = cv2.VideoCapture(SAMPLE)
    latencies = []
    n = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t0 = time.perf_counter()
        pipeline.process_frame(frame, n * 1000.0 / FPS)
        latencies.append((time.perf_counter() - t0) * 1000.0)
        n += 1
    cap.release()
    latencies.sort()
    mean_ms = sum(latencies) / len(latencies)
    p95_ms = latencies[int(0.95 * (len(latencies) - 1))]
    fps = 1000.0 / mean_ms
    print(f"     frames={n} mean={mean_ms:.2f} ms p95={p95_ms:.2f} ms "
          f"FPS={fps:.1f} (process_frame only, 640x480, CPU)")
    check("sustained >= 15 FPS", fps >= 15, f"{fps:.1f} FPS")
    check("p95 latency <= 66 ms", p95_ms <= 66.7, f"p95={p95_ms:.2f} ms")


def main() -> None:
    test_geometry()
    test_end_to_end()
    test_benchmark()
    print()
    if FAILURES:
        print(f"RESULT: {len(FAILURES)} check(s) FAILED: {FAILURES}")
        sys.exit(1)
    print("RESULT: all checks PASSED")


if __name__ == "__main__":
    main()
