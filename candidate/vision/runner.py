"""Single entry point for the Level 3 vision pipeline (Project Atlas).

Core API (identical for video files and live streams):

    pipeline = VisionPipeline(prompt="the red coffee mug")
    result = pipeline.process_frame(frame_bgr, timestamp_ms) -> dict

The VLM grounding call NEVER blocks the frame loop: it runs on a
background thread (VisionGrounder.ground_async) at startup, and again
only while the tracker is lost / re-acquiring (throttled).

CLI:
    python runner.py --prompt "the red rectangle" --video clip.mp4
    python runner.py --prompt "the red mug" --live 0            # webcam
    python runner.py --prompt "the red mug" --live ./frames/    # frame dir
    python runner.py --prompt "..." --video clip.mp4 --mock-grounding '{"bbox": [...]}'
    python runner.py --prompt "..." --video clip.mp4 --out out/

Outputs: <out>/tracks.jsonl (one JSON object per frame) and
<out>/annotated.mp4 (mask overlay, contour, centroid crosshair,
orientation arrow, status badge, FPS counter).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from grounder import VisionGrounder, load_dotenv  # noqa: E402
from segmenter_tracker import SegmenterTracker  # noqa: E402


class VisionPipeline:
    """process_frame(frame, timestamp, description) -> result."""

    def __init__(self, prompt: str, grounder: VisionGrounder | None = None,
                 working_width: int = 640):
        self.prompt = prompt
        self.grounder = grounder or VisionGrounder()
        self.tracker = SegmenterTracker(working_width=working_width)
        self.frame_idx = 0
        self._grounding_started = False

    def _maybe_request_grounding(self, frame, now_ms: float) -> None:
        if not self._grounding_started or self.tracker.needs_grounding(now_ms):
            if self.grounder.ground_async(frame, self.prompt, self.tracker.on_grounding):
                self.tracker.mark_grounding_requested(now_ms)
                self._grounding_started = True

    def process_frame(self, frame, timestamp_ms: float, description: str | None = None) -> dict:
        """The single core API used by both --video and --live modes."""
        self._maybe_request_grounding(frame, timestamp_ms)
        result = self.tracker.process_frame(frame, timestamp_ms, self.frame_idx)
        self.frame_idx += 1
        return result


def _iter_video_frames(path: str):
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open video: {path}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    idx = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        yield idx, (idx * 1000.0 / fps), frame
        idx += 1
    cap.release()


def _iter_live(source: str):
    """Webcam index (e.g. '0') or a directory of sequential image frames."""
    if os.path.isdir(source):
        files = sorted(f for f in os.listdir(source)
                       if f.lower().endswith((".png", ".jpg", ".jpeg", ".bmp")))
        if not files:
            raise RuntimeError(f"no image frames in directory: {source}")
        for idx, name in enumerate(files):
            frame = cv2.imread(os.path.join(source, name))
            if frame is None:
                continue
            yield idx, time.time() * 1000.0, frame
        return
    try:
        cam_idx = int(source)
    except ValueError:
        raise RuntimeError("--live expects a camera index (e.g. 0) or a frame directory")
    cap = cv2.VideoCapture(cam_idx)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open camera {cam_idx}")
    idx = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        yield idx, time.time() * 1000.0, frame
        idx += 1
    cap.release()


def run(prompt: str, video: str | None = None, live: str | None = None,
        out_dir: str = "out", mock_grounding: str | None = None,
        preview: bool = False, max_frames: int | None = None) -> dict:
    """Run the pipeline over a video file or a live source. Returns a summary."""
    load_dotenv(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".env"))
    os.makedirs(out_dir, exist_ok=True)
    grounder = VisionGrounder(mock_json=mock_grounding) if mock_grounding else VisionGrounder()
    pipeline = VisionPipeline(prompt, grounder=grounder)
    print(f"[runner] mode={grounder.mode} prompt={prompt!r}")

    if video:
        frames = _iter_video_frames(video)
        source_name = video
    elif live is not None:
        frames = _iter_live(live)
        source_name = f"live:{live}"
    else:
        raise ValueError("pass --video <file> or --live <camera|frame_dir>")

    tracks_path = os.path.join(out_dir, "tracks.jsonl")
    video_path = os.path.join(out_dir, "annotated.mp4")
    writer = None
    latencies = []
    counts = {"TRACKING": 0, "REACQUIRING": 0, "LOST": 0}
    n = 0
    with open(tracks_path, "w", encoding="utf-8") as tf:
        for idx, ts_ms, frame in frames:
            if max_frames is not None and idx >= max_frames:
                break
            t0 = time.perf_counter()
            result = pipeline.process_frame(frame, ts_ms)
            latencies.append((time.perf_counter() - t0) * 1000.0)
            tf.write(json.dumps(result) + "\n")
            counts[result["status"]] += 1
            n += 1
            annotated = pipeline.tracker.annotate(frame, result)
            if writer is None:
                h, w = annotated.shape[:2]
                writer = cv2.VideoWriter(
                    video_path, cv2.VideoWriter_fourcc(*"mp4v"), 30.0, (w, h))
                if not writer.isOpened():
                    raise RuntimeError("cannot open VideoWriter for annotated.mp4")
            writer.write(annotated)
            if preview:
                cv2.imshow("Atlas Vision — q to quit", annotated)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    if writer is not None:
        writer.release()
    if preview:
        cv2.destroyAllWindows()

    latencies.sort()
    mean_ms = sum(latencies) / max(1, len(latencies))
    p95_ms = latencies[int(0.95 * (len(latencies) - 1))] if latencies else 0.0
    summary = {
        "source": source_name, "frames": n, "status_counts": counts,
        "mean_latency_ms": round(mean_ms, 2), "p95_latency_ms": round(p95_ms, 2),
        "fps_mean": round(1000.0 / max(mean_ms, 1e-3), 1),
        "tracks": tracks_path, "annotated": video_path,
    }
    print("[runner] " + json.dumps(summary, indent=2))
    return summary


def main() -> None:
    ap = argparse.ArgumentParser(description="Atlas Level 3 vision pipeline")
    ap.add_argument("--prompt", required=True, help="plain-English object description")
    ap.add_argument("--video", default=None, help="input video file")
    ap.add_argument("--live", default=None, help="camera index (e.g. 0) or frame directory")
    ap.add_argument("--out", default=None, help="output dir (default: <script>/out)")
    ap.add_argument("--mock-grounding", default=None,
                    help="canned grounding JSON string (offline test mode)")
    ap.add_argument("--mock-grounding-file", default=None,
                    help="path to a JSON file with the grounding response")
    ap.add_argument("--preview", action="store_true", help="show live preview window")
    ap.add_argument("--max-frames", type=int, default=None)
    args = ap.parse_args()

    if args.mock_grounding_file:
        with open(args.mock_grounding_file, encoding="utf-8") as fh:
            args.mock_grounding = fh.read()
    out_dir = args.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
    run(args.prompt, video=args.video, live=args.live, out_dir=out_dir,
        mock_grounding=args.mock_grounding, preview=args.preview,
        max_frames=args.max_frames)


if __name__ == "__main__":
    main()
