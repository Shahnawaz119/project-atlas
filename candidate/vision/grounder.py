"""Pluggable async plain-English grounding adapter (Level 3 — Project Atlas).

The grounding step turns a plain-English description ("the red coffee mug
near the left edge") into a *seed* for the fast local tracker: a normalized
bounding box and/or a dominant colour hint. It is intentionally slow and
pluggable; it NEVER runs inside the per-frame loop — the runner calls
``ground_async`` from a background thread and the tracker keeps running on
the last known seed meanwhile.

Three modes (resolved in this order):
  1. ``mock``  — offline test mode. Returns a canned grounding JSON from
     ``VISION_MOCK_GROUNDING`` (a JSON string) or ``VISION_MOCK_GROUNDING_FILE``
     (path to a JSON file, e.g. a response pasted from a web chat). Zero keys.
  2. ``live``  — a real VLM/LLM API, configured ONLY from the environment:
     ``VISION_API_URL``, ``VISION_API_KEY``, ``VISION_MODEL`` (plus an
     optional ``.env`` file in this directory). Supports OpenAI-compatible
     chat-completions endpoints and Gemini REST (``:generateContent``).
  3. ``color`` — local offline fallback. Parses colour words out of the
     description ("red", "blue", ...) and returns a colour hint with no box;
     the tracker then seeds itself from a global HSV colour mask.

Grounding result JSON contract (all modes):
    {"bbox": [x, y, w, h] | null,   # normalized [0,1], top-left + size
     "color": "<name>" | null,
     "confidence": 0.0-1.0,
     "notes": "<short>"}
"""

from __future__ import annotations

import base64
import json
import os
import re
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, Optional

try:
    import requests
except ImportError:  # pragma: no cover - requests is in requirements.txt
    requests = None

# ---------------------------------------------------------------------------
# Structured prompt sent to the VLM (live mode).
# ---------------------------------------------------------------------------
GROUNDING_SYSTEM_PROMPT = (
    "You are a visual grounding model. Given an image and a plain-English "
    "description of an object, return ONLY a JSON object:\n"
    '{"bbox": [x, y, w, h], "color": "<dominant colour name>", '
    '"confidence": 0.0-1.0, "notes": "<short>"}\n'
    "bbox is in NORMALIZED [0, 1] coordinates: x, y = top-left corner, "
    "w, h = width/height as fractions of image width/height. "
    "If the object is not visible, return "
    '{"bbox": null, "color": null, "confidence": 0.0, "notes": "not visible"}. '
    "No other text."
)

# Colour words understood by the local fallback, mapped to OpenCV HSV ranges
# (H in [0,179], S/V in [0,255]). Red wraps around hue 0/180, hence two ranges.
COLOR_HSV_RANGES: Dict[str, list] = {
    "red":    [((0, 70, 50), (10, 255, 255)), ((170, 70, 50), (180, 255, 255))],
    "orange": [((10, 80, 50), (25, 255, 255))],
    "yellow": [((20, 80, 50), (35, 255, 255))],
    "green":  [((35, 50, 50), (85, 255, 255))],
    "blue":   [((90, 60, 50), (130, 255, 255))],
    "purple": [((130, 50, 50), (160, 255, 255))],
    "pink":   [((150, 40, 80), (175, 255, 255))],
    "white":  [((0, 0, 200), (180, 30, 255))],
    "black":  [((0, 0, 0), (180, 255, 50))],
    "gray":   [((0, 0, 50), (180, 30, 200))],
    "grey":   [((0, 0, 50), (180, 30, 200))],
    "brown":  [((8, 60, 40), (20, 255, 180))],
}


def load_dotenv(path: str) -> None:
    """Minimal .env loader (no extra dependency): KEY=VALUE lines only.

    Existing real environment variables win over .env entries.
    """
    if not os.path.isfile(path):
        return
    with open(path, "r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            key, value = key.strip(), value.strip().strip("\"'")
            os.environ.setdefault(key, value)


def parse_color_word(description: str) -> Optional[str]:
    """Return the first colour word found in a description, else None."""
    words = re.findall(r"[a-z]+", description.lower())
    for word in words:
        if word in COLOR_HSV_RANGES:
            return word
    return None


def parse_grounding_json(text: str) -> dict:
    """Extract the grounding JSON object from raw model text (tolerant of
    surrounding prose / markdown fences)."""
    match = re.search(r"\{.*\}", text, flags=re.DOTALL)
    if not match:
        raise ValueError(f"no JSON object in grounding response: {text[:200]!r}")
    data = json.loads(match.group(0))
    bbox = data.get("bbox")
    if bbox is not None:
        if len(bbox) != 4:
            raise ValueError(f"bbox must have 4 numbers, got {bbox!r}")
        bbox = [max(0.0, min(1.0, float(v))) for v in bbox]
    return {
        "bbox": bbox,
        "color": data.get("color"),
        "confidence": float(data.get("confidence", 0.0) or 0.0),
        "notes": str(data.get("notes", "")),
    }


@dataclass
class GroundingResult:
    bbox: Optional[list] = None          # normalized [x, y, w, h] or None
    color: Optional[str] = None          # colour name hint or None
    confidence: float = 0.0
    notes: str = ""
    source: str = "none"                 # "live" | "mock" | "color" | "none"
    received_at_ms: float = 0.0
    raw: dict = field(default_factory=dict)


class VisionGrounder:
    """Async plain-English -> seed-box/colour adapter.

    ``ground_async`` never blocks the caller: the network/mock work happens
    on a daemon thread and the result is delivered through ``callback``.
    """

    def __init__(
        self,
        api_url: Optional[str] = None,
        api_key: Optional[str] = None,
        model: Optional[str] = None,
        mock_json: Optional[str] = None,
        mock_file: Optional[str] = None,
        timeout_s: float = 15.0,
    ):
        self.api_url = api_url or os.environ.get("VISION_API_URL", "")
        self.api_key = api_key or os.environ.get("VISION_API_KEY", "")
        self.model = model or os.environ.get("VISION_MODEL", "")
        self.mock_json = mock_json or os.environ.get("VISION_MOCK_GROUNDING", "")
        self.mock_file = mock_file or os.environ.get("VISION_MOCK_GROUNDING_FILE", "")
        self.timeout_s = timeout_s
        self.mode = self._resolve_mode()
        self._lock = threading.Lock()
        self._in_flight = False

    # -- mode ---------------------------------------------------------------
    def _resolve_mode(self) -> str:
        if self.mock_json or self.mock_file:
            return "mock"
        if self.api_url and self.api_key:
            return "live"
        return "color"

    # -- public async API ---------------------------------------------------
    def ground_async(
        self,
        frame_bgr,
        description: str,
        callback: Callable[[GroundingResult], None],
    ) -> bool:
        """Start a grounding request on a background thread.

        Returns False (and does nothing) if a request is already in flight,
        so the frame loop can never be flooded with VLM calls.
        """
        with self._lock:
            if self._in_flight:
                return False
            self._in_flight = True

        def _run():
            try:
                result = self.ground_sync(frame_bgr, description)
            except Exception as exc:  # never crash the frame loop
                result = GroundingResult(
                    confidence=0.0, notes=f"grounding error: {exc}",
                    source=self.mode, received_at_ms=time.time() * 1000.0,
                )
            finally:
                with self._lock:
                    self._in_flight = False
            callback(result)

        threading.Thread(target=_run, daemon=True).start()
        return True

    # -- synchronous implementations ----------------------------------------
    def ground_sync(self, frame_bgr, description: str) -> GroundingResult:
        now_ms = time.time() * 1000.0
        if self.mode == "mock":
            data = self._load_mock()
            parsed = parse_grounding_json(json.dumps(data))
            return GroundingResult(received_at_ms=now_ms, source="mock", **parsed, raw=data)
        if self.mode == "live":
            return self._ground_live(frame_bgr, description, now_ms)
        # local colour fallback
        color = parse_color_word(description)
        return GroundingResult(
            bbox=None, color=color, confidence=0.6 if color else 0.0,
            notes="local colour fallback (no VLM key configured)",
            source="color", received_at_ms=now_ms,
        )

    def _load_mock(self) -> dict:
        if self.mock_json:
            return json.loads(self.mock_json)
        with open(self.mock_file, "r", encoding="utf-8") as fh:
            return json.load(fh)

    def _ground_live(self, frame_bgr, description: str, now_ms: float) -> GroundingResult:
        if requests is None:
            raise RuntimeError("requests is not installed (see requirements.txt)")
        import cv2

        ok, buf = cv2.imencode(".jpg", frame_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if not ok:
            raise RuntimeError("failed to JPEG-encode frame for grounding")
        b64 = base64.b64encode(buf.tobytes()).decode("ascii")
        headers = {"Content-Type": "application/json"}
        if self.api_key:
            headers["Authorization"] = f"Bearer {self.api_key}"
            headers["x-goog-api-key"] = self.api_key  # harmless for OpenAI-style APIs

        if "generativelanguage.googleapis.com" in self.api_url or ":generateContent" in self.api_url:
            url = self.api_url
            if ":generateContent" not in url:
                url = f"{url.rstrip('/')}/models/{self.model}:generateContent"
            payload = {
                "contents": [{
                    "parts": [
                        {"text": GROUNDING_SYSTEM_PROMPT + f"\nDescription: {description}"},
                        {"inline_data": {"mime_type": "image/jpeg", "data": b64}},
                    ]
                }],
                "generationConfig": {"responseMimeType": "application/json"},
            }
            resp = requests.post(url, headers=headers, json=payload, timeout=self.timeout_s)
            resp.raise_for_status()
            text = resp.json()["candidates"][0]["content"]["parts"][0]["text"]
        else:  # OpenAI-compatible chat completions
            url = self.api_url
            if not url.rstrip("/").endswith("chat/completions"):
                url = f"{url.rstrip('/')}/chat/completions"
            payload = {
                "model": self.model,
                "messages": [
                    {"role": "system", "content": GROUNDING_SYSTEM_PROMPT},
                    {"role": "user", "content": [
                        {"type": "text", "text": f"Locate this object: {description}"},
                        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                    ]},
                ],
                "temperature": 0.0,
            }
            resp = requests.post(url, headers=headers, json=payload, timeout=self.timeout_s)
            resp.raise_for_status()
            text = resp.json()["choices"][0]["message"]["content"]

        parsed = parse_grounding_json(text)
        return GroundingResult(received_at_ms=now_ms, source="live", **parsed, raw={"text": text})
