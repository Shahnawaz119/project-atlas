"""Fast local segmentation + mask propagation + spatial geometry (Level 3).

Design (CPU-only, no per-frame VLM):
  * Seeding — a grounding result (bbox and/or colour hint) seeds a colour
    model of the target: an HSV hue+saturation histogram taken from the
    eroded seed box interior. No seed yet => no mask is invented.
  * Per-frame tracking — histogram back-projection inside a search window
    around the last known position (full frame while lost), thresholded into
    a binary mask, morphologically cleaned, and reduced to the best
    connected component.
  * Geometry — every number below is computed DIRECTLY from the cleaned
    binary mask (never copied from a VLM bounding box): centroid from image
    moments, tight axis-aligned box from boundingRect, oriented box from
    minAreaRect, principal-axis angle from central moments (PCA), area from
    a pixel count.
  * Temporal safety — a centroid jump larger than ``max_jump_frac`` of the
    frame width is rejected as an impossible teleport (mask discarded,
    status REACQUIRING, re-grounding requested). After ``lost_after``
    consecutive empty frames the status becomes LOST with area_px = 0.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np

from grounder import COLOR_HSV_RANGES, GroundingResult


# ---------------------------------------------------------------------------
# Mask cleaning + geometry (pure functions, unit-testable)
# ---------------------------------------------------------------------------
def clean_mask(mask: np.ndarray, open_ksize: int = 3, close_ksize: int = 5,
               min_area_px: int = 40):
    """Morphological open (remove specks) + close (fill holes), then keep
    only the largest connected component.

    Returns (cleaned_mask, area_px, component_bbox_px[x, y, w, h] | None).
    """
    mask = (mask > 0).astype(np.uint8) * 255
    if open_ksize > 1:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_ksize, open_ksize)))
    if close_ksize > 1:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_ksize, close_ksize)))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if n <= 1:
        return mask * 0, 0, None
    # largest component (skip background label 0)
    areas = stats[1:, cv2.CC_STAT_AREA]
    best = 1 + int(np.argmax(areas))
    area = int(stats[best, cv2.CC_STAT_AREA])
    if area < min_area_px:
        return mask * 0, 0, None
    cleaned = np.where(labels == best, 255, 0).astype(np.uint8)
    x = int(stats[best, cv2.CC_STAT_LEFT])
    y = int(stats[best, cv2.CC_STAT_TOP])
    w = int(stats[best, cv2.CC_STAT_WIDTH])
    h = int(stats[best, cv2.CC_STAT_HEIGHT])
    return cleaned, area, (x, y, w, h)


@dataclass
class MaskGeometry:
    centroid_px: tuple          # (cx, cy) float pixels
    centroid_norm: tuple        # (cx/W, cy/H) in [0, 1]
    bbox: list                  # tight AABB [x, y, w, h] ints
    oriented_bbox: list         # 4 corner points [[x, y], ...] ints
    orientation_deg: float      # PCA principal-axis angle, degrees, [-90, 90)
    area_px: int
    area_pct: float             # % of frame area


def extract_geometry(mask: np.ndarray) -> Optional[MaskGeometry]:
    """All spatial metrics computed directly from the binary mask."""
    h, w = mask.shape[:2]
    area = int(cv2.countNonZero(mask))
    if area == 0:
        return None
    m = cv2.moments(mask)
    if m["m00"] == 0:
        return None
    cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
    x, y, bw, bh = cv2.boundingRect(mask)
    rect = cv2.minAreaRect(cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                            cv2.CHAIN_APPROX_SIMPLE)[0][0])
    corners = cv2.boxPoints(rect).astype(int).tolist()
    # Principal-axis angle from central moments (PCA of the mask pixels).
    mu20, mu02, mu11 = m["mu20"], m["mu02"], m["mu11"]
    angle = 0.5 * math.degrees(math.atan2(2.0 * mu11, mu20 - mu02))
    # Normalise to [-90, 90).
    angle = ((angle + 90.0) % 180.0) - 90.0
    return MaskGeometry(
        centroid_px=(float(cx), float(cy)),
        centroid_norm=(float(cx) / w, float(cy) / h),
        bbox=[int(x), int(y), int(bw), int(bh)],
        oriented_bbox=[[int(px), int(py)] for px, py in corners],
        orientation_deg=float(angle),
        area_px=area,
        area_pct=100.0 * area / (w * h),
    )


# ---------------------------------------------------------------------------
# Tracker
# ---------------------------------------------------------------------------
class SegmenterTracker:
    """Histogram back-projection tracker with mask-based geometry."""

    def __init__(self, working_width: int = 640, min_area_px: int = 150,
                 lost_after: int = 3, max_jump_frac: float = 0.30,
                 reground_interval_ms: float = 5000.0):
        self.working_width = working_width
        self.min_area_px = min_area_px
        self.lost_after = lost_after
        self.max_jump_frac = max_jump_frac
        self.reground_interval_ms = reground_interval_ms

        self.hist = None                 # target HSV histogram
        self.status = "LOST"             # TRACKING | REACQUIRING | LOST
        self.prev_centroid = None        # (x, y) in working-res pixels
        self.prev_bbox = None            # [x, y, w, h]
        self.prev_time_ms = None
        self.miss_count = 0
        self.last_grounding_ms: Optional[float] = None
        self.last_grounding_request_ms = 0.0
        self.grounding_in_flight = False
        self.pending_grounding: Optional[GroundingResult] = None
        self.velocity_px_s = 0.0
        self.displacement_px = 0.0
        self.frame_shape = None

    # -- grounding plumbing -------------------------------------------------
    def on_grounding(self, result: GroundingResult) -> None:
        """Callback from VisionGrounder (background thread)."""
        self.pending_grounding = result
        self.grounding_in_flight = False

    def needs_grounding(self, now_ms: float) -> bool:
        if self.grounding_in_flight:
            return False
        if self.status == "TRACKING":
            return False
        return (now_ms - self.last_grounding_request_ms) >= self.reground_interval_ms

    def mark_grounding_requested(self, now_ms: float) -> None:
        self.last_grounding_request_ms = now_ms
        self.grounding_in_flight = True

    # -- seeding ------------------------------------------------------------
    def seed_from_bbox(self, frame_bgr, bbox_norm) -> bool:
        h, w = frame_bgr.shape[:2]
        x = int(bbox_norm[0] * w)
        y = int(bbox_norm[1] * h)
        bw = max(4, int(bbox_norm[2] * w))
        bh = max(4, int(bbox_norm[3] * h))
        x, y = max(0, x), max(0, y)
        bw, bh = min(bw, w - x), min(bh, h - y)
        if bw < 4 or bh < 4:
            return False
        # Erode the box by 20% per side so the histogram is object, not edge.
        ix, iy = x + bw // 5, y + bh // 5
        iw, ih = max(2, bw * 3 // 5), max(2, bh * 3 // 5)
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        roi = hsv[iy:iy + ih, ix:ix + iw]
        hist = cv2.calcHist([roi], [0, 1], None, [30, 32], [0, 180, 0, 256])
        cv2.normalize(hist, hist, 0, 255, cv2.NORM_MINMAX)
        self.hist = hist
        self.prev_bbox = [x, y, bw, bh]
        self.prev_centroid = (x + bw / 2.0, y + bh / 2.0)
        self.miss_count = 0
        return True

    def seed_from_color(self, frame_bgr, color: str) -> bool:
        """Global HSV colour mask -> largest component -> histogram seed."""
        ranges = COLOR_HSV_RANGES.get(color.lower())
        if ranges is None:
            return False
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        cleaned, area, comp_bbox = clean_mask(mask, min_area_px=self.min_area_px)
        if comp_bbox is None:
            return False
        h, w = frame_bgr.shape[:2]
        bbox_norm = [comp_bbox[0] / w, comp_bbox[1] / h,
                     comp_bbox[2] / w, comp_bbox[3] / h]
        return self.seed_from_bbox(frame_bgr, bbox_norm)

    def _apply_pending_grounding(self, frame_bgr, now_ms: float) -> None:
        result = self.pending_grounding
        self.pending_grounding = None
        if result is None:
            return
        self.last_grounding_ms = now_ms
        # Snapshot the current model: a new seed is only kept if it actually
        # explains the current frame (guards against a stale/wrong VLM box
        # corrupting a good model, e.g. a canned mock bbox after the object
        # moved).
        old_hist, old_bbox, old_centroid = self.hist, self.prev_bbox, self.prev_centroid
        seeded = False
        if result.bbox is not None:
            seeded = self.seed_from_bbox(frame_bgr, result.bbox)
        if not seeded and result.color:
            seeded = self.seed_from_color(frame_bgr, result.color)
        if seeded and self._track(frame_bgr) is None:
            self.hist, self.prev_bbox, self.prev_centroid = old_hist, old_bbox, old_centroid
            seeded = False
        if seeded:
            self.status = "REACQUIRING"  # confirmed on the next good mask
            self.miss_count = 0

    # -- per-frame ----------------------------------------------------------
    def process_frame(self, frame_bgr, timestamp_ms: float,
                      frame_idx: int = 0) -> dict:
        t0 = time.perf_counter()
        h0, w0 = frame_bgr.shape[:2]
        scale = min(1.0, self.working_width / float(w0))
        if scale < 1.0:
            frame = cv2.resize(frame_bgr, (int(w0 * scale), int(h0 * scale)),
                               interpolation=cv2.INTER_AREA)
        else:
            frame = frame_bgr
        fh, fw = frame.shape[:2]
        self.frame_shape = (fh, fw)

        self._apply_pending_grounding(frame, timestamp_ms)

        geometry = None
        if self.hist is not None:
            geometry = self._track(frame)

        # -- teleport rejection + status handling ---------------------------
        if geometry is not None and self.prev_centroid is not None:
            dx = geometry.centroid_px[0] - self.prev_centroid[0]
            dy = geometry.centroid_px[1] - self.prev_centroid[1]
            jump = math.hypot(dx, dy)
            if jump > self.max_jump_frac * fw:
                # Impossible frame-to-frame teleport: discard the mask.
                geometry = None
                self.miss_count += 1
                self.status = "REACQUIRING"

        if geometry is not None:
            dt_s = None
            if self.prev_time_ms is not None and self.prev_centroid is not None:
                dt_s = max(1e-3, (timestamp_ms - self.prev_time_ms) / 1000.0)
                self.displacement_px = math.hypot(
                    geometry.centroid_px[0] - self.prev_centroid[0],
                    geometry.centroid_px[1] - self.prev_centroid[1])
                self.velocity_px_s = self.displacement_px / dt_s
            self.prev_centroid = geometry.centroid_px
            self.prev_bbox = geometry.bbox
            self.prev_time_ms = timestamp_ms
            self.miss_count = 0
            self.status = "TRACKING"
        else:
            self.miss_count += 1
            self.velocity_px_s = 0.0
            self.displacement_px = 0.0
            self.status = "LOST" if self.miss_count >= self.lost_after else "REACQUIRING"

        latency_ms = (time.perf_counter() - t0) * 1000.0
        vlm_age = -1.0 if self.last_grounding_ms is None else timestamp_ms - self.last_grounding_ms
        return {
            "frame_idx": frame_idx,
            "timestamp_ms": float(timestamp_ms),
            "status": self.status,
            "centroid_px": [round(geometry.centroid_px[0], 1),
                            round(geometry.centroid_px[1], 1)] if geometry else None,
            "centroid_norm": [round(geometry.centroid_norm[0], 4),
                              round(geometry.centroid_norm[1], 4)] if geometry else None,
            "bbox": geometry.bbox if geometry else None,
            "oriented_bbox": geometry.oriented_bbox if geometry else None,
            "orientation_deg": round(geometry.orientation_deg, 2) if geometry else None,
            "area_px": geometry.area_px if geometry else 0,
            "area_pct": round(geometry.area_pct, 3) if geometry else 0.0,
            "velocity_px_s": round(self.velocity_px_s, 1),
            "displacement_px": round(self.displacement_px, 1),
            "fps_instant": round(1000.0 / max(latency_ms, 1e-3), 1),
            "vlm_sync_age_ms": round(vlm_age, 1),
            "latency_ms": round(latency_ms, 2),
        }

    def _track(self, frame) -> Optional[MaskGeometry]:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        backproj = cv2.calcBackProject([hsv], [0, 1], self.hist, [0, 180, 0, 256], 1)
        fh, fw = frame.shape[:2]

        # Search window: around the last box while tracking, full frame when lost.
        if self.status == "TRACKING" and self.prev_bbox is not None:
            x, y, bw, bh = self.prev_bbox
            pad_x, pad_y = int(bw * 0.9), int(bh * 0.9)
            wx0, wy0 = max(0, x - pad_x), max(0, y - pad_y)
            wx1, wy1 = min(fw, x + bw + pad_x), min(fh, y + bh + pad_y)
        else:
            wx0, wy0, wx1, wy1 = 0, 0, fw, fh

        window = backproj[wy0:wy1, wx0:wx1]
        _, binary = cv2.threshold(window, 60, 255, cv2.THRESH_BINARY)
        full = np.zeros((fh, fw), dtype=np.uint8)
        full[wy0:wy1, wx0:wx1] = binary
        cleaned, area, _ = clean_mask(full, min_area_px=self.min_area_px)
        if area == 0:
            return None
        return extract_geometry(cleaned)

    # -- visualisation ------------------------------------------------------
    def annotate(self, frame_bgr, result: dict) -> np.ndarray:
        """Overlay mask/contour/centroid/orientation/status/FPS on a frame."""
        out = frame_bgr.copy()
        h, w = out.shape[:2]
        status = result["status"]
        color = {"TRACKING": (0, 200, 0), "REACQUIRING": (0, 165, 255),
                 "LOST": (0, 0, 255)}[status]
        if result["bbox"] is not None:
            x, y, bw, bh = result["bbox"]
            cv2.rectangle(out, (x, y), (x + bw, y + bh), color, 2)
            if result["oriented_bbox"] is not None:
                pts = np.array(result["oriented_bbox"], dtype=np.int32)
                cv2.polylines(out, [pts], True, (255, 255, 0), 2)
            cx, cy = int(result["centroid_px"][0]), int(result["centroid_px"][1])
            cv2.drawMarker(out, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 24, 2)
            angle = math.radians(result["orientation_deg"] or 0.0)
            ex, ey = int(cx + 45 * math.cos(angle)), int(cy + 45 * math.sin(angle))
            cv2.arrowedLine(out, (cx, cy), (ex, ey), (255, 0, 255), 2,
                            tipLength=0.35)
            cv2.putText(out, f"area {result['area_px']}px ({result['area_pct']}%)",
                        (x, max(18, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        cv2.rectangle(out, (8, 8), (300, 62), (0, 0, 0), -1)
        cv2.putText(out, f"{status}", (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        cv2.putText(out, f"FPS {result['fps_instant']}  v={result['velocity_px_s']} px/s",
                    (16, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        return out
