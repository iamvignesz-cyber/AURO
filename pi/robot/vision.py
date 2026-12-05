"""ROI-optimized OpenCV HSV dual-band connected-component line detector."""
from __future__ import annotations

import cv2
import numpy as np
from numpy.typing import NDArray

from robot.config import RobotConfig

_DEFAULT_CFG = RobotConfig()
_DEFAULT_KERNEL = np.ones((3, 3), np.uint8)


def band_cx(
    mask: NDArray[np.uint8],
    top: int,
    bot: int,
    min_area: int = _DEFAULT_CFG.band_min_area,
) -> tuple[float | None, int]:
    """Return (cx, area) of the largest connected green component in mask[top:bot]."""
    band = mask[top:bot, :]
    if cv2.countNonZero(band) < min_area:
        return None, 0
    num_labels, _, stats, centroids = cv2.connectedComponentsWithStats(band, connectivity=8)
    if num_labels <= 1:
        return None, 0
    if num_labels == 2:
        area = int(stats[1, cv2.CC_STAT_AREA])
        return (float(centroids[1][0]), area) if area >= min_area else (None, 0)
    areas = stats[1:, cv2.CC_STAT_AREA]
    rel_idx = int(np.argmax(areas))
    best_area = int(areas[rel_idx])
    if best_area < min_area:
        return None, 0
    best_label = rel_idx + 1
    return float(centroids[best_label][0]), best_area


class VisionTracker:
    """Pre-allocated ROI-only HSV tracker to minimize per-frame CPU and memory churn."""

    def __init__(self, cfg: RobotConfig | None = None) -> None:
        self.cfg = cfg or _DEFAULT_CFG
        self.roi_top = self.cfg.far_top
        self.roi_bot = self.cfg.near_bot
        roi_h = self.roi_bot - self.roi_top
        self._kernel = _DEFAULT_KERNEL
        self._lo = np.array(self.cfg.green_lo, dtype=np.uint8)
        self._hi = np.array(self.cfg.green_hi, dtype=np.uint8)

        # Pre-allocated buffers reused across every frame
        self._blur_buf = np.empty((roi_h, self.cfg.width, 3), dtype=np.uint8)
        self._hsv_buf = np.empty((roi_h, self.cfg.width, 3), dtype=np.uint8)
        self._mask_roi = np.empty((roi_h, self.cfg.width), dtype=np.uint8)
        self._morph_tmp = np.empty((roi_h, self.cfg.width), dtype=np.uint8)
        self._full_mask = np.zeros((self.cfg.height, self.cfg.width), dtype=np.uint8)

    def detect(
        self, frame: NDArray[np.uint8] | None, copy_full_mask: bool = True
    ) -> tuple[bool, float, NDArray[np.uint8] | None, float]:
        """Return (found, error_px, full_mask, confidence) using ROI-only processing."""
        if frame is None or frame.size == 0:
            return False, 0.0, None, 0.0

        roi = frame[self.roi_top : self.roi_bot, : self.cfg.width]
        if roi.shape[0] != (self.roi_bot - self.roi_top) or roi.shape[1] != self.cfg.width:
            resized = np.asarray(cv2.resize(frame, (self.cfg.width, self.cfg.height)), dtype=np.uint8)
            roi = resized[self.roi_top : self.roi_bot, :]

        cv2.GaussianBlur(roi, (5, 5), 0, dst=self._blur_buf)
        cv2.cvtColor(self._blur_buf, cv2.COLOR_BGR2HSV, dst=self._hsv_buf)
        cv2.inRange(self._hsv_buf, self._lo, self._hi, dst=self._mask_roi)
        cv2.morphologyEx(self._mask_roi, cv2.MORPH_OPEN, self._kernel, dst=self._morph_tmp)
        cv2.morphologyEx(self._morph_tmp, cv2.MORPH_CLOSE, self._kernel, dst=self._mask_roi, iterations=2)

        out_mask: NDArray[np.uint8] | None = None
        if copy_full_mask:
            self._full_mask[self.roi_top : self.roi_bot, :] = self._mask_roi
            out_mask = self._full_mask.copy()

        roi_nz = cv2.countNonZero(self._mask_roi)
        if roi_nz < self.cfg.min_pixels:
            return False, 0.0, out_mask, 0.0

        near_rel_top = self.cfg.near_top - self.roi_top
        near_rel_bot = self.cfg.near_bot - self.roi_top
        far_rel_top = self.cfg.far_top - self.roi_top
        far_rel_bot = self.cfg.far_bot - self.roi_top

        near_cx, near_area = band_cx(self._mask_roi, near_rel_top, near_rel_bot, self.cfg.band_min_area)
        far_cx, far_area = band_cx(self._mask_roi, far_rel_top, far_rel_bot, self.cfg.band_min_area)
        if near_cx is None and far_cx is None:
            return False, 0.0, out_mask, 0.0

        both_bands = near_cx is not None and far_cx is not None
        if near_cx is None:
            near_cx = far_cx
        if far_cx is None:
            far_cx = near_cx
        assert near_cx is not None and far_cx is not None

        half_w = self.cfg.width / 2.0
        err = 0.6 * (near_cx - half_w) + 0.4 * (far_cx - half_w) - self.cfg.center_offset
        dominance = min(1.0, (near_area + far_area) / max(1.0, float(roi_nz)))
        confidence = round(max(0.0, min(1.0, dominance * (1.0 if both_bands else 0.65))), 2)
        return True, float(err), out_mask, confidence


_SHARED_TRACKER = VisionTracker(_DEFAULT_CFG)


def find_tape_detailed(
    frame: NDArray[np.uint8] | None,
) -> tuple[bool, float, NDArray[np.uint8] | None, float]:
    """Return (found, error_px, mask, confidence) using shared ROI tracker."""
    return _SHARED_TRACKER.detect(frame)


def find_tape(
    frame: NDArray[np.uint8] | None,
) -> tuple[bool, float, NDArray[np.uint8] | None]:
    """Return (found, error_px, mask). error > 0 means the tape is to the right."""
    found, err, mask, _ = _SHARED_TRACKER.detect(frame)
    return found, err, mask
