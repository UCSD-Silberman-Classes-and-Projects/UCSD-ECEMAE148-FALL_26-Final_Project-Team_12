"""Finds the yield line and the exit mark: horizontal bands of coloured tape in the camera image."""
from __future__ import annotations

from typing import Optional, Sequence

import numpy as np


def image_to_bgr(data: bytes, height: int, width: int, step: int, encoding: str) -> np.ndarray:
    """sensor_msgs/Image fields -> an (H, W, 3) BGR array, without cv_bridge."""
    channels = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4}.get(encoding)
    if channels is None:
        raise ValueError(f"unsupported image encoding {encoding!r}; use bgr8 or rgb8")
    buf = np.frombuffer(data, dtype=np.uint8).reshape(height, step)[:, : width * channels]
    img = buf.reshape(height, width, channels)
    if encoding in ("rgb8", "rgba8"):
        img = img[:, :, 2::-1]
    else:
        img = img[:, :, :3]
    return np.ascontiguousarray(img)


def band_row(bgr: np.ndarray, hsv_lo: Sequence[int], hsv_hi: Sequence[int], min_fraction: float = 0.25,
             roi_width: float = 0.6) -> Optional[float]:
    """Lowest image row (0 = top, 1 = bottom) where the tape colour covers min_fraction of the row.

    Only the central roi_width of the image counts, so lane edges at the sides don't trigger it.
    Returns None when no row qualifies. Hue is OpenCV's 0-179 scale.
    """
    import cv2

    h, w = bgr.shape[:2]
    x0, x1 = int(w * (1 - roi_width) / 2), int(w * (1 + roi_width) / 2)
    hsv = cv2.cvtColor(bgr[:, x0:x1], cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(hsv_lo, dtype=np.uint8), np.array(hsv_hi, dtype=np.uint8))
    rows = np.nonzero(mask.mean(axis=1) / 255.0 >= min_fraction)[0]
    if len(rows) == 0:
        return None
    return float(rows.max() + 1) / h


def tape_mask(bgr: np.ndarray, hsv_lo: Sequence[int], hsv_hi: Sequence[int]) -> np.ndarray:
    """The thresholded mask, for tuning the colour ranges."""
    import cv2

    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, np.array(hsv_lo, dtype=np.uint8), np.array(hsv_hi, dtype=np.uint8))
