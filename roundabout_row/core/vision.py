"""Image decoding and color-mask geometry for steering lines and tape markers."""
from __future__ import annotations

from typing import List, Optional, Sequence, Tuple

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


def component_bottom_row(bgr: np.ndarray, hsv_lo: Sequence[int], hsv_hi: Sequence[int],
                        min_area_fraction: float = 0.005, roi_width: float = 0.9) -> Optional[float]:
    """Bottom row of the largest sufficiently large connected tape-colour component.

    The minimum area is a fraction of the cropped image area. Only the central
    ``roi_width`` of the image is considered.
    """
    import cv2

    if not 0.0 < min_area_fraction <= 1.0:
        raise ValueError("min_area_fraction must be greater than 0 and at most 1")
    if not 0.0 < roi_width <= 1.0:
        raise ValueError("roi_width must be greater than 0 and at most 1")

    h, w = bgr.shape[:2]
    x0, x1 = int(w * (1 - roi_width) / 2), int(w * (1 + roi_width) / 2)
    hsv = cv2.cvtColor(bgr[:, x0:x1], cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(hsv_lo, dtype=np.uint8), np.array(hsv_hi, dtype=np.uint8))
    count, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if count <= 1:
        return None

    areas = stats[1:, cv2.CC_STAT_AREA]
    largest = int(np.argmax(areas)) + 1
    if areas[largest - 1] < min_area_fraction * mask.size:
        return None
    bottom = stats[largest, cv2.CC_STAT_TOP] + stats[largest, cv2.CC_STAT_HEIGHT]
    return float(bottom) / h


def tape_mask(bgr: np.ndarray, hsv_lo: Sequence[int], hsv_hi: Sequence[int]) -> np.ndarray:
    """The thresholded mask, for tuning the colour ranges."""
    return color_masks(bgr, [(hsv_lo, hsv_hi)])[0]


def color_masks(bgr: np.ndarray,
                ranges: Sequence[Tuple[Sequence[int], Sequence[int]]]) -> List[np.ndarray]:
    """Create several HSV masks from one image conversion."""
    import cv2

    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return [cv2.inRange(hsv, np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))
            for lo, hi in ranges]


def centroid_from_mask(mask: np.ndarray, camera_centerline: float = 0.55, crop_width: float = 0.7,
                       roi_top: float = 0.5, roi_bottom: float = 0.9, min_row_pixels: int = 3,
                       min_valid_rows: int = 5) -> Optional[float]:
    """Normalized horizontal error of a coloured line in the lower camera ROI.

    Positive means the line is to the right of camera_centerline. Rows with too few
    matching pixels are ignored; the median row-centre limits the effect of stray pixels.
    """
    if mask.ndim != 2:
        raise ValueError("centroid mask must be a single-channel image")
    if not 0.0 < camera_centerline < 1.0:
        raise ValueError("camera_centerline must be between 0 and 1")
    if not 0.0 < crop_width <= 1.0:
        raise ValueError("crop_width must be greater than 0 and at most 1")
    if not 0.0 <= roi_top < roi_bottom <= 1.0:
        raise ValueError("ROI bounds must satisfy 0 <= roi_top < roi_bottom <= 1")
    if min_row_pixels < 1 or min_valid_rows < 1:
        raise ValueError("minimum pixel and row counts must be positive")

    height, width = mask.shape
    center_x = camera_centerline * width
    half_crop = crop_width * width / 2.0
    x0, x1 = max(0, int(center_x - half_crop)), min(width, int(center_x + half_crop))
    y0, y1 = int(height * roi_top), int(np.ceil(height * roi_bottom))
    roi = mask[y0:y1, x0:x1] > 0
    counts = roi.sum(axis=1)
    valid = counts >= min_row_pixels
    if np.count_nonzero(valid) < min_valid_rows:
        return None

    xs = np.arange(x0, x1)
    row_centres = (roi[valid] * xs).sum(axis=1) / counts[valid]
    error = (float(np.median(row_centres)) - center_x) / center_x
    return float(np.clip(error, -1.0, 1.0))
