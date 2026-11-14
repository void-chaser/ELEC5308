"""Geometry utilities used by the lab and autograder."""

from __future__ import annotations
import numpy as np


def _as_box(box: np.ndarray | list[float] | tuple[float, ...]) -> np.ndarray:
    arr = np.asarray(box, dtype=float)
    if arr.shape != (4,):
        raise ValueError("Each box must contain exactly four values: [x1, y1, x2, y2].")
    return arr


def box_iou(box_a, box_b) -> float:
    """Return intersection over union for two ``[x1, y1, x2, y2]`` boxes.

    Degenerate boxes have zero area. The result is always in ``[0, 1]``.
    This function is complete and may be used by the mandatory task.
    """
    a = _as_box(box_a)
    b = _as_box(box_b)

    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b

    intersection_width = max(0.0, min(ax2, bx2) - max(ax1, bx1))
    intersection_height = max(0.0, min(ay2, by2) - max(ay1, by1))
    intersection = intersection_width * intersection_height

    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    union = area_a + area_b - intersection

    if union <= 0.0:
        return 0.0
    return float(intersection / union)
