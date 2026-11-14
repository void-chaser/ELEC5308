"""Readable side-by-side OpenCV dashboard without changing Webots world files."""
from __future__ import annotations

import cv2
import numpy as np


def compose_dashboard(camera_view: np.ndarray, telemetry: np.ndarray) -> np.ndarray:
    """Preserve both panels' native detail instead of upscaling a 200x150 Display."""
    if (camera_view is None or telemetry is None
            or camera_view.ndim != 3 or telemetry.ndim != 3
            or camera_view.shape[2] != 3 or telemetry.shape[2] != 3):
        raise ValueError("Camera and telemetry must be BGR images")
    height = max(camera_view.shape[0], telemetry.shape[0])
    if height <= 0:
        raise ValueError("Empty dashboard image")
    # Preserve each native pixel; pad shorter panel rather than resize.
    left = np.zeros((height, camera_view.shape[1], 3), dtype=np.uint8)
    right = np.zeros((height, telemetry.shape[1], 3), dtype=np.uint8)
    left[:camera_view.shape[0]] = camera_view
    right[:telemetry.shape[0]] = telemetry
    return cv2.hconcat([left, right])
