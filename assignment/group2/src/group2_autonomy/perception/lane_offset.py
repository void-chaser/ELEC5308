"""Detected-lane lateral offset shared by lane perception backends."""

import math

from group2_autonomy.core.types import Point2D


def lateral_offset(centreline: tuple[Point2D, ...]) -> float | None:
    """Return the nearest forward sample's lateral coordinate, positive left.

    This is a detected-lane sample, not an extrapolation to the vehicle origin
    or the target-lane offset required for a lane change.
    Keep unavailable or non-finite metric geometry out of the scalar interface.
    Backend acceptance and temporal fallback policies remain with each detector.
    """
    if len(centreline) < 2:
        return None
    if any(not (math.isfinite(x) and math.isfinite(y)) or x < 0 for x, y in centreline):
        return None
    return float(min(centreline, key=lambda point: point[0])[1])
