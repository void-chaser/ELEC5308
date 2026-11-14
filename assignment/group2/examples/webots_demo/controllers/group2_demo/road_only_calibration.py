"""Static lateral calibration for the road-only corridor centreline.

The ego-corridor head returns a corridor whose centre is consistently left of the declared lane
centre by about 0.10 m on the road-only test lane. The bias was measured with the vehicle held
still at three lateral positions and two longitudinal positions, against the declared map lane,
and validated on three held-out poses (lateral quarter-offsets and a third longitudinal
position). It is a constant lateral bias: the model's offsets from -0.5 m to +0.5 m become
symmetric after subtracting it.

This is a perception-output calibration, not a map-feedback controller. The evaluation lane
centre stays the declared map centre; no map error is fed to steering. It is applied only in the
authorised road-only mode and is recorded in every frame and run manifest. Legacy modes are
untouched.

Parameters come from the 2026-11-05 static experiment
(docs/issue49-evidence/20261105-offset-diagnosis/static_analysis.json); the fit on the six
calibration poses gives 0.0992 m, and the worst held-out residual after subtraction is 0.013 m.
"""
from __future__ import annotations

import math
from dataclasses import replace

from group2_autonomy.core import LaneResult, PerceptionResult

ENV_DISABLE = "GROUP2_ROAD_ONLY_CALIBRATION"

#: Mean model-minus-map lateral offset at the lane centre, metres (positive = model left).
CORRIDOR_LATERAL_BIAS_M = 0.099206

#: Where the value came from, for the run record and the design document.
CALIBRATION_SOURCE = "static_perception_20261105_6cal_3validation"


def enabled(environ) -> bool:
    """Calibration is on in the road-only test unless explicitly disabled."""
    return str(environ.get(ENV_DISABLE, "1")).strip() != "0"


def calibrate_lane_result(lane: LaneResult,
                           bias_m: float = CORRIDOR_LATERAL_BIAS_M) -> LaneResult:
    """Shift a lane result right by the measured constant corridor bias.

    The forward coordinate is unchanged. The same shift is applied to the centreline and to
    both boundaries so every consumer sees one consistent geometry. The lane pose scalars are
    recomputed from the corrected centreline, not copied from the uncorrected one.

    bias_m names the profile being applied; the default is the accepted road-only value. The
    junction mode selects a profile per expected lane (a lane with no validated profile gets
    no correction), so the same verified arithmetic is reused without extending its scope.
    """
    if not math.isfinite(float(bias_m)):
        raise ValueError("bias_m must be finite")
    shift = -float(bias_m)
    centreline = tuple((f, lateral + shift) for f, lateral in lane.centreline)
    if not centreline:
        return lane
    first, last = centreline[0], centreline[-1]
    heading = math.atan2(last[1] - first[1], last[0] - first[0])
    nearest = min(centreline, key=lambda point: point[0])
    return replace(
        lane,
        centreline=centreline,
        left_boundary=tuple((f, lateral + shift) for f, lateral in lane.left_boundary),
        right_boundary=tuple((f, lateral + shift) for f, lateral in lane.right_boundary),
        lateral_offset_m=float(nearest[1]),
        heading_error_rad=float(heading),
    )


def apply(result: PerceptionResult) -> PerceptionResult:
    """Calibrate the lane channel of one perception result; other channels are untouched."""
    return apply_bias(result, CORRIDOR_LATERAL_BIAS_M)


def apply_bias(result: PerceptionResult, bias_m: float) -> PerceptionResult:
    """Calibrate the lane channel with an explicit profile bias; other channels are untouched."""
    if result.lane_result is None or not result.lane_result.centreline:
        return result
    return replace(result, lane_result=calibrate_lane_result(result.lane_result, bias_m))
