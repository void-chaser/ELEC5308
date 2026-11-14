"""Real road-model check on recorded forward-camera frames (no Webots).

This test runs the committed road-perception checkpoint on two recorded city
frames and checks the metric centreline that the road-only planner consumes.
It is skipped when the checkpoint or the frames are not present, so a checkout
without model weights still passes the rest of the suite.

It is not a closed-loop driving result. The frames are recorded in a near
centred pose, so they check the perception-to-planner path, not lateral tracking.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
CHECKPOINT = REPO / "checkpoints" / "road_perception" / "inference_fp32.pt"
FRAMES = (
    REPO / "docs" / "perf-evidence" / "20261104-city-rtf-ab" / "lane-amp" / "frames" / "frame_000682.jpg",
    REPO / "docs" / "perf-evidence" / "20261104-city-rtf-ab" / "lane-amp" / "frames" / "frame_003409.jpg",
)
DEMO_HFOV_RAD = 1.0
DEMO_CAMERA_HEIGHT_M = 1.7178
DEMO_FORWARD_OFFSET_M = 1.72

pytestmark = pytest.mark.skipif(
    not CHECKPOINT.is_file() or not all(frame.is_file() for frame in FRAMES),
    reason="road-perception checkpoint or recorded frames are not available",
)


def _camera_info(height: int, width: int) -> dict:
    vertical = 2.0 * math.atan((height / width) * math.tan(DEMO_HFOV_RAD / 2.0))
    return {
        "projection_model": "perspective",
        "width": width,
        "height": height,
        "colour_order": "RGB",
        "horizontal_fov_rad": DEMO_HFOV_RAD,
        "vertical_fov_rad": vertical,
        "camera_height_m": DEMO_CAMERA_HEIGHT_M,
        "camera_pitch_rad": 0.0,
        "camera_forward_offset_m": DEMO_FORWARD_OFFSET_M,
    }


@pytest.fixture(scope="module")
def detector():
    from group2_autonomy.perception.lane_backend import create_lane_detector

    return create_lane_detector(
        backend="multitask_corridor",
        checkpoint_path=CHECKPOINT,
        device="cpu",
        fallback_lane_width_m=3.5,
        use_cuda_amp=False,
    )


@pytest.mark.parametrize("frame_path", FRAMES, ids=[p.name for p in FRAMES])
def test_real_model_produces_a_valid_metric_centreline(detector, frame_path):
    import numpy as np
    from PIL import Image

    from group2_autonomy.core import ImageFrame
    from group2_autonomy.planning.basic_planner import BasicPlanner

    image = np.asarray(Image.open(frame_path).convert("RGB"))
    height, width = image.shape[:2]
    frame = ImageFrame(image=image, timestamp=1.0, frame_id=1,
                       camera_info=_camera_info(height, width))
    result = detector.detect(frame)
    assert detector.last_diagnostics["projection_metadata_valid"] is True
    assert result.confidence >= 0.5
    points = result.centreline
    assert len(points) >= 10
    assert all(math.isfinite(x) and math.isfinite(y) for x, y in points)
    forward = [x for x, _ in points]
    assert max(forward) - min(forward) >= 10.0  # continuous forward extent in metres
    assert all(x > 0.0 for x in forward)  # ahead of the camera origin

    planner = BasicPlanner(cruise_speed_mps=8.0, smoothing_window=1, road_only_vision=True)
    from group2_autonomy.core import PerceptionResult, VehicleState

    state = VehicleState(speed_mps=5.0, position=(0.0, 0.0), heading_rad=0.0,
                         yaw_rate_rad_s=0.0, timestamp=1.0)
    for step in range(6):
        t = 1.0 + 0.1 * step
        state = VehicleState(speed_mps=5.0, position=(0.0, 0.0), heading_rad=0.0,
                             yaw_rate_rad_s=0.0, timestamp=t)
        path = planner.plan(state, PerceptionResult(timestamp=t, lane_result=result,
                                                    segmentation_result=None, detections=()))
    assert planner.last_path_source == "ego_corridor"
    assert planner.last_road_only_validity == "valid"
    assert path.emergency_stop is False
    assert path.target_speed_mps > 0.0
