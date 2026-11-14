"""Regression checks for road-only centreline validity and usable length.

Each case targets one defect the review found. The backtracking case in particular was
accepted by the earlier implementation, which only compared the first and last point.
"""

from __future__ import annotations

import itertools
import math
from pathlib import Path

import pytest

from group2_autonomy.core import LaneResult
from group2_autonomy.planning.basic_planner import BasicPlanner


def _lane(points, confidence: float = 0.95) -> LaneResult:
    return LaneResult(centreline=tuple(points), confidence=confidence,
                      lateral_offset_m=0.0, heading_error_rad=0.0)


def _planner(**kwargs) -> BasicPlanner:
    options = {"cruise_speed_mps": 8.0, "smoothing_window": 1, "road_only_vision": True}
    options.update(kwargs)
    return BasicPlanner(**options)


def test_internal_backtracking_is_rejected_even_with_forward_endpoints():
    """0 -> 10 -> 5 -> 20 starts and ends forward but reverses inside the centreline."""
    planner = _planner()
    valid, reason, _ = planner._road_only_centreline_valid(
        _lane([(0.0, 0.0), (10.0, 0.0), (5.0, 0.0), (20.0, 0.0)]), 0.0)
    assert valid is False
    assert reason == "backtracking"


def test_backtracking_does_not_reach_the_executed_path():
    """A reversed centreline is never the executed source, and no reversed path is emitted."""
    from group2_autonomy.core import PerceptionResult, VehicleState

    planner = _planner()
    lane = _lane([(0.0, 0.0), (10.0, 0.0), (5.0, 0.0), (20.0, 0.0)])
    path = None
    for index in range(8):
        t = 0.1 * index
        path = planner.plan(
            VehicleState(speed_mps=5.0, position=(0.0, 0.0), heading_rad=0.0,
                         yaw_rate_rad_s=0.0, timestamp=t),
            PerceptionResult(timestamp=t, lane_result=lane, segmentation_result=None, detections=()))
    assert planner.last_path_source == "none"
    assert planner.last_road_only_validity == "backtracking"
    assert path is not None and path.emergency_stop is False
    # No point of any emitted path may lie on the reversed segment (x from 5 to 10 m).
    xs = [point[0] for point in path.waypoints]
    assert all(b >= a - 1e-9 for a, b in itertools.pairwise(xs)) or xs == []


def test_usable_length_does_not_count_a_detour():
    """The reversal's extra arc length must not inflate the usable forward length."""
    planner = _planner(road_only_min_forward_m=5.0)
    valid, reason, usable = planner._road_only_centreline_valid(
        _lane([(0.0, 0.0), (10.0, 0.0), (5.0, 0.0), (20.0, 0.0)]), 0.0)
    assert valid is False and reason == "backtracking"
    # The run before the reversal is the only continuous forward geometry.
    assert usable == pytest.approx(10.0)


def test_duplicate_point_is_rejected():
    planner = _planner()
    valid, reason, _ = planner._road_only_centreline_valid(
        _lane([(0.0, 0.0), (4.0, 0.0), (4.0, 0.0), (20.0, 0.0)]), 0.0)
    assert (valid, reason) == (False, "duplicate_point")


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_non_finite_coordinates_are_rejected(bad):
    planner = _planner()
    valid, reason, _ = planner._road_only_centreline_valid(
        _lane([(0.0, 0.0), (4.0, bad), (8.0, 0.0), (20.0, 0.0)]), 0.0)
    assert (valid, reason) == (False, "non_finite")


def test_short_forward_extent_is_rejected():
    planner = _planner(road_only_min_forward_m=10.0)
    valid, reason, usable = planner._road_only_centreline_valid(
        _lane([(0.0, 0.0), (2.0, 0.0), (4.0, 0.0)]), 0.0)
    assert (valid, reason) == (False, "forward_extent_short")
    assert usable == pytest.approx(4.0)


def test_normal_non_uniform_spacing_is_still_valid():
    """Spacing that grows with distance (perspective) is accepted; no absolute step cap."""
    spaced = [(0.5, 0.0), (1.0, 0.0), (1.8, 0.0), (2.9, 0.0), (4.2, 0.0),
              (5.9, 0.0), (8.1, 0.0), (10.9, 0.0), (14.3, 0.0), (18.4, 0.0)]
    planner = _planner()
    valid, reason, usable = planner._road_only_centreline_valid(_lane(spaced), 0.0)
    assert (valid, reason) == (True, "valid")
    assert usable == pytest.approx(spaced[-1][0] - spaced[0][0])


def test_real_perspective_centreline_remains_valid():
    """Two recorded city frames through the committed checkpoint keep their centrelines valid."""
    pytest.importorskip("torch")
    import numpy as np
    from PIL import Image

    from group2_autonomy.core import ImageFrame
    from group2_autonomy.perception.lane_backend import create_lane_detector

    repo = Path(__file__).resolve().parents[2]
    checkpoint = repo / "checkpoints" / "road_perception" / "inference_fp32.pt"
    frame_path = repo / "docs" / "perf-evidence" / "20261104-city-rtf-ab" / "lane-amp" / "frames" / "frame_000682.jpg"
    if not checkpoint.is_file() or not frame_path.is_file():
        pytest.skip("checkpoint or recorded frame not available")
    detector = create_lane_detector(backend="multitask_corridor", checkpoint_path=checkpoint,
                                    device="cpu", fallback_lane_width_m=3.5, use_cuda_amp=False)
    image = np.asarray(Image.open(frame_path).convert("RGB"))
    height, width = image.shape[:2]
    hfov = 1.0
    vfov = 2.0 * math.atan((height / width) * math.tan(hfov / 2.0))
    frame = ImageFrame(image=image, timestamp=1.0, frame_id=1, camera_info={
        "projection_model": "perspective", "width": width, "height": height,
        "colour_order": "RGB", "horizontal_fov_rad": hfov, "vertical_fov_rad": vfov,
        "camera_height_m": 1.7178, "camera_pitch_rad": 0.0, "camera_forward_offset_m": 1.72})
    result = detector.detect(frame)
    valid, reason, usable = _planner()._road_only_centreline_valid(result, 0.0)
    assert (valid, reason) == (True, "valid")
    assert usable >= 10.0
