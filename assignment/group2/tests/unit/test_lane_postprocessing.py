"""Unit tests for segmentation-mask lane-boundary extraction."""

from __future__ import annotations

from itertools import pairwise

import cv2
import numpy as np
import pytest

from group2_autonomy.perception.lane_postprocessing import LaneMaskPostProcessor


def _draw_boundary(
    probability_map: np.ndarray,
    points: np.ndarray,
    *,
    probability: float = 0.95,
    thickness: int = 3,
) -> None:
    rounded_points = np.rint(points).astype(np.int32).reshape((-1, 1, 2))
    cv2.polylines(
        probability_map,
        [rounded_points],
        isClosed=False,
        color=probability,
        thickness=thickness,
    )


def _straight_probability_map() -> np.ndarray:
    probability_map = np.zeros((120, 200), dtype=np.float32)
    y_values = np.linspace(119, 50, 30)

    left = np.column_stack((70.0 + 0.15 * (119.0 - y_values), y_values))
    right = np.column_stack((130.0 - 0.15 * (119.0 - y_values), y_values))

    _draw_boundary(probability_map, left)
    _draw_boundary(probability_map, right)
    return probability_map


def test_extracts_straight_ego_lane() -> None:
    """The closest markings around the image centre define the ego lane."""
    result = LaneMaskPostProcessor().extract(_straight_probability_map())

    assert len(result.left_boundary) == 8
    assert len(result.right_boundary) == 8
    assert result.confidence > 0.8

    for left_point, right_point in zip(
        result.left_boundary,
        result.right_boundary,
        strict=True,
    ):
        assert left_point[0] < right_point[0]


def test_selects_inner_boundaries_when_distractors_exist() -> None:
    """Outer road markings must not replace the closest ego-lane boundaries."""
    probability_map = _straight_probability_map()
    y_values = np.linspace(119, 50, 30)
    _draw_boundary(probability_map, np.column_stack((np.full_like(y_values, 20), y_values)))
    _draw_boundary(probability_map, np.column_stack((np.full_like(y_values, 180), y_values)))

    result = LaneMaskPostProcessor().extract(probability_map)

    assert result.left_boundary[0][0] == pytest.approx(70.0, abs=5.0)
    assert result.right_boundary[0][0] == pytest.approx(130.0, abs=5.0)


def test_tracks_s_curve_across_image_centre() -> None:
    """Continuity should preserve boundary identity after both sides move right."""
    probability_map = np.zeros((140, 220), dtype=np.float32)
    y_values = np.linspace(139, 60, 80)
    progress = (139.0 - y_values) / (139.0 - 60.0)

    left_x = 75.0 + 65.0 * progress**2
    right_x = 145.0 + 55.0 * progress**2

    _draw_boundary(probability_map, np.column_stack((left_x, y_values)))
    _draw_boundary(probability_map, np.column_stack((right_x, y_values)))

    result = LaneMaskPostProcessor(maximum_jump_ratio=0.18).extract(probability_map)

    assert result.left_boundary
    assert result.right_boundary
    assert result.left_boundary[-1][0] > probability_map.shape[1] / 2.0
    assert result.left_boundary[-1][0] < result.right_boundary[-1][0]


def test_drops_weaker_boundary_when_tracks_do_not_share_vertical_range() -> None:
    """Disjoint lane fragments must not be reported as a high-confidence pair."""
    probability_map = np.zeros((120, 200), dtype=np.float32)
    left_y = np.linspace(75, 55, 24)
    right_y = np.linspace(119, 82, 40)

    _draw_boundary(
        probability_map,
        np.column_stack((np.full_like(left_y, 70.0), left_y)),
    )
    _draw_boundary(
        probability_map,
        np.column_stack((np.full_like(right_y, 130.0), right_y)),
    )

    result = LaneMaskPostProcessor().extract(probability_map)

    assert result.left_boundary == ()
    assert result.right_boundary
    assert result.confidence <= 0.5


def test_tracks_dashed_boundary_across_missing_rows() -> None:
    """Short gaps should not terminate a spatially consistent boundary track."""
    probability_map = _straight_probability_map()
    probability_map[75:88, 110:150] = 0.0

    result = LaneMaskPostProcessor(maximum_jump_ratio=0.16).extract(probability_map)

    assert result.left_boundary
    assert result.right_boundary
    assert result.confidence >= 0.5


def test_returns_single_supported_boundary() -> None:
    """One reliable side should remain available for centreline estimation."""
    probability_map = _straight_probability_map()
    probability_map[:, 100:] = 0.0

    result = LaneMaskPostProcessor().extract(probability_map)

    assert result.left_boundary
    assert result.right_boundary == ()
    assert 0.0 < result.confidence <= 0.5


def test_empty_mask_returns_empty_boundaries() -> None:
    """An empty segmentation must produce an explicit zero-confidence miss."""
    probability_map = np.zeros((120, 200), dtype=np.float32)

    result = LaneMaskPostProcessor().extract(probability_map)

    assert result.left_boundary == ()
    assert result.right_boundary == ()
    assert result.confidence == 0.0


@pytest.mark.parametrize(
    ("probability_map", "error", "message"),
    [
        (np.zeros((2, 3, 1), dtype=np.float32), ValueError, "two-dimensional"),
        (np.empty((0, 3), dtype=np.float32), ValueError, "empty"),
        (np.full((2, 3), np.nan, dtype=np.float32), ValueError, "finite"),
        (np.full((2, 3), 1.1, dtype=np.float32), ValueError, "between 0 and 1"),
        (np.full((2, 3), "lane", dtype="<U4"), TypeError, "numeric"),
    ],
)
def test_rejects_invalid_probability_maps(
    probability_map: np.ndarray,
    error: type[Exception],
    message: str,
) -> None:
    """Malformed model output must not silently create lane geometry."""
    with pytest.raises(error, match=message):
        LaneMaskPostProcessor().extract(probability_map)


def test_boundary_points_are_ordered_from_near_to_far() -> None:
    """Image rows should decrease so projected forward distances can increase."""
    result = LaneMaskPostProcessor().extract(_straight_probability_map())

    for boundary in (result.left_boundary, result.right_boundary):
        y_values = [point[1] for point in boundary]
        assert all(first > second for first, second in pairwise(y_values))


@pytest.mark.parametrize(
    ("keyword", "value"),
    [
        ("threshold", float("nan")),
        ("roi_top_ratio", 1.0),
        ("sample_count", 1),
        ("minimum_band_support", 0),
        ("maximum_jump_ratio", 0.0),
        ("minimum_boundary_points", 1),
        ("output_point_count", 1),
        ("vertical_close_kernel", 4),
    ],
)
def test_rejects_invalid_configuration(keyword: str, value: object) -> None:
    """Invalid extraction configuration should fail during construction."""
    with pytest.raises(ValueError):
        LaneMaskPostProcessor(**{keyword: value})
