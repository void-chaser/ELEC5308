"""Unit tests for the baseline lane detector."""

import warnings

import cv2
import numpy as np
import pytest
from numpy.exceptions import RankWarning

from group2_autonomy.core.types import ImageFrame
from group2_autonomy.perception.lane import LaneDetector


def test_lane_detector_handles_blank_image() -> None:
    """Blank images should return an empty but valid lane result."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=0,
    )

    detector = LaneDetector()
    result = detector.detect(frame)

    assert result.left_boundary == ()
    assert result.right_boundary == ()
    assert result.centreline == ()
    assert result.confidence == 0.0


def test_lane_detector_detects_simple_synthetic_lanes() -> None:
    """Simple synthetic lane lines should produce left/right boundaries."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    cv2.line(
        image,
        (180, 479),
        (280, 288),
        (255, 255, 255),
        8,
    )

    cv2.line(
        image,
        (460, 479),
        (360, 288),
        (255, 255, 255),
        8,
    )

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=1,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()
    result = detector.detect(frame)

    assert result.left_boundary
    assert result.right_boundary
    assert result.centreline
    assert result.confidence == 1.0


def test_pixel_to_local_ground_projects_centre_pixel() -> None:
    """A pixel below the horizon should project to the ground in metres."""

    result = LaneDetector._pixel_to_local_ground(
        (320.0, 400.0),
        image_width=640,
        image_height=480,
        horizontal_fov_rad=np.pi / 2.0,
        vertical_fov_rad=np.pi / 2.0,
        camera_height_m=1.5,
        camera_pitch_rad=0.0,
    )

    assert result is not None

    forward_m, lateral_m = result

    assert forward_m > 0.0
    assert lateral_m == pytest.approx(0.0)


def test_lane_detector_without_camera_metadata_returns_empty_lane() -> None:
    """Lane pixels must not be returned as local-metre coordinates."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    cv2.line(
        image,
        (180, 479),
        (280, 288),
        (255, 255, 255),
        8,
    )

    cv2.line(
        image,
        (460, 479),
        (360, 288),
        (255, 255, 255),
        8,
    )

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=2,
    )

    result = LaneDetector().detect(frame)

    assert result.left_boundary == ()
    assert result.right_boundary == ()
    assert result.centreline == ()
    assert result.confidence == 0.0


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("horizontal_fov_rad", 0.0),
        ("vertical_fov_rad", 0.0),
        ("camera_height_m", -1.5),
        ("camera_pitch_rad", float("inf")),
        ("horizontal_fov_rad", float("nan")),
        ("camera_height_m", True),
    ],
)
def test_lane_detector_rejects_invalid_projection_metadata(
    field: str,
    value: float,
) -> None:
    """Invalid projection metadata should produce an empty lane result."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    cv2.line(
        image,
        (180, 479),
        (280, 288),
        (255, 255, 255),
        8,
    )

    cv2.line(
        image,
        (460, 479),
        (360, 288),
        (255, 255, 255),
        8,
    )

    camera_info = {
        "projection_model": "perspective",
        "horizontal_fov_rad": np.pi / 2.0,
        "vertical_fov_rad": np.pi / 2.0,
        "camera_height_m": 1.5,
        "camera_pitch_rad": 0.0,
    }

    camera_info[field] = value

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=3,
        camera_info=camera_info,
    )

    result = LaneDetector().detect(frame)

    assert result.left_boundary == ()
    assert result.right_boundary == ()
    assert result.centreline == ()
    assert result.confidence == 0.0


def test_pixel_to_local_ground_centre_pixel_exact_distance() -> None:
    """Centre pixel below the horizon should project to an exact distance."""

    result = LaneDetector._pixel_to_local_ground(
        (320.0, 400.0),
        image_width=640,
        image_height=480,
        horizontal_fov_rad=np.pi / 2.0,
        vertical_fov_rad=np.pi / 2.0,
        camera_height_m=1.5,
        camera_pitch_rad=0.0,
    )

    assert result is not None

    forward_m, lateral_m = result

    assert forward_m == pytest.approx(2.25)
    assert lateral_m == pytest.approx(0.0)


def test_pixel_to_local_ground_lateral_sign_convention() -> None:
    """Image-left is positive lateral and image-right is negative."""

    left = LaneDetector._pixel_to_local_ground(
        (220.0, 400.0),
        image_width=640,
        image_height=480,
        horizontal_fov_rad=np.pi / 2.0,
        vertical_fov_rad=np.pi / 2.0,
        camera_height_m=1.5,
        camera_pitch_rad=0.0,
    )

    right = LaneDetector._pixel_to_local_ground(
        (420.0, 400.0),
        image_width=640,
        image_height=480,
        horizontal_fov_rad=np.pi / 2.0,
        vertical_fov_rad=np.pi / 2.0,
        camera_height_m=1.5,
        camera_pitch_rad=0.0,
    )

    assert left is not None
    assert right is not None

    _, left_lateral_m = left
    _, right_lateral_m = right

    assert left_lateral_m > 0.0
    assert right_lateral_m < 0.0
    assert abs(left_lateral_m) == pytest.approx(abs(right_lateral_m))


def test_pixel_to_local_ground_with_downward_camera_pitch() -> None:
    """Non-zero downward pitch should affect the full camera ray."""

    result = LaneDetector._pixel_to_local_ground(
        (420.0, 300.0),
        image_width=640,
        image_height=480,
        horizontal_fov_rad=np.pi / 2.0,
        vertical_fov_rad=np.pi / 2.0,
        camera_height_m=1.5,
        camera_pitch_rad=np.deg2rad(15.0),
    )

    assert result is not None

    forward_m, lateral_m = result

    assert forward_m == pytest.approx(2.702039260394133)
    assert lateral_m == pytest.approx(-0.9369368977860897)


def test_lane_confidence_recomputed_after_projection(monkeypatch) -> None:
    """Confidence should reflect geometry that remains after projection."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    cv2.line(
        image,
        (180, 479),
        (280, 288),
        (255, 255, 255),
        8,
    )

    cv2.line(
        image,
        (460, 479),
        (360, 288),
        (255, 255, 255),
        8,
    )

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=4,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    monkeypatch.setattr(
        LaneDetector,
        "_project_points_to_local",
        classmethod(lambda cls, points, **kwargs: ()),
    )

    result = LaneDetector().detect(frame)

    assert result.left_boundary == ()
    assert result.right_boundary == ()
    assert result.centreline == ()
    assert result.confidence == 0.0


def test_lane_confidence_ignores_single_projected_point(monkeypatch) -> None:
    """A single projected point must not count as a detected lane boundary."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=99,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()

    projected_results = iter(
        (
            ((1.0, 0.5),),  # left boundary: only one point
            (),  # right boundary: empty
            (),  # centreline: empty
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    result = detector.detect(frame)

    assert result.left_boundary == ()
    assert result.right_boundary == ()
    assert result.centreline == ()
    assert result.confidence == 0.0


def test_average_line_preserves_curvature() -> None:
    """Curved lane segments should produce a multi-point curved boundary."""

    lines = [
        (180, 479, 210, 420),
        (210, 420, 245, 360),
        (245, 360, 290, 300),
        (290, 300, 345, 288),
    ]

    boundary = LaneDetector._average_line(
        lines,
        image_height=480,
    )

    assert len(boundary) > 2

    x_values = np.asarray([point[0] for point in boundary], dtype=float)
    y_values = np.asarray([point[1] for point in boundary], dtype=float)

    linear_fit = np.polyfit(y_values, x_values, deg=1)
    fitted_x = np.polyval(linear_fit, y_values)

    assert not np.allclose(
        x_values,
        fitted_x,
        atol=1.0,
    )


def test_average_line_handles_degenerate_inlier_refit_without_rank_warning() -> None:
    """Degenerate inliers should fall back safely without emitting RankWarning."""

    lines = [
        (128, 469, 187, 302),
        (255, 385, 270, 322),
        (72, 469, 147, 392),
    ]

    with warnings.catch_warnings():
        warnings.simplefilter("error", RankWarning)

        boundary = LaneDetector._average_line(
            lines,
            image_height=480,
        )

    assert boundary

    boundary_array = np.asarray(
        boundary,
        dtype=float,
    )

    assert np.all(np.isfinite(boundary_array))
    # With only two independent inlier y coordinates, the safe fallback
    # must be linear rather than an underdetermined quadratic.
    x_values = boundary_array[:, 0]

    assert np.allclose(
        np.diff(x_values, n=2),
        0.0,
        atol=1.0e-8,
    )


def test_average_line_rejects_degenerate_narrow_inliers() -> None:
    """Degenerate inliers with narrow coverage should produce no boundary."""

    lines = [
        (74, 440, 193, 288),
        (168, 300, 189, 288),
        (64, 420, 110, 380),
        (279, 400, 260, 424),
    ]

    with warnings.catch_warnings():
        warnings.simplefilter("error", RankWarning)

        boundary = LaneDetector._average_line(
            lines,
            image_height=480,
        )

    assert boundary == ()


def test_lane_detector_builds_multi_point_centreline(monkeypatch) -> None:
    """Centreline should preserve multiple points from both lane boundaries."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=100,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()
    projected_results = iter(
        (
            (
                (4.0, 1.5),
                (6.0, 1.8),
                (8.0, 2.2),
                (10.0, 2.8),
            ),
            (
                (4.0, -1.5),
                (6.0, -1.2),
                (8.0, -0.8),
                (10.0, -0.2),
            ),
            (
                (4.0, 0.0),
                (6.0, 0.3),
                (8.0, 0.7),
                (10.0, 1.3),
            ),
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    result = detector.detect(frame)

    assert len(result.left_boundary) == 4
    assert len(result.right_boundary) == 4
    assert len(result.centreline) == 4


def test_lane_detector_estimates_centreline_from_left_boundary(
    monkeypatch,
) -> None:
    """A left-only boundary should still produce an estimated centreline."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=101,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()
    lane_width_m = detector.lane_width_m
    half_lane_width_m = lane_width_m / 2.0

    left_boundary = (
        (4.0, 2.0),
        (6.0, 2.2),
        (8.0, 2.5),
    )

    projected_results = iter(
        (
            left_boundary,
            (),
            (),
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    result = detector.detect(frame)

    assert result.left_boundary == left_boundary
    assert result.right_boundary == ()
    assert len(result.centreline) == len(left_boundary)
    assert result.confidence == 0.5

    for boundary_point, centre_point in zip(
        left_boundary,
        result.centreline,
        strict=True,
    ):
        assert centre_point[0] == pytest.approx(boundary_point[0])
        assert centre_point[1] == pytest.approx(boundary_point[1] - half_lane_width_m)


def test_lane_detector_estimates_centreline_from_right_boundary(
    monkeypatch,
) -> None:
    """A right-only boundary should still produce an estimated centreline."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=102,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()
    lane_width_m = detector.lane_width_m
    half_lane_width_m = lane_width_m / 2.0

    right_boundary = (
        (4.0, -2.0),
        (6.0, -2.2),
        (8.0, -2.5),
    )

    projected_results = iter(
        (
            (),
            right_boundary,
            (),
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    result = detector.detect(frame)

    assert result.left_boundary == ()
    assert result.right_boundary == right_boundary
    assert len(result.centreline) == len(right_boundary)
    assert result.confidence == 0.5

    for boundary_point, centre_point in zip(
        right_boundary,
        result.centreline,
        strict=True,
    ):
        assert centre_point[0] == pytest.approx(boundary_point[0])
        assert centre_point[1] == pytest.approx(boundary_point[1] + half_lane_width_m)


@pytest.mark.parametrize(
    "lane_width_m",
    [
        0.0,
        -1.0,
        float("nan"),
        float("inf"),
        float("-inf"),
    ],
)
def test_lane_detector_rejects_invalid_lane_width(lane_width_m: float) -> None:
    """Lane width must be finite and greater than zero."""

    with pytest.raises(ValueError, match="lane_width_m must be finite and greater than zero"):
        LaneDetector(lane_width_m=lane_width_m)


def test_lane_detector_reduces_confidence_for_invalid_geometry(monkeypatch) -> None:
    """Implausible lane width should reduce confidence."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=200,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()

    projected_results = iter(
        (
            (
                (4.0, 5.0),
                (6.0, 5.0),
                (8.0, 5.0),
            ),
            (
                (4.0, -5.0),
                (6.0, -5.0),
                (8.0, -5.0),
            ),
            (
                (4.0, 0.0),
                (6.0, 0.0),
                (8.0, 0.0),
            ),
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    result = detector.detect(frame)

    assert result.left_boundary
    assert result.right_boundary
    assert result.confidence == pytest.approx(0.25)


def test_lane_detector_falls_back_to_stronger_left_side_for_invalid_width(
    monkeypatch,
) -> None:
    """An invalid weak boundary should not replace a reliable strong boundary."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=201,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()

    hough_lines = np.asarray(
        [
            [[170, 479, 230, 360]],
            [[190, 450, 250, 330]],
            [[210, 420, 270, 300]],
            [[220, 390, 280, 288]],
            [[470, 479, 380, 288]],
        ],
        dtype=np.int32,
    )

    monkeypatch.setattr(
        cv2,
        "HoughLinesP",
        lambda *args, **kwargs: hough_lines,
    )

    reliable_left = (
        (4.0, 2.0),
        (6.0, 2.0),
        (8.0, 2.0),
    )
    weak_right = (
        (4.0, -5.0),
        (6.0, -5.0),
        (8.0, -5.0),
    )
    invalid_centre = (
        (4.0, -1.5),
        (6.0, -1.5),
        (8.0, -1.5),
    )

    projected_results = iter(
        (
            reliable_left,
            weak_right,
            invalid_centre,
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    result = detector.detect(frame)

    assert result.left_boundary == reliable_left
    assert result.right_boundary == ()
    assert result.confidence == pytest.approx(0.5)
    assert len(result.centreline) == len(reliable_left)

    half_lane_width_m = detector.lane_width_m / 2.0

    for boundary_point, centre_point in zip(
        reliable_left,
        result.centreline,
        strict=True,
    ):
        assert centre_point[0] == pytest.approx(boundary_point[0])
        assert centre_point[1] == pytest.approx(boundary_point[1] - half_lane_width_m)


def test_lane_detector_falls_back_to_stronger_right_side_for_invalid_width(
    monkeypatch,
) -> None:
    """An invalid weak left boundary should not replace a reliable right one."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=202,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()

    hough_lines = np.asarray(
        [
            [[170, 479, 260, 288]],
            [[470, 479, 410, 360]],
            [[450, 450, 390, 330]],
            [[430, 420, 370, 300]],
            [[420, 390, 360, 288]],
        ],
        dtype=np.int32,
    )

    monkeypatch.setattr(
        cv2,
        "HoughLinesP",
        lambda *args, **kwargs: hough_lines,
    )

    weak_left = (
        (4.0, 5.0),
        (6.0, 5.0),
        (8.0, 5.0),
    )
    reliable_right = (
        (4.0, -2.0),
        (6.0, -2.0),
        (8.0, -2.0),
    )
    invalid_centre = (
        (4.0, 1.5),
        (6.0, 1.5),
        (8.0, 1.5),
    )

    projected_results = iter(
        (
            weak_left,
            reliable_right,
            invalid_centre,
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    result = detector.detect(frame)

    assert result.left_boundary == ()
    assert result.right_boundary == reliable_right
    assert result.confidence == pytest.approx(0.5)
    assert len(result.centreline) == len(reliable_right)

    half_lane_width_m = detector.lane_width_m / 2.0

    for boundary_point, centre_point in zip(
        reliable_right,
        result.centreline,
        strict=True,
    ):
        assert centre_point[0] == pytest.approx(boundary_point[0])
        assert centre_point[1] == pytest.approx(boundary_point[1] + half_lane_width_m)


def test_lane_detector_reuses_previous_centreline_for_short_dropout(monkeypatch) -> None:
    """A short lane dropout should reuse the previous reliable centreline."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=300,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()

    good_left = (
        (4.0, 1.5),
        (6.0, 1.5),
        (8.0, 1.5),
    )
    good_right = (
        (4.0, -1.5),
        (6.0, -1.5),
        (8.0, -1.5),
    )
    good_centre = (
        (4.0, 0.0),
        (6.0, 0.0),
        (8.0, 0.0),
    )

    projected_results = iter(
        (
            good_left,
            good_right,
            good_centre,
            (),
            (),
            (),
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    first_result = detector.detect(frame)
    second_result = detector.detect(frame)

    assert first_result.centreline == good_centre
    assert first_result.confidence == pytest.approx(1.0)

    assert second_result.centreline == good_centre
    assert second_result.confidence == pytest.approx(0.3)
    assert second_result.confidence < first_result.confidence
    assert first_result.lateral_offset_m == pytest.approx(first_result.centreline[0][1])
    assert second_result.lateral_offset_m is None


def test_lane_detector_stops_reusing_centreline_after_timeout(monkeypatch) -> None:
    """Previous lane geometry must expire after repeated detection failures."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=301,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()

    good_left = (
        (4.0, 1.5),
        (6.0, 1.5),
        (8.0, 1.5),
    )
    good_right = (
        (4.0, -1.5),
        (6.0, -1.5),
        (8.0, -1.5),
    )
    good_centre = (
        (4.0, 0.0),
        (6.0, 0.0),
        (8.0, 0.0),
    )

    projected_results = iter(
        (
            good_left,
            good_right,
            good_centre,
            (),
            (),
            (),
            (),
            (),
            (),
            (),
            (),
            (),
            (),
            (),
            (),
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    detector.detect(frame)

    result = None

    for _ in range(detector._max_missed_lane_frames + 1):
        result = detector.detect(frame)

    assert result is not None
    assert result.centreline == ()


def test_lane_detector_rejects_horizontal_cross_road_lines() -> None:
    """Horizontal road markings should not be accepted as lane boundaries."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    # Simulate stop lines / cross-road markings inside the expanded ROI.
    cv2.line(
        image,
        (80, 400),
        (560, 400),
        (255, 255, 255),
        8,
    )

    cv2.line(
        image,
        (120, 340),
        (520, 340),
        (255, 255, 255),
        8,
    )

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=200,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()
    result = detector.detect(frame)

    assert result.left_boundary == ()
    assert result.right_boundary == ()
    assert result.centreline == ()
    assert result.confidence == 0.0


def test_invalid_metadata_expires_cached_lane(monkeypatch) -> None:
    """Invalid metadata frames must expire stale cached lane geometry."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    valid_camera_info = {
        "projection_model": "perspective",
        "horizontal_fov_rad": np.pi / 2.0,
        "vertical_fov_rad": np.pi / 2.0,
        "camera_height_m": 1.5,
        "camera_pitch_rad": 0.0,
    }

    valid_frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=400,
        camera_info=valid_camera_info,
    )

    invalid_frame = ImageFrame(
        image=image,
        timestamp=0.1,
        frame_id=401,
        camera_info=None,
    )

    blank_valid_frame = ImageFrame(
        image=image,
        timestamp=1.0,
        frame_id=500,
        camera_info=valid_camera_info,
    )

    detector = LaneDetector()

    good_left = (
        (4.0, 1.5),
        (6.0, 1.5),
        (8.0, 1.5),
    )
    good_right = (
        (4.0, -1.5),
        (6.0, -1.5),
        (8.0, -1.5),
    )
    good_centre = (
        (4.0, 0.0),
        (6.0, 0.0),
        (8.0, 0.0),
    )

    projected_results = iter(
        (
            good_left,
            good_right,
            good_centre,
            (),
            (),
            (),
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    fresh = detector.detect(valid_frame)

    assert fresh.centreline == good_centre
    assert fresh.confidence == pytest.approx(1.0)

    for _ in range(detector._max_missed_lane_frames + 1):
        invalid_result = detector.detect(invalid_frame)

    assert invalid_result.centreline == ()
    assert invalid_result.confidence == pytest.approx(0.0)
    assert detector._previous_centreline == ()

    after_gap = detector.detect(blank_valid_frame)

    assert after_gap.centreline == ()
    assert after_gap.confidence == pytest.approx(0.0)


def test_lane_detector_reduces_confidence_for_large_centreline_jump(
    monkeypatch,
) -> None:
    """Large lateral jumps in the centreline should reduce lane confidence."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=201,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()

    left_boundary = (
        (4.0, 1.5),
        (6.0, 1.6),
        (8.0, 1.7),
    )

    right_boundary = (
        (4.0, -1.5),
        (6.0, -1.4),
        (8.0, -1.3),
    )

    # The final centreline point contains an unrealistic lateral jump.
    bad_centreline = (
        (4.0, 0.0),
        (6.0, 0.1),
        (8.0, 3.5),
    )

    projected_results = iter(
        (
            left_boundary,
            right_boundary,
            bad_centreline,
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    result = detector.detect(frame)

    assert result.left_boundary == left_boundary
    assert result.right_boundary == right_boundary
    assert result.centreline == bad_centreline
    assert result.confidence <= 0.25
    assert result.lateral_offset_m is None


def test_lane_detector_accepts_gradual_single_boundary_curve(
    monkeypatch,
) -> None:
    """A gradual single-boundary curve should remain geometrically valid."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=202,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()

    left_boundary = (
        (4.0, 1.75),
        (16.0, 2.75),
        (28.0, 5.0),
    )
    gradual_centreline = (
        (4.0, 0.0),
        (16.0, 1.0),
        (28.0, 3.25),
    )

    projected_results = iter(
        (
            left_boundary,
            (),
            (),
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    result = detector.detect(frame)

    assert result.left_boundary == left_boundary
    assert result.right_boundary == ()
    assert result.centreline == gradual_centreline
    assert result.confidence == pytest.approx(0.5)


def test_lane_detector_does_not_cache_zero_confidence_centreline(
    monkeypatch,
) -> None:
    """Zero-confidence geometry must not be cached or promoted later."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=600,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    detector = LaneDetector()

    zero_confidence_centreline = (
        (4.0, 0.0),
        (6.0, 0.0),
        (8.0, 0.0),
    )

    projected_results = iter(
        (
            (),
            (),
            zero_confidence_centreline,
            (),
            (),
            (),
        )
    )

    monkeypatch.setattr(
        detector,
        "_project_points_to_local",
        lambda *args, **kwargs: next(projected_results),
    )

    first_result = detector.detect(frame)
    second_result = detector.detect(frame)

    assert first_result.left_boundary == ()
    assert first_result.right_boundary == ()
    assert first_result.centreline == zero_confidence_centreline
    assert first_result.confidence == pytest.approx(0.0)

    assert second_result.left_boundary == ()
    assert second_result.right_boundary == ()
    assert second_result.centreline == ()
    assert second_result.confidence == pytest.approx(0.0)
    assert detector._previous_centreline == ()
