import math

import pytest

from group2_autonomy.core.types import Detection
from group2_autonomy.perception.distance import GroundPlaneDistanceEstimator


def test_distance_estimator_known_geometry() -> None:
    estimator = GroundPlaneDistanceEstimator(
        camera_height_m=1.0,
        vertical_fov_rad=math.pi / 2,
        camera_pitch_rad=0.0,
    )

    detection = Detection(
        bounding_box=(100.0, 100.0, 200.0, 750.0),
        class_name="vehicle",
        confidence=0.9,
        tracking_id=7,
    )

    result = estimator.estimate(
        detection,
        image_height_px=1000,
    )

    assert result.distance_m == pytest.approx(2.0)
    assert result.bounding_box == detection.bounding_box
    assert result.class_name == "vehicle"
    assert result.confidence == 0.9
    assert result.tracking_id == 7


def test_distance_estimator_projects_detection_lateral_bounds() -> None:
    estimator = GroundPlaneDistanceEstimator(
        camera_height_m=1.0,
        vertical_fov_rad=math.pi / 2,
        horizontal_fov_rad=math.pi / 2,
        camera_pitch_rad=0.0,
    )
    detection = Detection(
        bounding_box=(100.0, 100.0, 300.0, 750.0),
        class_name="vehicle",
        confidence=0.9,
    )

    result = estimator.estimate(
        detection,
        image_height_px=1000,
        image_width_px=1000,
    )

    assert result.distance_m == pytest.approx(2.0)
    assert result.lateral_bounds_m is not None
    lateral_min_m, lateral_max_m = result.lateral_bounds_m
    assert lateral_min_m == pytest.approx(0.8)
    assert lateral_max_m == pytest.approx(1.6)


def test_distance_estimator_returns_none_at_horizon() -> None:
    estimator = GroundPlaneDistanceEstimator(
        camera_height_m=1.0,
        vertical_fov_rad=math.pi / 2,
        camera_pitch_rad=0.0,
    )

    detection = Detection(
        bounding_box=(100.0, 100.0, 200.0, 500.0),
        class_name="pedestrian",
        confidence=0.8,
        tracking_id=3,
    )

    result = estimator.estimate(
        detection,
        image_height_px=1000,
    )

    assert result.distance_m is None


def test_distance_estimator_rejects_invalid_camera_height() -> None:
    with pytest.raises(
        ValueError,
        match="camera_height_m must be positive",
    ):
        GroundPlaneDistanceEstimator(
            camera_height_m=0.0,
            vertical_fov_rad=math.pi / 2,
        )


def test_distance_estimator_rejects_invalid_vertical_fov() -> None:
    with pytest.raises(
        ValueError,
        match="vertical_fov_rad must be between 0 and pi",
    ):
        GroundPlaneDistanceEstimator(
            camera_height_m=1.0,
            vertical_fov_rad=0.0,
        )


def test_distance_estimator_rejects_invalid_image_height() -> None:
    estimator = GroundPlaneDistanceEstimator(
        camera_height_m=1.0,
        vertical_fov_rad=math.pi / 2,
    )

    detection = Detection(
        bounding_box=(100.0, 100.0, 200.0, 750.0),
        class_name="vehicle",
        confidence=0.9,
    )

    with pytest.raises(
        ValueError,
        match="image_height_px must be positive",
    ):
        estimator.estimate(
            detection,
            image_height_px=0,
        )


def test_lower_detection_is_estimated_as_closer() -> None:
    estimator = GroundPlaneDistanceEstimator(
        camera_height_m=1.0,
        vertical_fov_rad=math.pi / 2,
        camera_pitch_rad=0.0,
    )

    farther_detection = Detection(
        bounding_box=(100.0, 100.0, 200.0, 650.0),
        class_name="vehicle",
        confidence=0.9,
    )

    closer_detection = Detection(
        bounding_box=(100.0, 100.0, 200.0, 800.0),
        class_name="vehicle",
        confidence=0.9,
    )

    farther_result = estimator.estimate(
        farther_detection,
        image_height_px=1000,
    )

    closer_result = estimator.estimate(
        closer_detection,
        image_height_px=1000,
    )

    assert farther_result.distance_m is not None
    assert closer_result.distance_m is not None
    assert closer_result.distance_m < farther_result.distance_m


@pytest.mark.parametrize(
    "camera_height_m",
    [
        math.nan,
        math.inf,
        -math.inf,
    ],
)
def test_distance_estimator_rejects_non_finite_camera_height(
    camera_height_m: float,
) -> None:
    with pytest.raises(
        ValueError,
        match="camera_height_m must be finite",
    ):
        GroundPlaneDistanceEstimator(
            camera_height_m=camera_height_m,
            vertical_fov_rad=math.pi / 2,
        )


@pytest.mark.parametrize(
    "camera_pitch_rad",
    [
        math.nan,
        math.inf,
        -math.inf,
    ],
)
def test_distance_estimator_rejects_non_finite_camera_pitch(
    camera_pitch_rad: float,
) -> None:
    with pytest.raises(
        ValueError,
        match="camera_pitch_rad must be finite",
    ):
        GroundPlaneDistanceEstimator(
            camera_height_m=1.0,
            vertical_fov_rad=math.pi / 2,
            camera_pitch_rad=camera_pitch_rad,
        )


@pytest.mark.parametrize(
    "vertical_fov_rad",
    [
        math.nan,
        math.inf,
        -math.inf,
    ],
)
def test_distance_estimator_rejects_non_finite_vertical_fov(
    vertical_fov_rad: float,
) -> None:
    with pytest.raises(
        ValueError,
        match="vertical_fov_rad must be finite",
    ):
        GroundPlaneDistanceEstimator(
            camera_height_m=1.0,
            vertical_fov_rad=vertical_fov_rad,
        )


def test_distance_estimator_returns_none_for_invalid_upper_ground_angle() -> None:
    estimator = GroundPlaneDistanceEstimator(
        camera_height_m=1.0,
        vertical_fov_rad=math.pi / 2,
        camera_pitch_rad=math.pi / 2,
    )

    detection = Detection(
        bounding_box=(100.0, 100.0, 200.0, 500.0),
        class_name="vehicle",
        confidence=0.9,
    )

    result = estimator.estimate(
        detection,
        image_height_px=1000,
    )

    assert result.distance_m is None
