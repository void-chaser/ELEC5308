import math

import pytest

from group2_autonomy.core.types import TrafficCondition
from group2_autonomy.perception.traffic_sign_distance import (
    TrafficSignDistanceEstimator,
)


def test_estimator_calculates_distance_from_sign_width() -> None:
    estimator = TrafficSignDistanceEstimator(
        horizontal_fov_rad=math.pi / 2,
        sign_width_m=0.6,
    )

    condition = TrafficCondition(
        condition_type="stop_sign",
        state="active",
        confidence=0.95,
        bounding_box=(100.0, 50.0, 164.0, 114.0),
    )

    result = estimator.estimate(
        condition,
        image_width_px=640,
    )

    assert result.distance_m == pytest.approx(3.0)


def test_estimator_rejects_degenerate_bounding_box() -> None:
    estimator = TrafficSignDistanceEstimator(
        horizontal_fov_rad=math.pi / 2,
        sign_width_m=0.6,
    )

    condition = TrafficCondition(
        condition_type="stop_sign",
        state="active",
        confidence=0.95,
        bounding_box=(100.0, 50.0, 100.0, 114.0),
    )

    with pytest.raises(
        ValueError,
        match="bounding_box width must be positive",
    ):
        estimator.estimate(
            condition,
            image_width_px=640,
        )


@pytest.mark.parametrize(
    "horizontal_fov_rad",
    [
        0.0,
        math.pi,
        math.nan,
        math.inf,
        -math.inf,
    ],
)
def test_estimator_rejects_invalid_horizontal_fov(
    horizontal_fov_rad: float,
) -> None:
    with pytest.raises(
        ValueError,
        match="horizontal_fov_rad must be finite and within",
    ):
        TrafficSignDistanceEstimator(
            horizontal_fov_rad=horizontal_fov_rad,
            sign_width_m=0.6,
        )