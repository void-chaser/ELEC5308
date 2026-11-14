"""Target-lane association and conservative clearance regression tests."""

import math

import pytest

from group2_autonomy.core import Detection
from group2_autonomy.perception.distance import GroundPlaneDistanceEstimator
from group2_autonomy.perception.target_lane_gaps import (
    RearVehicleObservation,
    TargetLaneCorridor,
    TargetLaneGapEstimator,
)
from group2_autonomy.planning import LaneChangePlanner, TargetLaneObservation


def target_lane() -> TargetLaneCorridor:
    # A target lane to the left of ego, bending gradually farther left.
    return TargetLaneCorridor(
        left_boundary=((-30.0, 3.5), (0.0, 4.5), (30.0, 6.0)),
        right_boundary=((-30.0, 0.5), (0.0, 1.5), (30.0, 3.0)),
        confidence=0.9,
    )


def vehicle(distance: float | None, bounds: tuple[float, float] | None, track: int) -> Detection:
    return Detection(
        bounding_box=(10.0, 10.0, 20.0, 20.0),
        class_name="vehicle",
        confidence=0.9,
        tracking_id=track,
        distance_m=distance,
        lateral_bounds_m=bounds,
    )


def test_associates_nearest_front_and_rear_vehicles_with_curved_target_lane() -> None:
    gaps = TargetLaneGapEstimator(
        front_bumper_offset_m=1.0,
        rear_bumper_offset_m=2.0,
    ).estimate(
        target_lane(),
        (
            vehicle(8.0, (-0.7, 0.7), 1),  # Closer, but in the ego lane.
            vehicle(22.0, (3.2, 4.1), 2),
            vehicle(16.0, (2.8, 3.7), 3),
        ),
        front_observed_to_m=30.0,
        rear_observations=(
            RearVehicleObservation(-23.0, (1.7, 2.5), 4),
            RearVehicleObservation(-18.0, (1.9, 2.7), 5),
            RearVehicleObservation(-6.0, (-0.8, 0.8), 6),
        ),
        rear_observed_to_m=30.0,
    )

    assert gaps.nearest_front_gap_m == pytest.approx(15.0)
    assert gaps.nearest_rear_gap_m == pytest.approx(16.0)
    assert gaps.nearest_front_tracking_id == 3
    assert gaps.nearest_rear_tracking_id == 5


def test_camera_offset_is_applied_before_curved_lane_association() -> None:
    # A 10 m camera depth becomes x=11.72 m in the vehicle frame. At camera
    # x=10 the first vehicle overlaps this curved lane, but at x=11.72 it does
    # not. The bumper offset affects only the final clearance.
    from_camera = GroundPlaneDistanceEstimator(
        camera_height_m=1.0,
        vertical_fov_rad=math.pi / 2,
        horizontal_fov_rad=math.pi / 2,
        camera_forward_offset_m=1.72,
    ).estimate(
        Detection(
            bounding_box=(34.0, 45.0, 35.0, 55.0),
            class_name="vehicle",
            confidence=0.9,
            tracking_id=1,
        ),
        image_height_px=100,
        image_width_px=100,
    )
    assert from_camera.distance_m == pytest.approx(11.72)
    assert from_camera.lateral_bounds_m == pytest.approx((3.0, 3.2))

    curved_lane = TargetLaneCorridor(
        left_boundary=((0.0, 5.0), (20.0, 9.0)),
        right_boundary=((0.0, 1.0), (20.0, 5.0)),
        confidence=0.9,
    )
    gaps = TargetLaneGapEstimator(
        lateral_margin_m=0.0,
        front_bumper_offset_m=1.0,
    ).estimate(
        curved_lane,
        (from_camera, vehicle(15.0, (4.1, 4.4), 2)),
        front_observed_to_m=20.0,
    )
    assert gaps.nearest_front_tracking_id == 2
    assert gaps.nearest_front_gap_m == pytest.approx(14.0)


def test_empty_observed_corridor_returns_finite_clearance_lower_bound() -> None:
    gaps = TargetLaneGapEstimator().estimate(
        target_lane(),
        (),
        front_observed_to_m=25.0,
        rear_observed_to_m=20.0,
    )
    assert gaps.nearest_front_gap_m == 25.0
    assert gaps.nearest_rear_gap_m == 20.0


def test_missing_rear_coverage_cannot_authorise_lane_change() -> None:
    gaps = TargetLaneGapEstimator().estimate(
        target_lane(),
        (),
        front_observed_to_m=25.0,
        rear_observations=(RearVehicleObservation(-22.0, (1.5, 2.5), 8),),
    )
    assert gaps.nearest_front_gap_m == 25.0
    assert gaps.nearest_rear_gap_m is None
    assert not LaneChangePlanner().is_safe(
        TargetLaneObservation(
            lateral_offset_m=3.5,
            boundary_crossing_allowed=True,
            nearest_front_gap_m=gaps.nearest_front_gap_m,
            nearest_rear_gap_m=gaps.nearest_rear_gap_m,
            lane_geometry_valid=True,
        )
    )


@pytest.mark.parametrize("distance,bounds", [(None, (2.0, 3.0)), (10.0, None)])
def test_unlocalised_front_vehicle_makes_front_gap_unknown(distance, bounds) -> None:
    gaps = TargetLaneGapEstimator().estimate(
        target_lane(),
        (vehicle(distance, bounds, 7),),
        front_observed_to_m=25.0,
        rear_observed_to_m=20.0,
    )
    assert gaps.nearest_front_gap_m is None
    assert gaps.nearest_rear_gap_m == 20.0


def test_range_and_geometry_must_cover_the_requested_side() -> None:
    gaps = TargetLaneGapEstimator().estimate(
        target_lane(),
        (vehicle(35.0, (3.0, 4.0), 9),),
        front_observed_to_m=31.0,  # Boundaries only cover 30 metres.
        rear_observed_to_m=20.0,
    )
    assert gaps.nearest_front_gap_m is None
    assert gaps.nearest_rear_gap_m == 20.0

    low_confidence = TargetLaneCorridor(
        left_boundary=target_lane().left_boundary,
        right_boundary=target_lane().right_boundary,
        confidence=0.2,
    )
    gaps = TargetLaneGapEstimator().estimate(
        low_confidence,
        (),
        front_observed_to_m=20.0,
        rear_observed_to_m=20.0,
    )
    assert gaps.nearest_front_gap_m is None
    assert gaps.nearest_rear_gap_m is None


def test_unobserved_sides_stay_unknown_even_when_no_vehicles_are_detected() -> None:
    gaps = TargetLaneGapEstimator().estimate(
        target_lane(),
        (),
        front_observed_to_m=None,
        rear_observed_to_m=None,
    )
    assert gaps.nearest_front_gap_m is None
    assert gaps.nearest_rear_gap_m is None


def test_rear_observation_requires_signed_ego_frame_position() -> None:
    with pytest.raises(ValueError, match="negative"):
        RearVehicleObservation(12.0, (2.0, 3.0))
