"""Speed-limit sign association: bearing, world point and lane band."""

import math
import sys
from pathlib import Path

import pytest

from group2_autonomy.core import TrafficCondition

CONTROLLER_DIR = (Path(__file__).resolve().parents[2]
                  / "examples/webots_demo/controllers/group2_demo")
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

import sign_association

WIDTH = 1280
H_FOV = math.radians(80.0)


def _condition(state="50", distance_m=30.0, centre_x=1000.0):
    return TrafficCondition(
        condition_type="speed_limit",
        state=state,
        confidence=0.9,
        distance_m=distance_m,
        bounding_box=(centre_x - 20.0, 300.0, centre_x + 20.0, 340.0),
        observed_at=1.0,
        is_fresh=True,
    )


def test_focal_length_matches_the_pinhole_model() -> None:
    focal = sign_association.focal_px(WIDTH, H_FOV)
    assert focal == pytest.approx((WIDTH / 2.0) / math.tan(H_FOV / 2.0))
    with pytest.raises(ValueError):
        sign_association.focal_px(0, H_FOV)
    with pytest.raises(ValueError):
        sign_association.focal_px(WIDTH, math.pi)


def test_bearing_is_zero_on_the_optical_axis_and_positive_to_the_right() -> None:
    assert sign_association.bearing_rad(
        (WIDTH / 2 - 10, 0, WIDTH / 2 + 10, 10), WIDTH, H_FOV) == pytest.approx(0.0)
    right = sign_association.bearing_rad(
        (WIDTH - 20, 0, WIDTH, 10), WIDTH, H_FOV)
    assert right > 0.0
    assert right == pytest.approx(
        math.atan2(WIDTH / 2.0 - 10.0, sign_association.focal_px(WIDTH, H_FOV)))


def test_world_point_uses_heading_and_right_normal() -> None:
    # Northbound (+Y) ego, sign 30 m ahead and 8 m to the right (+X).
    forward = 30.0
    lateral = 8.0
    bearing = math.atan2(lateral, forward)
    distance = math.hypot(forward, lateral)
    x, y = sign_association.world_point(
        (-1.75, -300.0), math.pi / 2.0, distance, bearing)
    assert x == pytest.approx(-1.75 + lateral, abs=1e-9)
    assert y == pytest.approx(-300.0 + forward, abs=1e-9)


def test_projection_returns_lateral_distance_and_station() -> None:
    lane = ((-1.75, -300.0), (-1.75, -200.0), (-1.75, -100.0))
    lateral, station, index = sign_association.project_to_polyline((6.25, -250.0), lane)
    assert lateral == pytest.approx(8.0)
    assert station == pytest.approx(50.0)
    assert index == 0


def test_a_sign_on_the_expected_lane_is_accepted() -> None:
    lane = ((-1.75, -300.0), (-1.75, -200.0))
    accepted, record = sign_association.associate_speed_limit(
        _condition(centre_x=900.0),
        ego_xy=(-1.75, -300.0),
        heading_rad=math.pi / 2.0,
        camera_info={"width": WIDTH, "horizontal_fov_rad": H_FOV},
        lane_points=lane,
    )
    assert accepted is True
    assert record["reason"] == "on_current_lane"
    assert record["lane_lateral_m"] < sign_association.LANE_BAND_M
    # The value is never taken from the map; only the geometry is.
    assert record["state"] == "50"


def test_an_opposite_sideway_sign_is_rejected() -> None:
    lane = ((-1.75, -300.0), (-1.75, -200.0))
    # A sign far to the right of a narrow road: outside the declared band.
    accepted, record = sign_association.associate_speed_limit(
        _condition(centre_x=WIDTH - 2.0, distance_m=60.0),
        ego_xy=(-1.75, -300.0),
        heading_rad=math.pi / 2.0,
        camera_info={"width": WIDTH, "horizontal_fov_rad": H_FOV},
        lane_points=lane,
    )
    assert accepted is False
    assert record["reason"] in ("off_current_lane", "too_far")
    assert record["lane_lateral_m"] > sign_association.LANE_BAND_M


def test_a_sign_behind_the_ego_is_rejected() -> None:
    lane = ((-1.75, -300.0), (-1.75, -200.0))
    # Ego part-way along the lane, facing south: the 30 m point is behind it.
    accepted, record = sign_association.associate_speed_limit(
        _condition(centre_x=900.0, distance_m=30.0),
        ego_xy=(-1.75, -250.0),
        heading_rad=-math.pi / 2.0,
        camera_info={"width": WIDTH, "horizontal_fov_rad": H_FOV},
        lane_points=lane,
    )
    assert accepted is False
    assert record["reason"] == "behind_ego"
    assert record["lane_station_m"] < record["ego_station_m"]
    # The same sign is accepted when the ego faces north.
    accepted, record = sign_association.associate_speed_limit(
        _condition(centre_x=900.0, distance_m=30.0),
        ego_xy=(-1.75, -250.0),
        heading_rad=math.pi / 2.0,
        camera_info={"width": WIDTH, "horizontal_fov_rad": H_FOV},
        lane_points=lane,
    )
    assert accepted is True


def test_missing_range_camera_or_lane_is_rejected_with_a_reason() -> None:
    lane = ((-1.75, -300.0), (-1.75, -200.0))
    accepted, record = sign_association.associate_speed_limit(
        _condition(distance_m=None), ego_xy=(-1.75, -300.0),
        heading_rad=math.pi / 2.0,
        camera_info={"width": WIDTH, "horizontal_fov_rad": H_FOV},
        lane_points=lane)
    assert (accepted, record["reason"]) == (False, "no_range")
    accepted, record = sign_association.associate_speed_limit(
        _condition(), ego_xy=(-1.75, -300.0), heading_rad=math.pi / 2.0,
        camera_info=None, lane_points=lane)
    assert (accepted, record["reason"]) == (False, "no_camera_geometry")
    accepted, record = sign_association.associate_speed_limit(
        _condition(), ego_xy=(-1.75, -300.0), heading_rad=math.pi / 2.0,
        camera_info={"width": WIDTH, "horizontal_fov_rad": H_FOV},
        lane_points=None)
    assert (accepted, record["reason"]) == (False, "lane_unknown")


def test_a_distant_sign_is_rejected_before_geometry() -> None:
    lane = ((-1.75, -300.0), (-1.75, -260.0))
    accepted, record = sign_association.associate_speed_limit(
        _condition(distance_m=sign_association.MAX_ASSOCIATION_DISTANCE_M + 1.0),
        ego_xy=(-1.75, -300.0), heading_rad=math.pi / 2.0,
        camera_info={"width": WIDTH, "horizontal_fov_rad": H_FOV},
        lane_points=lane)
    assert (accepted, record["reason"]) == (False, "too_far")
