"""Regression checks for Webots elevated-lamp / pre-crosswalk stop geometry."""

import math

import numpy as np
import pytest

from group2_autonomy.core.types import TrafficCondition
from group2_autonomy.perception.traffic_light import ElevatedTrafficLightDistanceEstimator

W, H = 1280, 720
HFOV = 1.0
VFOV = 2.0 * math.atan((H / W) * math.tan(HFOV / 2.0))
CAMERA = {
    "projection_model": "perspective",
    "camera_height_m": 1.7178,
    "camera_pitch_rad": 0.0,
    "camera_forward_offset_m": 1.72,
    "horizontal_fov_rad": HFOV,
    "vertical_fov_rad": VFOV,
}


def scene(state, distance_m, *, lateral_m=3.0):
    """Draw lit bulb at its analytically projected image location."""
    lamp_h = ElevatedTrafficLightDistanceEstimator.BULB_HEIGHTS_M[state]
    fy = H / (2.0 * math.tan(VFOV / 2.0))
    fx = W / (2.0 * math.tan(HFOV / 2.0))
    cx = round(W / 2 - lateral_m * fx / distance_m)
    projected_y = H / 2 - fy * math.tan(
        math.atan2(lamp_h - CAMERA["camera_height_m"], distance_m)
        + CAMERA["camera_pitch_rad"]
    )
    # Pixel arrays index cells; the optical ray passes through index + 0.5.
    cy = round(projected_y - 0.5)
    image = np.zeros((H, W, 3), dtype=np.uint8)
    colors = {"red": (255, 0, 0), "yellow": (255, 255, 0), "green": (0, 255, 0)}
    image[cy - 4:cy + 5, cx - 4:cx + 5] = colors[state]
    condition = TrafficCondition(
        "traffic_light", state, 0.9,
        bounding_box=(cx - 16, cy - 18, cx + 16, cy + 18),
    )
    return image, condition


@pytest.mark.parametrize("state", ["red", "yellow", "green"])
def test_lit_bulb_projects_to_pre_crosswalk_reference(state):
    image, condition = scene(state, 40.0)
    result = ElevatedTrafficLightDistanceEstimator().estimate(image, condition, CAMERA)
    # The fixture rasterises the continuous 40 m projection to a whole
    # pixel. Verify the inverse against the actual pixel-centre ray rather
    # than claiming the quantised centre represents exactly 40.000 m.
    lamp_h = ElevatedTrafficLightDistanceEstimator.BULB_HEIGHTS_M[state]
    fy = H / (2.0 * math.tan(VFOV / 2.0))
    lit_y = np.nonzero(image[:, :, 0] if state != "green" else image[:, :, 1])[0]
    lamp_pixel_y = float(np.median(lit_y)) + 0.5
    elevation = math.atan((H / 2 - lamp_pixel_y) / fy) - CAMERA["camera_pitch_rad"]
    expected_m = (
        (lamp_h - CAMERA["camera_height_m"]) / math.tan(elevation)
        + CAMERA["camera_forward_offset_m"] - 8.0
    )
    assert result.distance_m == pytest.approx(expected_m, abs=0.02)
    # The bumper is 3.6775 m ahead of the vehicle origin, and the planner
    # leaves an additional 1 m at the virtual line.
    assert result.distance_m - 3.6775 - 1.0 > 0


def test_no_distance_without_valid_projection_or_confirmed_colour():
    image, condition = scene("red", 40.0)
    estimator = ElevatedTrafficLightDistanceEstimator()
    assert estimator.estimate(image, condition, None).distance_m is None
    assert estimator.estimate(image, condition, {"projection_model": "perspective"}).distance_m is None
    assert estimator.estimate(image, TrafficCondition("traffic_light", "unknown", 0.9, bounding_box=condition.bounding_box), CAMERA).distance_m is None
    assert estimator.estimate(np.zeros_like(image), condition, CAMERA).distance_m is None


def test_cross_road_light_is_ignored_by_lateral_gate():
    image, condition = scene("red", 40.0, lateral_m=16.0)
    assert ElevatedTrafficLightDistanceEstimator().estimate(image, condition, CAMERA).distance_m is None


def test_pitch_compensation_uses_observed_camera_pose():
    image, condition = scene("red", 40.0)
    camera = dict(CAMERA)
    camera["camera_pitch_rad"] = 0.04
    h = ElevatedTrafficLightDistanceEstimator.BULB_HEIGHTS_M["red"]
    fy = H / (2.0 * math.tan(VFOV / 2.0))
    cx = round((condition.bounding_box[0] + condition.bounding_box[2]) / 2)
    projected_y = H / 2 - fy * math.tan(
        math.atan2(h - CAMERA["camera_height_m"], 40.0) + 0.04
    )
    cy = round(projected_y - 0.5)
    image = np.zeros((H, W, 3), dtype=np.uint8)
    image[cy - 4:cy + 5, cx - 4:cx + 5] = (255, 0, 0)
    condition = TrafficCondition("traffic_light", "red", 0.9, bounding_box=(cx - 16, cy - 18, cx + 16, cy + 18))
    result = ElevatedTrafficLightDistanceEstimator().estimate(image, condition, camera)
    actual_elevation = math.atan((H / 2 - (cy + 0.5)) / fy) - 0.04
    reference_m = (
        (h - CAMERA["camera_height_m"]) / math.tan(actual_elevation)
        + CAMERA["camera_forward_offset_m"] - 8.0
    )
    assert result.distance_m == pytest.approx(reference_m, abs=0.02)


def test_zero_and_invalid_parameters_are_rejected():
    with pytest.raises(ValueError):
        ElevatedTrafficLightDistanceEstimator(lamp_to_crosswalk_m=0)
