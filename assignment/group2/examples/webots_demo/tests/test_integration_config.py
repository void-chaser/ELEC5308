"""Issue #49 item 5: the integration switches are explicit and separately testable.

The road-only / junction modes keep their isolated default. These tests pin the
switch semantics a run record relies on: strict parsing, the path-mode
requirement, the LiDAR/sign dependency on the object channel, and the consumer
boundary that removes detections when only the light channel is enabled.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

from group2_autonomy.core import Detection, PerceptionResult

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

import integration_config


def _resolve(environ, *, road_only=True, junction=False):
    return integration_config.resolve(environ, road_only=road_only, junction=junction)


def test_absent_switches_leave_the_isolated_default():
    channels = _resolve({})
    assert channels.enabled is False
    assert channels.builds_object_detector is False
    assert channels.obstacle_decisions is False
    record = channels.as_record()
    assert record["objects"] is False and record["lidar"] is False
    assert record["traffic_lights"] is False and record["signs"] is False


def test_each_switch_is_independent():
    objects = _resolve({integration_config.OBJECTS_ENV: "1"})
    assert objects.objects is True and objects.traffic_lights is False
    assert objects.obstacle_decisions is True

    lights = _resolve({integration_config.LIGHTS_ENV: "1", integration_config.OBJECTS_ENV: "1"})
    assert lights.traffic_lights is True
    assert lights.obstacle_decisions is True

    both = _resolve({integration_config.OBJECTS_ENV: "1",
                     integration_config.LIGHTS_ENV: "1",
                     integration_config.LIDAR_ENV: "1"})
    assert both.objects and both.traffic_lights and both.lidar


def test_invalid_value_is_refused_not_defaulted():
    with pytest.raises(integration_config.IntegrationConfigError):
        _resolve({integration_config.OBJECTS_ENV: "yes"})
    with pytest.raises(integration_config.IntegrationConfigError):
        _resolve({integration_config.LIGHTS_ENV: "2"})


def test_integration_needs_an_accepted_path_mode():
    with pytest.raises(integration_config.IntegrationConfigError):
        integration_config.resolve(
            {integration_config.OBJECTS_ENV: "1"}, road_only=False, junction=False)


def test_lidar_and_signs_need_the_object_channel():
    with pytest.raises(integration_config.IntegrationConfigError):
        _resolve({integration_config.LIDAR_ENV: "1"})
    with pytest.raises(integration_config.IntegrationConfigError):
        _resolve({integration_config.SIGNS_ENV: "1"})


def test_lights_build_the_detector_but_not_the_obstacle_decision():
    # Lamp boxes come from the detector, so the light switch builds it even when
    # the object channel is off; the detections are then stripped by the consumer.
    lights = _resolve({integration_config.LIGHTS_ENV: "1"})
    assert lights.traffic_lights is True
    assert lights.builds_object_detector is True
    assert lights.obstacle_decisions is False

    both = _resolve({integration_config.OBJECTS_ENV: "1",
                     integration_config.LIGHTS_ENV: "1"})
    assert both.builds_object_detector is True
    assert both.obstacle_decisions is True


def _detection():
    return Detection(bounding_box=(1.0, 2.0, 3.0, 4.0), class_name="vehicle", confidence=0.9,
                     distance_m=8.0, lateral_bounds_m=(-0.9, 0.9))


def test_light_only_run_strips_detections_before_planning():
    channels = integration_config.resolve(
        {integration_config.OBJECTS_ENV: "0", integration_config.LIGHTS_ENV: "0",
         integration_config.SIGNS_ENV: "0"},
        road_only=True, junction=False)
    # Simulate the light channel: the object switch is what allows detection consumption.
    light_channel = integration_config.IntegrationChannels(traffic_lights=True)
    result = PerceptionResult(timestamp=1.0, detections=(_detection(),))
    consumed, counts = integration_config.consume_perception(result, light_channel)
    assert consumed.detections == ()
    assert consumed.hazard_detections is None
    assert counts["detections_stripped"] is True
    assert counts["raw_detections"] == 1 and counts["consumed_detections"] == 0
    # The timestamp and freshness are untouched: stripping is not a new observation.
    assert consumed.timestamp == result.timestamp
    assert consumed.is_fresh is True
    assert channels.enabled is False


def test_object_channel_keeps_detections():
    channels = integration_config.resolve(
        {integration_config.OBJECTS_ENV: "1"}, road_only=True, junction=False)
    result = PerceptionResult(timestamp=1.0, detections=(_detection(),))
    consumed, counts = integration_config.consume_perception(result, channels)
    assert consumed.detections == result.detections
    assert counts["detections_stripped"] is False
    assert counts["consumed_detections"] == 1
