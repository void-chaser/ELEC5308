"""The normal entry keeps only speed-limit observations on the current road."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

from group2_autonomy.core import PerceptionResult, TrafficCondition

ROOT = Path(__file__).resolve().parents[2]
WEBOTS = ROOT / "examples" / "webots_demo"
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
for _path in (CONTROLLER_DIR, WEBOTS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import junction_plan
import vision_navigation_runtime as vnr

WIDTH = 1280
H_FOV = math.radians(80.0)


class _State:
    def __init__(self, timestamp=1.0, speed=0.0, position=(-1.75, -300.0),
                 heading=math.pi / 2.0):
        self.timestamp = float(timestamp)
        self.speed_mps = float(speed)
        self.position = position
        self.heading_rad = heading


@pytest.fixture(scope="module")
def runtime():
    graph, source, sha = junction_plan.load_graph()
    instance = vnr.VisionNavigationRuntime(
        graph, graph_source=source, graph_sha256=sha)
    accepted = instance.handle_request(
        {"request_id": "go-1", "action": "navigate",
         "destination_id": "C2_STRAIGHT"}, _State())
    assert accepted["accepted"] is True
    return instance


def _condition(centre_x, distance_m=30.0, state="50"):
    return TrafficCondition(
        condition_type="speed_limit", state=state, confidence=0.9,
        distance_m=distance_m,
        bounding_box=(centre_x - 15.0, 300.0, centre_x + 15.0, 340.0),
        observed_at=1.0, is_fresh=True)


def _result(*conditions):
    return PerceptionResult(
        timestamp=1.0,
        traffic_conditions=tuple(conditions),
        camera_info={"width": WIDTH, "horizontal_fov_rad": H_FOV},
    )


def test_a_sign_on_the_route_lane_stays_in_the_result(runtime):
    result = runtime.perception_adapter(_State(), _result(_condition(WIDTH / 2.0)))
    limits = [c for c in result.traffic_conditions if c.condition_type == "speed_limit"]
    assert len(limits) == 1
    assert runtime.last_sign_association["accepted"] == 1
    assert runtime.last_sign_association["records"][0]["reason"] == "on_current_lane"
    assert runtime.last_sign_association["records"][0]["lane_id"] == "G_V_C_1_2:F0"


def test_an_opposite_sideway_sign_is_removed_before_planning(runtime):
    result = runtime.perception_adapter(
        _State(), _result(_condition(float(WIDTH - 2))))
    assert not [c for c in result.traffic_conditions
                if c.condition_type == "speed_limit"]
    assert runtime.last_sign_association["rejected"] == 1
    assert runtime.last_sign_association["records"][0]["reason"] in (
        "off_current_lane", "too_far")


def test_a_sign_behind_the_ego_is_removed(runtime):
    south = _State(heading=-math.pi / 2.0)
    result = runtime.perception_adapter(south, _result(_condition(WIDTH / 2.0)))
    assert not [c for c in result.traffic_conditions
                if c.condition_type == "speed_limit"]
    assert runtime.last_sign_association["records"][0]["reason"] == "behind_ego"


def test_non_limit_conditions_are_never_filtered(runtime):
    light = TrafficCondition(
        condition_type="traffic_light", state="red", confidence=0.9,
        distance_m=12.0)
    result = runtime.perception_adapter(
        _State(), _result(light, _condition(float(WIDTH - 2))))
    kept = [c.condition_type for c in result.traffic_conditions]
    assert kept == ["traffic_light"]


def test_the_association_never_reads_a_value_from_the_map(runtime):
    condition = _condition(WIDTH / 2.0, state="60")
    result = runtime.perception_adapter(_State(), _result(condition))
    kept = [c for c in result.traffic_conditions if c.condition_type == "speed_limit"]
    assert kept[0].state == "60"
    assert runtime.last_sign_association["records"][0]["state"] == "60"
