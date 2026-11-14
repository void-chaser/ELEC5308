"""Issue #49 B4 F1 observed-red fix: a derived, visible physical head.

The production world/meta chain is pinned by historical runs, so the fix is a
derived probe world.  These tests use the real production layout and world
bytes, the real generator, the real CityTrafficLightMatcher and the public
BasicPlanner.plan() entry point.
"""
from __future__ import annotations

import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "examples/webots_demo/tools"
CONTROLLER = ROOT / "examples/webots_demo/controllers/group2_demo"
for _path in (ROOT / "src", TOOLS, CONTROLLER):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import junction_exit_graph
import launch_vision_navigation as launcher
import start_profiles
import traffic_light_map
from extract_traffic_light_layout import build_layout, parse_world_heads
from signal_head_overlay import (
    SecondaryHead,
    check_world,
    insert_secondary_head,
    secondary_head_present,
)
from traffic_light_map import CityTrafficLightMatcher

from group2_autonomy.core import (
    ImageFrame,
    PerceptionResult,
    TrafficCondition,
    VehicleState,
)
from group2_autonomy.planning.basic_planner import BasicPlanner

VISION_WORLD = ROOT / "examples/webots_demo/worlds/group2_vision_navigation.wbt"
PRODUCTION_LAYOUT = (
    ROOT / "examples/webots_demo/controllers/city_traffic_lights"
    / "traffic_light_positions.json"
)
B4_CONFIG = (
    ROOT / "examples/webots_demo/config/junction_exit_selection_b4_probe.json"
)
B4_CRITERIA = ROOT / "docs/issue49-evidence/20261106-b4-f1/b4_f1_criteria.json"

W, H, FOV = 1280, 720, 1.0
CAMERA = {
    "projection_model": "perspective",
    "camera_height_m": 1.7178,
    "camera_pitch_rad": 0.0,
    "camera_forward_offset_m": 1.72,
    "horizontal_fov_rad": FOV,
    "vertical_fov_rad": 2 * math.atan((H / W) * math.tan(FOV / 2)),
}
HEAD = SecondaryHead(
    logical_signal="TL_B4_W",
    head_suffix="(1)",
    position=(-172.038, 150.0, 0.158),
    facing_rad=-3.14159,
    reason="test copy",
)
STOP_X, STOP_Y = -188.922, 155.226
FAR_X = -195.0


def frame(timestamp: float) -> ImageFrame:
    return ImageFrame(
        image=np.zeros((H, W, 3), dtype=np.uint8),
        timestamp=timestamp,
        frame_id=1,
        camera_info=CAMERA,
    )


def ego(x: float, y: float, timestamp: float) -> VehicleState:
    return VehicleState(
        speed_mps=0.0, position=(x, y), heading_rad=0.0,
        yaw_rate_rad_s=0.0, timestamp=timestamp,
    )


def derived_layout() -> dict:
    text = VISION_WORLD.read_bytes().decode("utf-8")
    derived, record = insert_secondary_head(text, HEAD)
    assert record["inserted"] is True
    heads = parse_world_heads_bytes(derived)
    return build_layout(
        json.loads(PRODUCTION_LAYOUT.read_text(encoding="utf-8")), heads)


def parse_world_heads_bytes(text: str):
    import tempfile

    with tempfile.NamedTemporaryFile(
            "w", suffix=".wbt", encoding="utf-8", newline="", delete=False) as handle:
        handle.write(text)
        path = Path(handle.name)
    try:
        return parse_world_heads(path)
    finally:
        path.unlink(missing_ok=True)


def layout_without_b4_secondary(layout: dict) -> dict:
    stripped = json.loads(json.dumps(layout))
    for junction in stripped["junctions"]:
        for signal in junction["signals"]:
            if signal["name_prefix"] == "TL_B4_W":
                signal["heads"] = [signal["heads"][0]]
    return stripped


def project(state: VehicleState, head: dict, colour: str) -> tuple[float, float]:
    dx = head["position"][0] - state.position[0]
    dy = head["position"][1] - state.position[1]
    forward = dx - CAMERA["camera_forward_offset_m"]
    lateral = dy
    fx = W / (2 * math.tan(FOV / 2))
    fy = H / (2 * math.tan(CAMERA["vertical_fov_rad"] / 2))
    above = traffic_light_map.LAMP_HEIGHTS_M[colour] - CAMERA["camera_height_m"]
    return (W / 2.0 - fx * lateral / forward,
            H / 2.0 - fy * math.atan2(above, forward))


def detection(state: VehicleState, head: dict, colour: str,
              track_id: int = 296) -> TrafficCondition:
    u, v = project(state, head, colour)
    bbox = ((u - 30, v - 90, u + 30, v + 40) if colour == "green"
            else (u - 30, v - 40, u + 30, v + 100))
    return TrafficCondition(
        "traffic_light", colour, 0.9, distance_m=3.0, bounding_box=bbox,
        signal_track_id=track_id, signal_lit_pixel=(u, v), is_fresh=True)


def site_named(matcher: CityTrafficLightMatcher, name: str) -> dict:
    return next(site for site in matcher.sites if site["name"] == name)


def observe(matcher, planner, state, condition):
    perception = matcher.apply(
        state, frame(state.timestamp),
        PerceptionResult(timestamp=state.timestamp,
                         traffic_conditions=(condition,)))
    planner.plan(state, perception)
    return perception.traffic_conditions[0]


# ---------------------------------------------------------------------------
# The derived world and layout
# ---------------------------------------------------------------------------


def test_the_copy_is_idempotent_and_preserves_the_logical_signal():
    text = VISION_WORLD.read_bytes().decode("utf-8")
    derived, record = insert_secondary_head(text, HEAD)
    assert record["inserted"] is True
    assert record["physical_heads_on_signal"] == 2
    assert secondary_head_present(derived, HEAD)
    assert check_world(derived, [HEAD]) == []
    again, second = insert_secondary_head(derived, HEAD)
    assert again == derived
    assert second["inserted"] is False
    # The copy keeps the DEF and the LED names, so the real controller drives
    # it on the same logical phase instead of owning a second signal.
    assert "DEF GRID_SIGNAL_TL_B4_W Solid {" in derived
    assert derived.count('name "TL_B4_W_red"') == 2
    assert 'name "traffic_light_TL_B4_W(1)"' in derived
    assert b"\n" not in derived.encode("utf-8").replace(b"\r\n", b"")


def test_the_derived_layout_has_55_heads_and_two_b4_west_heads():
    layout = derived_layout()
    signals = [signal for junction in layout["junctions"]
               for signal in junction["signals"]]
    assert len(signals) == 36
    assert sum(len(signal["heads"]) for signal in signals) == 55
    b4 = next(signal for signal in signals if signal["name_prefix"] == "TL_B4_W")
    assert [head["head_id"] for head in b4["heads"]] == [
        "TL_B4_W", "TL_B4_W(1)"]
    assert b4["heads"][1]["position"] == [-172.038, 150.0, 0.158]


# ---------------------------------------------------------------------------
# The geometry that the old single head could not satisfy
# ---------------------------------------------------------------------------


def test_primary_is_outside_the_frame_at_the_f1_stop_and_the_copy_is_visible():
    matcher = CityTrafficLightMatcher(derived_layout())
    site = site_named(matcher, "TL_B4_W")
    primary, secondary = site["heads"]
    stop = ego(STOP_X, STOP_Y, 1.0)
    primary_u, primary_v = project(stop, primary, "red")
    secondary_u, secondary_v = project(stop, secondary, "green")
    assert not (0.0 <= primary_u <= W and 0.0 <= primary_v <= H)
    assert 0.0 <= secondary_u <= W and 0.0 <= secondary_v <= H
    # Adjacent lane F0 (y=151.75) must also see it; the head is on the
    # centreline, 1.75 m from that lane, not inside it.
    adjacent = ego(STOP_X, 151.75, 1.0)
    adjacent_u, adjacent_v = project(adjacent, secondary, "green")
    assert 0.0 <= adjacent_u <= W and 0.0 <= adjacent_v <= H


def test_f1_red_on_the_primary_then_green_on_the_copy_releases():
    matcher = CityTrafficLightMatcher(derived_layout())
    planner = BasicPlanner(
        cruise_speed_mps=10.0, traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0)
    site = site_named(matcher, "TL_B4_W")
    primary, secondary = site["heads"]

    far = ego(FAR_X, 155.25, 1.0)
    red = observe(matcher, planner, far,
                  detection(far, primary, "red", track_id=296))
    assert red.state == "red"
    assert red.signal_map_verified is True
    assert red.signal_track_id == 1010
    assert red.signal_head_id == "TL_B4_W"
    assert planner._red_light_world_position is not None

    release = None
    for index in range(8):
        current = ego(STOP_X, STOP_Y, 2.0 + index * 0.1)
        green = observe(matcher, planner, current,
                        detection(current, secondary, "green", track_id=999))
        if planner._red_light_world_position is None:
            release = dict(planner.last_red_light_release)
            assert green.signal_map_verified is True
            assert green.signal_track_id == 1010
            assert green.signal_head_id == "TL_B4_W(1)"
            break
    assert release is not None
    assert release["reason"] == "map_verified_same_signal_green"
    assert release["signal_id"] == 1010


def test_single_head_layout_reproduces_the_b4_f1_failure():
    matcher = CityTrafficLightMatcher(derived_layout())
    single = CityTrafficLightMatcher(
        layout_without_b4_secondary(derived_layout()))
    planner = BasicPlanner(
        cruise_speed_mps=10.0, traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0)
    site = site_named(matcher, "TL_B4_W")
    primary, secondary = site["heads"]
    far = ego(FAR_X, 155.25, 1.0)
    observe(single, planner, far, detection(far, primary, "red", track_id=296))
    assert planner._red_light_world_position is not None
    for index in range(8):
        current = ego(STOP_X, STOP_Y, 2.0 + index * 0.1)
        mapped = observe(single, planner, current,
                         detection(current, secondary, "green", track_id=999))
        assert mapped.state == "unknown"
        assert planner._red_light_world_position is not None
    assert planner.last_red_light_release is None


# ---------------------------------------------------------------------------
# Versioned configuration and acceptance-only overrides
# ---------------------------------------------------------------------------


def test_b4_config_is_a_versioned_copy_with_one_extra_probe():
    base = json.loads(
        (ROOT / "examples/webots_demo/config/junction_exit_selection_v2.json")
        .read_text(encoding="utf-8"))
    config = json.loads(B4_CONFIG.read_text(encoding="utf-8"))
    assert config["connectors"] == base["connectors"]
    assert config["base_config_sha256"] == hashlib.sha256(
        (ROOT / "examples/webots_demo/config/junction_exit_selection_v2.json")
        .read_bytes()).hexdigest()
    probe = next(item for item in config["probes"]
                 if item["id"] == "probe_G_B4_exit_straight_f1")
    assert probe["connector_id"] == "G_B4:C00063"
    assert probe["start_lane_id"] == "G_H_4_A_B:F1"
    assert probe["start_pose"] == [-208.4419, 155.25, 0.0]
    assert probe["extra_signal_heads"][0]["logical_signal"] == "TL_B4_W"
    assert probe["extra_signal_heads"][0]["position"] == [-172.038, 150.0, 0.158]


def test_b4_criteria_declares_two_departure_phases():
    criteria = json.loads(B4_CRITERIA.read_text(encoding="utf-8"))
    scenarios = criteria["scenarios"]
    assert set(scenarios) == {"b4_f1_red_wait", "b4_f1_green_arrival"}
    assert (scenarios["b4_f1_red_wait"]["request_at_s"]
            != scenarios["b4_f1_green_arrival"]["request_at_s"])
    assert criteria["channels"] == ["objects", "lidar", "lights"]


def test_layout_environment_override_is_loaded(monkeypatch, tmp_path):
    layout = derived_layout()
    path = tmp_path / "b4_layout.json"
    path.write_text(json.dumps(layout), encoding="utf-8")
    monkeypatch.setenv(traffic_light_map.LAYOUT_ENV, str(path))
    matcher = CityTrafficLightMatcher.from_file()
    site = site_named(matcher, "TL_B4_W")
    assert len(site["heads"]) == 2


def test_probe_config_environment_adds_the_b4_start_profile(monkeypatch):
    monkeypatch.setenv(start_profiles.PROBE_CONFIG_ENV, str(B4_CONFIG))
    profiles = start_profiles._load_probe_profiles()
    profile = profiles["probe_G_B4_exit_straight_f1"]
    assert profile.pose == (-208.4419, 155.25, 0.0)
    assert profile.lane_id == "G_H_4_A_B:F1"


def test_graph_config_environment_is_loaded(monkeypatch):
    monkeypatch.setenv(junction_exit_graph.CONFIG_ENV, str(B4_CONFIG))
    config, digest = junction_exit_graph.load_config()
    assert config["probes"][-1]["id"] == "probe_G_B4_exit_straight_f1"
    assert digest == hashlib.sha256(B4_CONFIG.read_bytes()).hexdigest()


def test_normal_launcher_strips_every_acceptance_override():
    environment = launcher.build_environment({
        "CITY_TRAFFIC_LAYOUT": "x",
        "GROUP2_EXIT_SELECTION_CONFIG": "y",
        "GROUP2_CAMERA_CAPTURE_DIR": "z",
        "GROUP2_CAMERA_CAPTURE_INTERVAL_S": "0.1",
    })
    for name in ("CITY_TRAFFIC_LAYOUT", "GROUP2_EXIT_SELECTION_CONFIG",
                 "GROUP2_CAMERA_CAPTURE_DIR",
                 "GROUP2_CAMERA_CAPTURE_INTERVAL_S"):
        assert name not in environment
