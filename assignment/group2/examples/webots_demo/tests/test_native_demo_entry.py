"""The promoted city demo world is a self-contained native Webots entry.

Opening the world and pressing Play must load the normal vision-navigation demo:
mode, default dynamic speed profile, obstacles, LiDAR, traffic lights, speed
signs, the B4 signal-head layout and the vision_default start pose. No launcher
script and no hand-set environment variable may be required.
"""
from __future__ import annotations

import difflib
import hashlib
import json
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[3]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import demo_entry
import start_profiles
import vision_navigation_config

WORLD = WEBOTS / "worlds" / "group2_city_demo.wbt"
LEGACY = WEBOTS / "worlds" / "group2_city_demo_baseline.wbt"
B4 = WEBOTS / "worlds" / "group2_vision_navigation_b4.wbt"
#: SHA-256 of the authored grid map before the promotion.  The baseline copy
#: must keep these bytes so the lane-change chain and the issue22 matrix stay valid.
LEGACY_WORLD_SHA256 = "0d0abc9255e97af95217330c2698a9f9807b8c6a9cc6d15402823ca2816dc3a5"


def _world_text() -> str:
    return WORLD.read_text(encoding="utf-8")


def test_world_declares_the_explicit_native_entry() -> None:
    text = _world_text()
    assert ('controllerArgs [\n'
            '    "vision_navigation"\n'
            '    "demo"\n'
            '  ]') in text
    assert 'controller "group2_demo"' in text
    assert 'window "group2_navigation_map"' in text
    assert "navigation_guidance" not in text


def test_the_promoted_world_only_changes_the_b4_viewpoint_pose_and_entry_argument() -> None:
    b4_lines = B4.read_bytes().split(b"\r\n")
    world_lines = WORLD.read_bytes().split(b"\r\n")
    changes = [op for op in difflib.SequenceMatcher(None, b4_lines, world_lines).get_opcodes()
               if op[0] != "equal"]
    assert len(changes) == 2, changes
    tag, i1, i2, j1, j2 = changes[0]
    assert (tag, i2 - i1, j2 - j1) == ("replace", 2, 2)
    for lines, start in ((b4_lines, i1), (world_lines, j1)):
        assert lines.index(b"Viewpoint {") < start < lines.index(b"Background {")
        assert lines[start].startswith(b"  orientation ")
        assert lines[start + 1].startswith(b"  position ")

    tag, i1, i2, j1, j2 = changes[1]
    assert (tag, i2 - i1, j2 - j1) == ("insert", 0, 1)
    assert world_lines[j1] == b'    "demo"'


def test_world_keeps_the_vision_default_start_pose_and_the_b4_head() -> None:
    text = _world_text()
    # vision_default pose from start_profiles.
    assert "translation -1.75 -300.0 0.33092150050271635" in text
    assert "rotation 0 0 1 1.5707963267948966" in text
    # The accepted B4 secondary head keeps the DEF and LED names of TL_B4_W.
    assert text.count("DEF GRID_SIGNAL_TL_B4_W Solid {") == 2
    assert 'traffic_light_TL_B4_W(1)' in text
    assert 'name "TL_B4_W_red"' in text


def test_the_authored_map_baseline_is_preserved_byte_for_byte() -> None:
    assert hashlib.sha256(LEGACY.read_bytes()).hexdigest() == LEGACY_WORLD_SHA256
    assert hashlib.sha256(WORLD.read_bytes()).hexdigest() != LEGACY_WORLD_SHA256
    policy = LEGACY.with_suffix(".lane_change_policy.json")
    recorded = json.loads(policy.read_text(encoding="utf-8"))["source_world_sha256"]
    assert recorded == LEGACY_WORLD_SHA256


def test_activate_selects_the_formal_demo_configuration() -> None:
    environment = {"PATH": "keep", "CITY_TRAFFIC_LAYOUT": "C:/somewhere/test.json"}
    entry = demo_entry.activate(
        ["prog", vision_navigation_config.MODE_ARGUMENT, demo_entry.ENTRY_ARGUMENT],
        environment)
    assert entry is not None
    assert entry.record()["entry"] == "demo"
    assert entry.start_profile == "vision_default"
    assert entry.speed_profile == "dynamic"
    assert entry.layout.resolve() == demo_entry.DEMO_LAYOUT.resolve()
    assert environment["PATH"] == "keep"
    assert environment[vision_navigation_config.AUTHORISATION_ENV] == "1"
    assert environment[vision_navigation_config.SPEED_PROFILE_ENV] == "dynamic"
    assert environment[start_profiles.START_PROFILE_ENV] == "vision_default"
    assert environment["GROUP2_INTEGRATION_OBJECTS"] == "1"
    assert environment["GROUP2_INTEGRATION_LIDAR"] == "1"
    assert environment["GROUP2_INTEGRATION_LIGHTS"] == "1"
    assert environment["GROUP2_INTEGRATION_SIGNS"] == "1"
    # A stray layout override cannot select the layout for another world.
    assert environment["CITY_TRAFFIC_LAYOUT"] == str(demo_entry.DEMO_LAYOUT)


def test_activate_is_a_no_op_without_the_explicit_entry() -> None:
    environment: dict[str, str] = {}
    assert demo_entry.activate(
        ["prog", vision_navigation_config.MODE_ARGUMENT], environment) is None
    assert environment == {}
    assert demo_entry.activate(["prog", "navigation_guidance"], environment) is None
    assert environment == {}


def test_activate_refuses_the_entry_argument_alone() -> None:
    with pytest.raises(demo_entry.DemoEntryError):
        demo_entry.activate(["prog", demo_entry.ENTRY_ARGUMENT], {})


@pytest.mark.parametrize("name", [
    "GROUP2_VISION_NAV_TEST_FAULTS",
    "GROUP2_VISION_NAV_ALLOW_PLAN_ONLY",
    "GROUP2_ROAD_ONLY_REFERENCE",
    "GROUP2_SIM_TIMED_GREEN_FALLBACK",
    "CITY_TRAFFIC_CONFIG",
])
def test_activate_refuses_test_only_switches(name: str) -> None:
    with pytest.raises(demo_entry.DemoEntryError):
        demo_entry.activate(
            ["prog", vision_navigation_config.MODE_ARGUMENT, demo_entry.ENTRY_ARGUMENT],
            {name: "1"})


def test_the_demo_layout_is_the_one_the_b4_meta_declares() -> None:
    meta = json.loads(B4.with_suffix(".meta.json").read_text(encoding="utf-8"))
    declared = (ROOT / meta["traffic_light_layout"]).resolve()
    assert declared == demo_entry.DEMO_LAYOUT.resolve()
    sites = [signal for junction in json.loads(declared.read_text(encoding="utf-8"))["junctions"]
             for signal in junction["signals"]
             if signal["name_prefix"] == "TL_B4_W"]
    assert len(sites) == 1
    assert [head["head_id"] for head in sites[0]["heads"]] == ["TL_B4_W", "TL_B4_W(1)"]


def test_the_world_arguments_run_the_normal_entry_after_activation() -> None:
    args = ["prog", vision_navigation_config.MODE_ARGUMENT, demo_entry.ENTRY_ARGUMENT]
    # Without the explicit entry the mode argument still needs the operator variable.
    assert vision_navigation_config.resolve_run_mode(args, {})["error"] is not None
    environment: dict[str, str] = {}
    demo_entry.activate(args, environment)
    decision = vision_navigation_config.resolve_run_mode(args, environment)
    assert decision["error"] is None
    assert decision["vision_navigation"] is True


def test_the_resolved_demo_configuration_has_exactly_the_declared_channels() -> None:
    """The controller's own resolvers must agree with the world's entry."""
    import integration_config
    import traffic_light_map

    args = ["prog", vision_navigation_config.MODE_ARGUMENT, demo_entry.ENTRY_ARGUMENT]
    environment: dict[str, str] = {}
    demo_entry.activate(args, environment)
    decision = vision_navigation_config.resolve_run_mode(args, environment)
    assert decision["vision_navigation"] is True
    channels = integration_config.resolve(
        environment, road_only=False, junction=False, vision_navigation=True)
    built = {name for name, enabled in (
        ("objects", channels.objects),
        ("lidar", channels.lidar),
        ("lights", channels.traffic_lights),
        ("signs", channels.signs),
    ) if enabled}
    assert built == set(vision_navigation_config.CHANNELS)
    assert channels.obstacle_decisions is True
    assert start_profiles.resolve_profile(environment).id == "vision_default"
    assert vision_navigation_config.resolve_speed_profile(environment).id == "dynamic"
    assert traffic_light_map.layout_path(environment).resolve() == demo_entry.DEMO_LAYOUT.resolve()


def test_the_launcher_and_a_direct_open_share_one_configuration() -> None:
    import launch_vision_navigation as launcher

    assert launcher.NORMAL_ENVIRONMENT == demo_entry.ENVIRONMENT
    assert launcher.world_layout(WORLD).resolve() == demo_entry.DEMO_LAYOUT.resolve()
    assert demo_entry.ENVIRONMENT[vision_navigation_config.AUTHORISATION_ENV] == "1"
