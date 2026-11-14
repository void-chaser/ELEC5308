"""The normal demo world carries the accepted B4 F1 head as one logical signal."""

import hashlib
import json
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[3]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
LIGHTS_DIR = WEBOTS / "controllers" / "city_traffic_lights"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import extract_traffic_light_layout as layout_tool
import start_profiles
import vision_navigation_config

# The city coordinator imports the Webots controller module; stub it so the pure
# canonical-name rule can be tested without a simulator.
if "controller" not in sys.modules:
    import types

    _controller_stub = types.ModuleType("controller")
    _controller_stub.Robot = type("Robot", (), {})
    sys.modules["controller"] = _controller_stub
if str(LIGHTS_DIR) not in sys.path:
    sys.path.insert(0, str(LIGHTS_DIR))
from city_traffic_lights import canonical_led_name

WORLD = WEBOTS / "worlds" / "group2_vision_navigation_b4.wbt"
META = WORLD.with_suffix(".meta.json")
LAYOUT = LIGHTS_DIR / "traffic_light_positions_vision_navigation.json"
BASE_LAYOUT = LIGHTS_DIR / "traffic_light_positions.json"
HEAD_CONFIG = WEBOTS / "config" / "vision_navigation_signal_heads.json"


def test_world_has_two_physical_heads_on_the_tl_b4_w_logical_signal() -> None:
    heads = layout_tool.parse_world_heads(WORLD)
    b4 = [head for head in heads if head["base"] == "TL_B4_W"]
    assert [head["head_id"] for head in b4] == ["TL_B4_W", "TL_B4_W(1)"]
    assert b4[0]["position"] == [-172.038, 164.4481, 0.158]
    assert b4[1]["position"] == [-172.038, 150.0, 0.158]
    # Both heads keep the same DEF and the same LED names: one logical signal.
    for head in b4:
        assert head["leds"] == ["TL_B4_W_green", "TL_B4_W_red", "TL_B4_W_yellow"]
    assert b4[0]["node_name"] == "traffic_light_TL_B4_W"
    assert b4[1]["node_name"] == "traffic_light_TL_B4_W(1)"


def test_the_city_controller_drives_both_leds_on_the_same_phase() -> None:
    # Webots suffixes a copied device with "(1)"; the controller maps it back to
    # the configured LED, so one phase value drives both physical heads.
    assert canonical_led_name("TL_B4_W_red") == "TL_B4_W_red"
    assert canonical_led_name("TL_B4_W_red(1)") == "TL_B4_W_red"
    assert canonical_led_name("TL_B4_W_green(2)") == "TL_B4_W_green"
    # No second logical name is invented.
    assert canonical_led_name("TL_B4_W(1)_red") == "TL_B4_W(1)_red"


def test_the_matcher_layout_lists_the_head_as_one_site_with_two_heads() -> None:
    layout = json.loads(LAYOUT.read_text(encoding="utf-8"))
    signals = [signal for junction in layout["junctions"]
               for signal in junction["signals"]]
    assert len(signals) == 36
    assert sum(len(signal["heads"]) for signal in signals) == 55
    site = next(signal for signal in signals if signal["name_prefix"] == "TL_B4_W")
    assert [head["head_id"] for head in site["heads"]] == ["TL_B4_W", "TL_B4_W(1)"]
    assert [head["role"] for head in site["heads"]] == ["primary", "secondary"]
    # The primary head still defines the site position.
    assert site["position"] == site["heads"][0]["position"]


def test_the_production_layout_is_untouched() -> None:
    layout = json.loads(BASE_LAYOUT.read_text(encoding="utf-8"))
    site = next(signal for junction in layout["junctions"]
                for signal in junction["signals"]
                if signal["name_prefix"] == "TL_B4_W")
    assert len(site["heads"]) == 1
    assert site["heads"][0]["head_id"] == "TL_B4_W"


def test_the_new_world_meta_matches_every_byte_and_declaration() -> None:
    meta = json.loads(META.read_text(encoding="utf-8"))
    raw = WORLD.read_bytes()
    assert hashlib.sha256(raw).hexdigest() == meta["derived_world_sha256"]
    assert meta["schema"] == "integration_world/v1"
    assert meta["controller_argument"] == "vision_navigation"
    base = ROOT / meta["base_world"]
    assert hashlib.sha256(base.read_bytes()).hexdigest() == meta["base_world_sha256"]
    assert meta["extra_signal_heads"][0]["head_suffix"] == "(1)"
    assert meta["inserted_signal_heads"][0]["head_id"] == "TL_B4_W(1)"
    assert meta["signal_heads"] == {"logical_signals": 36, "physical_heads": 55}
    layout_raw = (ROOT / meta["traffic_light_layout"]).read_bytes()
    assert hashlib.sha256(layout_raw).hexdigest() == meta["traffic_light_layout_sha256"]
    config_raw = HEAD_CONFIG.read_bytes()
    assert hashlib.sha256(config_raw).hexdigest() == meta["signal_heads_config_sha256"]


def test_the_world_is_exactly_the_generator_output() -> None:
    import derive_integration_world as deriver

    meta = json.loads(META.read_text(encoding="utf-8"))
    generated, generated_meta = deriver.derive(
        ROOT / meta["base_world"],
        controller_argument=meta["controller_argument"],
        obstacles=meta["obstacles"],
        supervisor=meta["supervisor"],
        extra_signal_heads=meta["extra_signal_heads"],
    )
    if generated.encode("utf-8") != WORLD.read_bytes():
        pytest.fail("B4 world bytes differ from generator output; check the checkout line endings")
    assert generated_meta["derived_world_sha256"] == meta["derived_world_sha256"]


def test_the_normal_start_profile_uses_the_new_world_and_its_layout() -> None:
    profile = start_profiles.PROFILES["vision_default"]
    world = start_profiles.profile_world(profile)
    assert world.name == "group2_vision_navigation_b4.wbt"
    assert start_profiles.profile_speed_profile(profile) == "dynamic"
    assert LAYOUT.is_file()
    # The low-speed fallback is an explicit speed profile, not a third declared
    # start pose: the accepted two-profile contract stays intact.
    assert set(start_profiles.PROFILE_IDS) == {"vision_default", "city_default"}
    assert vision_navigation_config.SPEED_PROFILES["capped_5"].road_speed_cap_mps == 5.0


def test_the_declared_speed_profiles_keep_the_low_speed_fallback() -> None:
    dynamic = vision_navigation_config.SPEED_PROFILES["dynamic"]
    capped = vision_navigation_config.SPEED_PROFILES["capped_5"]
    assert dynamic.road_speed_cap_mps is None
    assert capped.road_speed_cap_mps == pytest.approx(5.0)
    assert vision_navigation_config.resolve_speed_profile({}, default="capped_5").id \
        == "capped_5"
    assert vision_navigation_config.resolve_speed_profile(
        {vision_navigation_config.SPEED_PROFILE_ENV: "dynamic"},
        default="capped_5").id == "dynamic"
    with pytest.raises(vision_navigation_config.VisionNavigationConfigError):
        vision_navigation_config.resolve_speed_profile(
            {vision_navigation_config.SPEED_PROFILE_ENV: "fast"})


def test_the_probe_world_is_a_pose_variant_of_the_normal_world() -> None:
    probe_world = WEBOTS / "worlds" / "group2_exit_probe_probe_G_B4_exit_straight_f1.wbt"
    probe_meta = probe_world.with_suffix(".meta.json")
    if not probe_world.is_file() or not probe_meta.is_file():
        pytest.skip("probe world has not been generated in this checkout")
    meta = json.loads(probe_meta.read_text(encoding="utf-8"))
    assert meta["base_world"] == "examples/webots_demo/worlds/group2_vision_navigation_b4.wbt"
    assert meta["base_world_sha256"] != ""
    heads = layout_tool.parse_world_heads(probe_world)
    assert len(heads) == 55
    raw = probe_world.read_bytes()
    assert hashlib.sha256(raw).hexdigest() == meta["derived_world_sha256"]
