"""Normal-entry wiring: mode, clean launcher, demo AST and the derived world."""
from __future__ import annotations

import ast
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

import vision_navigation_config

DEMO = CONTROLLER_DIR / "group2_demo.py"


def _main_tree():
    source = DEMO.read_text(encoding="utf-8")
    tree = ast.parse(source)
    main = next(node for node in tree.body
                if isinstance(node, ast.FunctionDef) and node.name == "main")
    return source, main


def test_mode_needs_argument_and_authorisation():
    refused = vision_navigation_config.resolve_run_mode(
        ["prog", vision_navigation_config.MODE_ARGUMENT], {})
    assert refused["error"] is not None
    accepted = vision_navigation_config.resolve_run_mode(
        ["prog", vision_navigation_config.MODE_ARGUMENT],
        {vision_navigation_config.AUTHORISATION_ENV: "1"})
    assert accepted["error"] is None
    assert accepted["vision_navigation"] is True


@pytest.mark.parametrize("other", ["road_only_test", "junction_test",
                                   "navigation_guidance"])
def test_mode_is_mutually_exclusive_with_every_other_path(other):
    decision = vision_navigation_config.resolve_run_mode(
        ["prog", vision_navigation_config.MODE_ARGUMENT, other],
        {vision_navigation_config.AUTHORISATION_ENV: "1"})
    assert decision["error"] is not None
    assert "mutually exclusive" in decision["error"]


def test_request_schema_is_shared_by_ui_and_file():
    assert vision_navigation_config.validate_request(
        {"request_id": "r1", "action": "navigate", "destination_id": "C2_STRAIGHT"}
    )["destination_id"] == "C2_STRAIGHT"
    assert vision_navigation_config.validate_request(
        {"request_id": "r2", "action": "stop"})["action"] == "stop"
    with pytest.raises(vision_navigation_config.VisionNavigationConfigError):
        vision_navigation_config.validate_request(
            {"request_id": "r3", "action": "navigate"})


def test_launcher_strips_every_test_switch_and_sets_the_normal_channels():
    import launch_vision_navigation as launcher
    seeded = {name: "1" for name in launcher.STRIPPED_ENVIRONMENT}
    seeded.update({"PATH": "keep"})
    environment = launcher.build_environment(seeded)
    for name in launcher.STRIPPED_ENVIRONMENT:
        assert name not in environment
    assert environment["PATH"] == "keep"
    assert environment["GROUP2_VISION_NAV_AUTHORISED"] == "1"
    assert environment["GROUP2_INTEGRATION_OBJECTS"] == "1"
    assert environment["GROUP2_INTEGRATION_LIDAR"] == "1"
    assert environment["GROUP2_INTEGRATION_LIGHTS"] == "1"
    # The speed-sign channel is part of the normal entry, not a test switch.
    assert environment["GROUP2_INTEGRATION_SIGNS"] == "1"
    # The caller's own environment is untouched.
    assert seeded["GROUP2_ROAD_ONLY_VISION_LOSS"] == "1"


def test_launcher_binds_the_world_layout_and_speed_profile():
    import launch_vision_navigation as launcher
    import start_profiles

    profile = start_profiles.PROFILES["vision_default"]
    world = start_profiles.profile_world(profile)
    environment = launcher.build_environment({}, world=world)
    layout = launcher.world_layout(world)
    assert layout is not None
    assert environment["CITY_TRAFFIC_LAYOUT"] == str(layout)
    assert layout.name == "traffic_light_positions_vision_navigation.json"
    # The declaration belongs to the world, so a test override cannot leak in.
    stripped = launcher.build_environment(
        {"CITY_TRAFFIC_LAYOUT": "C:/somewhere/test.json"}, world=world)
    assert stripped["CITY_TRAFFIC_LAYOUT"] == str(layout)
    assert (launcher.build_environment(
        {}, world=world, speed_profile="capped_5")
        [vision_navigation_config.SPEED_PROFILE_ENV] == "capped_5")
    assert start_profiles.profile_speed_profile(profile) == "dynamic"
    assert vision_navigation_config.SPEED_PROFILES["capped_5"].road_speed_cap_mps == 5.0


def test_demo_wires_the_runtime_as_the_planners_policy():
    source, _main = _main_tree()
    assert "vision_navigation_state" in source
    assert "planner_road_only_options[\"junction_path_policy\"] = vision_navigation_state" \
        in source
    assert "vision_navigation_state.perception_adapter" in source
    assert "vision_navigation_state.poll(state)" in source
    assert "vision_navigation_state.note_cycle(" in source
    # The normal entry never uses the navigation bridge's map-first planner.
    assert "prefer_navigation_route=vision_navigation" not in source
    assert "NavigationPlannerBridge(" in source  # legacy only
    # One controller call: the normal entry has no post-controller hook.
    assert "if road_only or junction or vision_navigation:" in source


def test_derived_world_matches_its_recorded_hash_and_base():
    world = WEBOTS / "worlds" / "group2_vision_navigation.wbt"
    meta = json.loads(world.with_suffix(".meta.json").read_text(encoding="utf-8"))
    actual = hashlib.sha256(world.read_bytes()).hexdigest()
    assert actual == meta["derived_world_sha256"]
    assert meta["controller_argument"] == "vision_navigation"
    base = ROOT / meta["base_world"]
    assert hashlib.sha256(base.read_bytes()).hexdigest() == meta["base_world_sha256"]
    assert '"vision_navigation"' in world.read_text(encoding="utf-8")


def _vision_world_and_meta():
    world = WEBOTS / "worlds" / "group2_vision_navigation.wbt"
    meta = json.loads(world.with_suffix(".meta.json").read_text(encoding="utf-8"))
    return world, meta


def test_derived_world_keeps_its_base_line_endings(tmp_path, monkeypatch):
    """The derivation must not lose the carriage return on the argument line."""
    import derive_integration_world as deriver

    monkeypatch.setattr(deriver, "ROOT", tmp_path)
    base = tmp_path / "base.wbt"
    base.write_bytes(
        b"WorldInfo {\r\n"
        b"}\r\n"
        b"DEF EGO_GROUP2_RED_CAR BmwX5 {\r\n"
        b"  controllerArgs [\r\n"
        b'    "road_only_test"\r\n'
        b"  ]\r\n"
        b"}\r\n")
    derived, meta = deriver.derive(
        base, controller_argument="vision_navigation", obstacles=[], supervisor=None)
    assert "  \"vision_navigation\"\r\n" in derived
    assert derived.replace("\r\n", "").count("\n") == 0
    assert meta["derived_world_sha256"] == hashlib.sha256(
        derived.encode("utf-8")).hexdigest()


def test_the_committed_world_is_exactly_the_generator_output():
    import derive_integration_world as deriver

    world, meta = _vision_world_and_meta()
    derived, generated = deriver.derive(
        ROOT / meta["base_world"], controller_argument="vision_navigation",
        obstacles=[], supervisor=None)
    assert derived.encode("utf-8") == world.read_bytes()
    assert generated["derived_world_sha256"] == meta["derived_world_sha256"]


def test_the_previous_world_digest_differs_by_one_carriage_return():
    """The old recorded digest is the same text with one bare LF."""
    world, meta = _vision_world_and_meta()
    raw = world.read_bytes()
    legacy = raw.replace(b'  "vision_navigation"\r\n',
                         b'  "vision_navigation"\n', 1)
    assert hashlib.sha256(legacy).hexdigest() == meta["previous_derived_world_sha256"]
    assert raw.replace(b"\r\n", b"\n") == legacy.replace(b"\r\n", b"\n")
    assert meta["line_endings"] == "crlf"
    assert meta["derived_world_text_sha256"] == hashlib.sha256(
        raw.replace(b"\r\n", b"\n")).hexdigest()


CHILD_WORLDS = (
    ("group2_vision_navigation_city_start", "replace"),
    ("group2_vision_navigation_parking_blocked", "insert"),
)


def _child_world_and_meta(name):
    world = WEBOTS / "worlds" / f"{name}.wbt"
    meta = json.loads(world.with_suffix(".meta.json").read_text(encoding="utf-8"))
    return world, meta


@pytest.mark.parametrize("name,_kind", CHILD_WORLDS)
def test_child_world_matches_its_recorded_hash_and_parent(name, _kind):
    world, meta = _child_world_and_meta(name)
    raw = world.read_bytes()
    assert hashlib.sha256(raw).hexdigest() == meta["derived_world_sha256"]
    assert hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest() == (
        meta["derived_world_text_sha256"])
    assert meta["line_endings"] == "crlf"
    # A bare LF would make the bytes, and the recorded digest, depend on the
    # editor that produced the file rather than on the declared contract.
    assert raw.replace(b"\r\n", b"").count(b"\n") == 0
    parent = ROOT / meta["base_world"]
    assert hashlib.sha256(parent.read_bytes()).hexdigest() == meta["base_world_sha256"]


@pytest.mark.parametrize("name,kind", CHILD_WORLDS)
def test_child_world_is_only_the_parent_plus_the_declared_scene_change(name, kind):
    world, meta = _child_world_and_meta(name)
    parent = ROOT / meta["base_world"]
    parent_lines = parent.read_text(encoding="utf-8").split("\n")
    child_lines = world.read_text(encoding="utf-8").split("\n")
    changes = [op for op in difflib.SequenceMatcher(
        None, parent_lines, child_lines).get_opcodes() if op[0] != "equal"]
    assert len(changes) == 1, changes
    tag, i1, i2, j1, j2 = changes[0]
    if kind == "replace":
        assert (tag, i2 - i1, j2 - j1) == ("replace", 2, 2)
        assert [line.strip() for line in child_lines[j1:j2]] == meta["changed_lines"]
    else:
        assert (tag, i2 - i1) == ("insert", 0)
        inserted = child_lines[j1:j2]
        declared = meta["changed_lines"][0]
        assert inserted[0].startswith("DEF DERIVED_BAY_OCCUPANT ")
        assert "DEF DERIVED_BAY_OCCUPANT" in declared
        assert inserted[1] == "  translation 137.75 79.66667 0.4"
        assert "translation 137.75 79.66667 0.4" in declared
        assert parent_lines == child_lines[:j1] + child_lines[j2:]


@pytest.mark.parametrize("name,_kind", CHILD_WORLDS)
def test_child_world_previous_digest_is_the_same_text_with_bare_lf(name, _kind):
    world, meta = _child_world_and_meta(name)
    raw = world.read_bytes()
    parts = raw.split(b"\r\n")
    lines = [part + b"\r\n" for part in parts[:-1]] + [parts[-1]]
    for number in meta["previous_bare_lf_lines"]:
        lines[number - 1] = lines[number - 1][:-2] + b"\n"
    legacy = b"".join(lines)
    assert hashlib.sha256(legacy).hexdigest() == meta["previous_derived_world_sha256"]
    assert legacy.replace(b"\r\n", b"\n") == raw.replace(b"\r\n", b"\n")
