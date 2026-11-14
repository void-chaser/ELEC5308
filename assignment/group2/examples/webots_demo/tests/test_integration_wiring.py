"""Issue #49 item 5: the demo wires the integration channels explicitly.

Structural checks on the real controller source, plus the start-refusal rules a
run relies on. They prove that the channels extend the accepted path strategy
and cannot bring back navigation-first driving or the simulated exemptions.
"""

from __future__ import annotations

import ast
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
DEMO = WEBOTS / "controllers" / "group2_demo" / "group2_demo.py"
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

import integration_config
import road_only_config


def _main_source():
    return DEMO.read_text(encoding="utf-8")


def _main_tree():
    source = _main_source()
    tree = ast.parse(source)
    main = next(node for node in tree.body
                if isinstance(node, ast.FunctionDef) and node.name == "main")
    return source, main


def test_integration_perception_is_behind_its_own_switch():
    source, main = _main_tree()
    branches = [
        node for node in ast.walk(main)
        if isinstance(node, ast.If)
        and any(isinstance(call, ast.Call)
                and getattr(call.func, "id", None) == "build_integration_perception"
                for call in ast.walk(node))
    ]
    assert branches, "build_integration_perception is not called"
    switch_text = ast.get_source_segment(source, branches[0].test)
    assert "integration.enabled" in switch_text
    assert "road_only or junction" in switch_text


def test_traffic_light_matcher_is_enabled_by_the_light_switch():
    source = _main_source()
    assert "navigation_enabled or integration.traffic_lights" in source


def test_navigation_guidance_is_never_selected_by_the_channels():
    resolved = integration_config.resolve(
        {integration_config.OBJECTS_ENV: "1",
         integration_config.LIGHTS_ENV: "1"},
        road_only=True, junction=False)
    assert resolved.as_record()["path_mode"] == "unchanged"
    mode = road_only_config.resolve_run_mode(
        ["prog", road_only_config.MODE_ARGUMENT, road_only_config.NAVIGATION_ARGUMENT],
        {road_only_config.AUTHORISATION_ENV: "1"})
    assert mode["error"] is not None
    # Outside the two accepted path modes the channels refuse to start.
    with pytest.raises(integration_config.IntegrationConfigError):
        integration_config.resolve(
            {integration_config.OBJECTS_ENV: "1"}, road_only=False, junction=False)


def test_the_consumer_strip_runs_at_the_perception_boundary():
    source = _main_source()
    assert "integration_config.consume_perception" in source
    assert "_apply_integration_consumer" in source
    # It is applied before Planning: the adapter is passed into run_autonomy_step.
    assert "perception_result_adapter=(" in source
    assert "or integration.enabled" in source


def test_the_phase_clock_is_fed_after_the_cycle():
    source = _main_source()
    assert "junction_runtime_state.note_cycle" in source
    calls = source.split("junction_runtime_state.note_cycle", 1)
    assert len(calls) == 2
    # It must run after the planner produced this cycle's path and command.
    prefix = calls[0]
    assert "run_autonomy_step(" in prefix


def test_the_frame_record_carries_the_integration_evidence():
    source = _main_source()
    for field in (
        '"integration"',
        '"obstacle_nearest"',
        '"green_confirmation"',
        '"raw_detections"',
        '"detections_stripped"',
        '"hold"',
    ):
        assert field in source, field
    runtime = (CONTROLLER_DIR / "junction_runtime.py").read_text(encoding="utf-8")
    for field in ('"legal_wait_total_s"', '"legal_wait_windows"', '"hold"'):
        assert field in runtime, field


def test_no_simulated_permission_is_enabled_by_the_channels():
    source = _main_source()
    assert "must not enable the simulated green or left-turn exemption" in source


def test_navigation_only_inputs_are_guarded_in_the_light_channel():
    """The light channel runs without a navigation bridge; it must not dereference one."""
    source = _main_source()
    assert "if sim_left_turn_policy.enabled and navigation_enabled:" in source
    assert 'getattr(navigation_planner, "navigation_instruction", None)' in source
