"""Opt-in Webots test fault injection for lane-change evidence.

The production path does nothing unless the caller explicitly supplies a
test-only JSON configuration. The configuration is read per cycle so a tester
can enable or clear one bounded fault window while a Webots run is active.
"""
from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path
from typing import Any

SUPPORTED_FAULTS = frozenset({
    "drop_observation",
    "stale_observation",
    "wrong_edge_identity",
    "deny_boundary",
    "remove_front_coverage",
})
_STATE_TRIGGER_STARTS = {}


def _window_bounds(window, *, index, config_path, simulation_time_s, planner_state):
    condition = window.get("start_condition")
    if condition is None:
        return float(window["start_s"]), float(window["end_s"])
    if (condition != {"type": "planner_state", "equals": "EXECUTING"}
            or not isinstance(window.get("duration_s"), (int, float))
            or isinstance(window.get("duration_s"), bool)
            or not math.isfinite(float(window["duration_s"]))
            or float(window["duration_s"]) <= 0):
        raise ValueError("state-triggered fault window is invalid")
    key = (str(config_path), index)
    start_s = _STATE_TRIGGER_STARTS.get(key)
    if start_s is None and planner_state == "EXECUTING":
        start_s = float(simulation_time_s)
        _STATE_TRIGGER_STARTS[key] = start_s
    if start_s is None:
        return math.inf, math.inf
    return start_s, start_s + float(window["duration_s"])


def apply_lane_change_test_fault(observation: Any, *, simulation_time_s: float,
                                 edge_key: str | None, config_path: str | None,
                                 planner_state: str | None = None,
                                 ) -> tuple[Any, str | None]:
    """Apply one explicitly configured evidence fault, otherwise pass through."""
    if not config_path:
        return observation, None
    try:
        config = json.loads(Path(config_path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        return observation, "fault_config_unreadable"
    if not isinstance(config, dict) or config.get("schema_version") != 1:
        return observation, "fault_config_schema_invalid"
    if config.get("test_only") is not True:
        return observation, "fault_config_not_test_only"
    if config.get("enabled") is not True:
        return observation, None
    windows = config.get("windows")
    if not isinstance(windows, list):
        return observation, "fault_config_windows_invalid"
    if (not isinstance(simulation_time_s, (int, float))
            or isinstance(simulation_time_s, bool)
            or not math.isfinite(float(simulation_time_s))):
        return observation, "fault_config_simulation_time_invalid"
    for window in windows:
        if not isinstance(window, dict):
            return observation, "fault_config_windows_invalid"
        try:
            if "start_condition" in window:
                if not isinstance(window.get("duration_s"), (int, float)):
                    raise TypeError("state-triggered fault duration must be numeric")
            else:
                start_s = window["start_s"]
                end_s = window["end_s"]
                if (not isinstance(start_s, (int, float)) or isinstance(start_s, bool)
                        or not isinstance(end_s, (int, float)) or isinstance(end_s, bool)):
                    raise TypeError("fault window bounds must be numeric")
                start_s, end_s = float(start_s), float(end_s)
        except (KeyError, TypeError, ValueError, OverflowError):
            return observation, "fault_config_windows_invalid"
        target_edge = window.get("edge_key", "*")
        fault = window.get("fault")
        if (("start_condition" not in window
             and (not math.isfinite(start_s) or not math.isfinite(end_s) or start_s >= end_s))
                or not isinstance(target_edge, str) or not target_edge
                or not isinstance(fault, str) or fault not in SUPPORTED_FAULTS):
            return observation, "fault_config_windows_invalid"
    for index, window in enumerate(windows):
        try:
            start_s, end_s = _window_bounds(
                window, index=index, config_path=config_path,
                simulation_time_s=float(simulation_time_s), planner_state=planner_state,
            )
        except (KeyError, TypeError, ValueError, OverflowError):
            return observation, "fault_config_windows_invalid"
        fault = window.get("fault")
        target_edge = window.get("edge_key", "*")
        if (not start_s <= float(simulation_time_s) < end_s
                or target_edge not in ("*", edge_key)):
            continue
        if fault == "drop_observation":
            return None, fault
        if observation is None:
            return None, fault
        if fault == "stale_observation":
            observation = replace(
                observation,
                observation_timestamp_s=float(simulation_time_s) - 1.0,
            )
        elif fault == "wrong_edge_identity":
            observation = replace(
                observation,
                edge_key=f"{getattr(observation, 'edge_key', '')}:injected-wrong-edge",
            )
        elif fault == "deny_boundary":
            observation = replace(observation, boundary_crossing_allowed=False)
        elif fault == "remove_front_coverage":
            observation = replace(observation, front_coverage_valid=False, front_clear=False)
        return observation, fault
    return observation, None
