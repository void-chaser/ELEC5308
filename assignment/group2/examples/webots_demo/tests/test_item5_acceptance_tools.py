"""Issue #49 item-5 acceptance instruments: the bits a run's verdict depends on.

These are focused checks on the launcher's end condition and the analyzer's
name handling; the Webots runs themselves are external evidence.
"""
from __future__ import annotations

import sys
from pathlib import Path

WEBOTS = Path(__file__).resolve().parents[1]
TOOLS_DIR = WEBOTS / "tools"
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
for _path in (TOOLS_DIR, CONTROLLER_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import analyze_integration_run as analyzer
import run_integration_verification as runner


def _rows(speed, target, station, phase="ROAD_LANE_KEEP", n=16, dt=0.5):
    return [
        {"t": round(index * dt, 3), "speed_mps": speed, "final_target_mps": target,
         "route_station_m": station, "driving_phase": phase}
        for index in range(n)
    ]


def test_route_end_needs_the_goal_station_not_only_rest():
    criteria = {"stopped_speed_mps": 0.05, "end_stop_hold_s": 1.0,
                "scenarios": {"light_two_junction": {}}}
    spec = {"goal_station_m": 395.0}
    at_red = _rows(0.0, 0.0, station=250.0, phase="JUNCTION_APPROACH")
    done, reason = runner.scenario_done(at_red, "light_two_junction", criteria, spec)
    assert done is False
    assert reason == "route end not reached"

    at_goal = _rows(0.0, 0.0, station=391.0)
    done, reason = runner.scenario_done(at_goal, "light_two_junction", criteria, spec)
    assert done is True


def test_analyzer_normalises_the_light_channel_name():
    assert analyzer.normalise_channels(["lights"]) == {"traffic_lights"}
    assert analyzer.normalise_channels(["objects", "lidar"]) == {"objects", "lidar"}


def test_analyzer_has_a_checker_for_every_declared_scenario():
    declared = {
        "obstacle_path", "obstacle_adjacent", "obstacle_connector", "obstacle_release",
        "light_straight", "light_two_junction", "combined_single", "combined_two_junction",
    }
    covered = set(analyzer.CHECKS) | {"light_straight", "light_two_junction"} | set(
        analyzer.COMBINED_SCENARIOS)
    assert declared <= covered
