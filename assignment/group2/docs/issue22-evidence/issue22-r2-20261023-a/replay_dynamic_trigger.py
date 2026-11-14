"""Replay the dynamic-rear trigger over the round-1 F run (offline, no Webots)."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
RUN = ROOT / "docs/issue22-evidence/issue22-r1-20261023-c/dynamic_rear_ttc_F_left"
sys.path.insert(0, str(ROOT / "examples/webots_demo/controllers/lane_change_truth"))
from lane_change_scenario_runtime import LaneChangeScenarioRuntime  # noqa: E402
OUT = Path(__file__).resolve().parent / "dynamic_trigger_replay.json"
WINDOW = 0.5
PERIOD = 0.05
TARGET = 12.0
SPEED_TOL = 0.5
DERIV_TOL = 1.0


def read_jsonl(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _samples(history, end, factor):
    return [row for row in history
            if row["def"] == "GRID_PARKED_001"
            and end - row["simulation_time_s"] <= WINDOW + factor * PERIOD]


def _values_ok(samples):
    for row in samples:
        derivative = row.get("position_derivative_along_lane_mps")
        if derivative is None or abs(derivative - TARGET) > DERIV_TOL:
            return False
        if abs(row["velocity_along_lane_mps"] - TARGET) > SPEED_TOL:
            return False
    return True


def legacy(history, end):
    samples = [row for row in history
               if row["def"] == "GRID_PARKED_001"
               and end - row["simulation_time_s"] <= WINDOW]
    if len(samples) < 3 or samples[0]["simulation_time_s"] > end - WINDOW:
        return False
    return _values_ok(samples)


def proposed(history, end):
    samples = _samples(history, end, 1)
    if len(samples) < 3:
        return False
    if end - samples[0]["simulation_time_s"] < WINDOW:
        return False
    for previous, current in zip(samples, samples[1:]):
        if current["simulation_time_s"] - previous["simulation_time_s"] > 2 * PERIOD:
            return False
    return _values_ok(samples)


def syn(rows):
    return [{"def": "GRID_PARKED_001", "simulation_time_s": t,
             "velocity_along_lane_mps": v, "position_derivative_along_lane_mps": v}
            for t, v in rows]


def main():
    trace = read_jsonl(RUN / "ego_trace.jsonl")
    motion = read_jsonl(RUN / "actor_motion.jsonl")
    trigger = json.loads((RUN / "scenario.json").read_text(encoding="utf-8"))["request_trigger"]
    tangent = trigger["lane_tangent_xy"]
    low, high = trigger["gap_window_m"]
    index = 0
    in_window = 0
    legacy_ok = 0
    proposed_ok = 0
    first_proposed = None
    production_ok = 0
    production_mismatches = []
    for row in trace:
        while index < len(motion) and motion[index]["simulation_time_s"] <= row["simulation_time_s"]:
            index += 1
        if index == 0:
            continue
        actor_row = motion[index - 1]
        ego = row["ego_position_xy_m"]
        delta = ((actor_row["position_xy_m"][0] - ego[0]) * tangent[0]
                 + (actor_row["position_xy_m"][1] - ego[1]) * tangent[1])
        gap = -delta
        if not low <= gap <= high:
            continue
        in_window += 1
        history = motion[:index]
        end = actor_row["simulation_time_s"]
        leg = legacy(history, end)
        prop = proposed(history, end)
        runtime = object.__new__(LaneChangeScenarioRuntime)
        runtime._recent_motion = history
        prod = runtime._actor_speed_stable("GRID_PARKED_001", trigger)
        if prod != prop:
            production_mismatches.append({"simulation_time_s": row["simulation_time_s"],
                                          "proposed": prop, "production": prod})
        production_ok += prod
        legacy_ok += leg
        proposed_ok += prop
        if prop and first_proposed is None:
            first_proposed = {"simulation_time_s": row["simulation_time_s"],
                              "gap_m": gap, "ego_speed_mps": row["ego_speed_mps"],
                              "oldest_sample_age_s": end - _samples(history, end, 1)[0][
                                  "simulation_time_s"]}
    steady = _samples(syn([(0.43, 11.7), (0.49, 11.7), (0.55, 11.7), (0.61, 11.7),
                           (0.67, 11.7), (0.73, 11.7)]), 0.73, 1)
    negatives = {
        "speed_out_of_tolerance": proposed(
            syn([(0.43, 11.7), (0.49, 11.7), (0.55, 12.6), (0.61, 11.7)]), 0.61),
        "two_samples": proposed(syn([(0.55, 11.7), (0.61, 11.7)]), 0.61),
        "hole_0.2s": proposed(
            syn([(0.31, 11.7), (0.37, 11.7), (0.43, 11.7), (0.63, 11.7)]), 0.63),
        "oldest_age_0.30s": proposed(
            syn([(0.31, 11.7), (0.37, 11.7), (0.43, 11.7), (0.49, 11.7)]), 0.49),
    }
    report = {
        "run": str(RUN.relative_to(ROOT)).replace("\\", "/"),
        "motion_rows": len(motion),
        "in_window_ticks": in_window,
        "legacy_accepts": legacy_ok,
        "proposed_accepts": proposed_ok,
        "production_accepts": production_ok,
        "production_proposed_mismatches": production_mismatches,
        "first_proposed_accept": first_proposed,
        "negative_cases_rejected": negatives,
        "steady_window_samples": len(steady),
        "params": {"window_s": WINDOW, "motion_period_s": PERIOD,
                   "target_mps": TARGET, "speed_tol_mps": SPEED_TOL,
                   "derivative_tol_mps": DERIV_TOL},
    }
    OUT.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()