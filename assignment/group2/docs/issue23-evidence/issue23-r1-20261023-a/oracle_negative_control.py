#!/usr/bin/env python3
"""Mutation control for mesh_policy_oracle.py.

A PASS from the oracle is only meaningful if the oracle can also say FAIL.
This script feeds the oracle deliberately damaged copies of the checked-in
world and policy and asserts that each mutation is detected, with the check
name that should catch it.  It writes oracle_negative_control.json.

Nothing here is part of the shipped simulation path; it is evidence that the
oracle is live rather than vacuous.
"""
from __future__ import annotations

import json
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import mesh_policy_oracle as oracle

HERE = Path(__file__).resolve().parent
OUT_PATH = HERE / "oracle_negative_control.json"
POLICY = json.loads(oracle.POLICY_PATH.read_text(encoding="utf-8"))


def fmt(value: float) -> str:
    return f"{value:.5f}".rstrip("0").rstrip(".")


def point_text(x: float, y: float, z: float) -> str:
    return f"{fmt(x)} {fmt(y)} {fmt(z)}"


def write_policy(directory: Path, mutate) -> Path:
    policy = json.loads(json.dumps(POLICY))
    mutate(policy)
    path = directory / "mutated.lane_change_policy.json"
    path.write_text(json.dumps(policy, indent=2) + "\n", encoding="utf-8")
    return path


def first_crossing(policy: dict) -> dict:
    return policy["crossings"][0]


def run_case(name: str, description: str, expected: list[str], *,
             world: Path | None = None, policy: Path | None = None) -> dict:
    report = oracle.audit(world, policy)
    reasons = set()
    for item in report["crossings"]:
        reasons.update(item["reasons"])
    for check in report["reverse_checks"]["checks"]:
        if check["verdict"] != "PASS":
            reasons.add(check["name"])
    observed = sorted(reasons)
    missed = [item for item in expected if item not in reasons]
    return {
        "case": name,
        "description": description,
        "expected_failure_checks": expected,
        "observed_failure_checks": observed,
        "missed_expected_checks": missed,
        "verdict_is_fail": report["summary"]["verdict"] == "FAIL",
        "failed_crossings": report["summary"]["crossings_pass"],
        "mutation_detected": bool(observed) and not missed,
    }


def main() -> int:
    cases = []
    with tempfile.TemporaryDirectory() as raw:
        directory = Path(raw)

        def enter_exclusion(policy: dict) -> None:
            first_crossing(policy)["longitudinal_range_m"] = [10.0, 59.0]

        cases.append(run_case(
            "policy_interval_enters_junction_exclusion",
            "first crossing interval lowered from 20.0 m to 10.0 m",
            ["junction_exclusion_holds"],
            policy=write_policy(directory, enter_exclusion)))

        def push_high(policy: dict) -> None:
            first_crossing(policy)["longitudinal_range_m"] = [20.0, 63.0]

        cases.append(run_case(
            "policy_interval_sweep_leaves_road",
            "first crossing upper bound raised so low+25+25 crosses the 20 m exclusion",
            ["junction_exclusion_holds"],
            policy=write_policy(directory, push_high)))

        def move_onto_yellow(policy: dict) -> None:
            first_crossing(policy)["boundary_offset_from_road_center_m"] = 0.22

        cases.append(run_case(
            "policy_boundary_moved_onto_double_yellow",
            "first crossing boundary offset set to the 0.22 m yellow centre line",
            ["no_yellow_on_line", "dash_train_present"],
            policy=write_policy(directory, move_onto_yellow)))

        def move_onto_edge(policy: dict) -> None:
            first_crossing(policy)["boundary_offset_from_road_center_m"] = 7.0

        cases.append(run_case(
            "policy_boundary_moved_to_outer_edge",
            "first crossing boundary offset set to 7.0 m on a two-lane road",
            ["dash_train_present"],
            policy=write_policy(directory, move_onto_edge)))

        # -- world mutations -------------------------------------------------
        text = oracle.WORLD_PATH.read_text(encoding="utf-8")

        raised = text.replace(" 0.045,", " 0.05,")
        raised_path = directory / "raised_white.wbt"
        raised_path.write_text(raised, encoding="utf-8")
        cases.append(run_case(
            "world_white_layer_raised_off_the_road",
            "every 0.045 m road-white face raised to 0.050 m",
            ["dash_train_present"],
            world=raised_path))

        shifted_path = directory / "shifted_dash_line.wbt"
        shift_result = _shift_dash_line(text, "G_V_B_2_3", 3.5, 0.30, shifted_path)
        cases.append(run_case(
            "world_dash_line_shifted_laterally",
            f"the {shift_result['polygons']} dash polygons on G_V_B_2_3 offset "
            "3.5 m moved 0.30 m sideways",
            ["dash_train_present"],
            world=shifted_path))
        cases[-1]["shifted_polygons"] = shift_result["polygons"]
        cases[-1]["shift_verified_in_text"] = shift_result["verified"]

    summary = {
        "cases_total": len(cases),
        "cases_detected": sum(1 for case in cases if case["mutation_detected"]),
        "verdict": ("PASS" if all(case["mutation_detected"] for case in cases)
                    else "FAIL"),
    }
    payload = {
        "control": "oracle_negative_control.py",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "baseline_verdict": oracle.audit()["summary"]["verdict"],
        "cases": cases,
        "summary": summary,
    }
    OUT_PATH.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    for case in cases:
        state = "detected" if case["mutation_detected"] else "MISSED"
        print(f"{state:8s} {case['case']}: {case['observed_failure_checks']}")
    print(f"verdict {summary['verdict']} "
          f"({summary['cases_detected']}/{summary['cases_total']} mutations detected)")
    print(f"baseline stays {payload['baseline_verdict']}")
    return 0 if summary["verdict"] == "PASS" else 1


def _shift_dash_line(text: str, road_id: str, offset: float, shift: float,
                     target: Path) -> dict:
    """Move every dash polygon on one boundary line sideways in the world text."""
    mesh = oracle.build_mesh(text)
    roads = oracle.parse_roads(text)
    road_by_id = {road["road_id"]: road for road in roads}
    frames = {key: oracle.road_frame(value) for key, value in road_by_id.items()}
    assigned = oracle._assign_rects(mesh, road_by_id, frames)
    frame = frames[road_id]
    corners = []
    for rect in assigned["GRID_WHITE"].get(road_id, ()):
        if (abs(rect["z"] - 0.045) <= 1e-3
                and abs(rect["width_m"] - oracle.DASH_WIDTH_M) <= 5e-3
                and abs(rect["offset_mid"] - offset) <= 0.02
                and rect["length_m"] <= oracle.DASH_LENGTH_M + 5e-3):
            corners.append((rect["corners"], rect["z"]))
    # The checked-in world puts every coordinate of a shape on one line,
    # comma separated; keep a newline-indented fallback for generator output.
    mutated = text
    replaced = 0
    for quad, z in corners:
        for separator in (", ", ",\n        "):
            old = separator.join(point_text(x, y, z) for x, y in quad)
            if mutated.count(old) != 1:
                continue
            new = separator.join(point_text(
                x + shift * frame["normal"][0],
                y + shift * frame["normal"][1], z) for x, y in quad)
            mutated = mutated.replace(old, new)
            replaced += 1
            break
    target.write_text(mutated, encoding="utf-8")
    return {"polygons": replaced, "found": len(corners),
            "verified": replaced == len(corners) and replaced > 0}


if __name__ == "__main__":
    raise SystemExit(main())
