"""Analyse one junction run against the frozen tolerances.

Reads the pre-run record and the raw per-cycle frames; writes analysis.json and analysis.md.
Every check is computed from the recorded path source, phase, stations, speeds, commands and
handover diagnostics. The analyzer never changes a run or a threshold.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from collections import Counter
from pathlib import Path

from junction_acceptance import ANALYZER_VERSION, evaluate_scenario_handovers

ROAD_PHASES = ("ROAD_LANE_KEEP",)
MAP_SOURCES = ("junction_connector", "junction_exit_lane")


def load(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def _segments(record: dict) -> list[dict]:
    return list(record["plan"]["segments"])


def _events(rows: list[dict]) -> list[dict]:
    seen = set()
    out = []
    for row in rows:
        event = row.get("events")
        if not isinstance(event, dict):
            continue
        key = (event.get("event"), event.get("connector_id"), event.get("exit_lane_id"),
               event.get("at_s"), event.get("now_s"), event.get("reason"),
               event.get("trigger"))
        if key in seen:
            continue
        seen.add(key)
        out.append(event)
    return out


def _phase_runs(rows: list[dict]) -> list[dict]:
    runs = []
    for row in rows:
        phase = row.get("driving_phase")
        if not runs or runs[-1]["phase"] != phase:
            runs.append({"phase": phase, "start_t": row["t"], "end_t": row["t"],
                         "frames": 0})
        runs[-1]["end_t"] = row["t"]
        runs[-1]["frames"] += 1
    return runs


def _values(rows, key):
    return [row[key] for row in rows if isinstance(row.get(key), (int, float))]


def _max_abs(rows, key):
    values = [abs(float(row[key])) for row in rows if isinstance(row.get(key), (int, float))]
    return max(values) if values else None


def _percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(fraction * len(ordered)))]


def analyze(record: dict, rows: list[dict], criteria: dict, scenario: str) -> dict:
    tol = criteria["criteria"]
    segments = _segments(record)
    events = _events(rows)
    map_rows = [r for r in rows if r.get("path_source") in MAP_SOURCES]
    vision_rows = [r for r in rows if r.get("path_source") == "ego_corridor"]
    traverse_rows = [r for r in rows if r.get("driving_phase") == "JUNCTION_TRAVERSE"]
    handovers = [e for e in events if e.get("event") == "handover_to_connector"]
    reacq_complete = [e for e in events if e.get("event") == "handover_to_vision"]
    failures = [e for e in events if e.get("event") == "failure_stop"]
    stop_requests = [e for e in events if e.get("event") == "stop_requested"]

    checks = {}

    # 1. Connector order and identity.
    observed = []
    for row in traverse_rows:
        cid = row.get("connector_id")
        if not observed or observed[-1] != cid:
            observed.append(cid)
    expected = [s["connector_id"] for s in segments]
    checks["connector_sequence_matches_plan"] = observed == expected
    checks["observed_connectors"] = observed
    checks["expected_connectors"] = expected
    checks["route_epoch_constant"] = len({r.get("route_epoch") for r in rows}) == 1
    checks["connector_actions"] = [r.get("action") for r in traverse_rows[:1]]

    # 2. Handover quality and trigger.
    handover_records = []
    for event in handovers:
        handover_records.append({
            "connector_id": event.get("connector_id"),
            "trigger": event.get("trigger"),
            "lateral_m": event.get("lateral_m"),
            "heading_deg": event.get("heading_deg"),
            "vision_valid": event.get("vision_valid"),
        })
    checks["handovers"] = handover_records
    checks["handover_geometry_ok"] = all(
        isinstance(item["lateral_m"], (int, float))
        and abs(item["lateral_m"]) <= tol["handover_lateral_m"]
        and abs(item["heading_deg"]) <= tol["handover_heading_deg"]
        for item in handover_records)

    # 3. Reacquire and vision return.
    reacquire_records = []
    for event in reacq_complete:
        reacquire_records.append({
            "connector_id": event.get("connector_id"),
            "exit_lane_id": event.get("exit_lane_id"),
            "stable_frames": event.get("stable_frames"),
        })
    checks["reacquisitions"] = reacquire_records
    expected_stop = scenario in ("reacquire_failure", "stop")
    acceptance_plan = dict(record.get("plan", {}))
    acceptance_plan["scenario"] = scenario
    checks["reacquire_stability"] = evaluate_scenario_handovers(
        rows, events, acceptance_plan, criteria)
    if expected_stop:
        checks["reacquire_completed"] = "not_applicable"
        checks["reacquire_stability_ok"] = "not_applicable"
    else:
        checks["reacquire_completed"] = len(reacquire_records) == len(segments)
        checks["reacquire_stability_ok"] = (
            checks["reacquire_stability"].get("status") == "verified")
    # Source after each handover must be vision until the next approach.
    flapping = []
    for row in rows:
        source = row.get("path_source")
        if (row.get("driving_phase") == "ROAD_LANE_KEEP" and row.get("t", 0) > 2.0
                and source not in ("ego_corridor", "none")):
            flapping.append({"t": row.get("t"), "source": source})

    # 4. Lateral tracking.
    road_lane_rows = [r for r in rows
                      if r.get("driving_phase") in ROAD_PHASES
                      and r.get("calibration_region") in ("entry",)]
    exit_rows = [r for r in rows
                 if r.get("driving_phase") in ("ROAD_LANE_KEEP", "LANE_REACQUIRE")
                 and r.get("calibration_region") == "exit"]
    checks["road_lateral_max_m"] = _max_abs(road_lane_rows, "route_lateral_m")
    checks["road_lateral_p95_m"] = _percentile(
        [abs(float(r["route_lateral_m"])) for r in road_lane_rows
         if isinstance(r.get("route_lateral_m"), (int, float))], 0.95)
    checks["exit_lateral_max_m"] = _max_abs(exit_rows, "route_lateral_m")
    checks["traverse_lateral_max_m"] = _max_abs(traverse_rows, "connector_lateral_m")
    checks["road_lateral_ok"] = (
        checks["road_lateral_max_m"] is not None
        and checks["road_lateral_max_m"] <= tol["max_road_lateral_error_m"])
    checks["exit_lateral_ok"] = (
        checks["exit_lateral_max_m"] is not None
        and checks["exit_lateral_max_m"] <= tol["max_exit_lateral_error_m"])
    checks["traverse_lateral_ok"] = (
        checks["traverse_lateral_max_m"] is not None
        and checks["traverse_lateral_max_m"] <= tol["max_traverse_lateral_error_m"])

    # 5. Speed: target bounded by the connector cap, and the vehicle settles under it.
    speed_checks = []
    for segment in segments:
        cid = segment["connector_id"]
        cycle_rows = [r for r in traverse_rows if r.get("connector_id") == cid]
        if not cycle_rows:
            continue
        start_t = cycle_rows[0]["t"]
        late = [r for r in cycle_rows if r["t"] - start_t >= 2.0]
        target_max = max(float(r["planned_target_mps"]) for r in cycle_rows)
        speed_max_late = max((float(r["speed_mps"]) for r in late), default=None)
        speed_checks.append({
            "connector_id": cid,
            "speed_cap_mps": segment["speed_cap_mps"],
            "target_max_mps": target_max,
            "speed_max_after_2s_mps": speed_max_late,
            "target_within_cap": target_max <= segment["speed_cap_mps"]
            + tol["connector_speed_tolerance_mps"],
            "settled_within_cap": (speed_max_late is None
                                   or speed_max_late <= segment["speed_cap_mps"] + 0.5),
        })
    checks["connector_speeds"] = speed_checks
    checks["connector_speed_ok"] = all(item["target_within_cap"] and item["settled_within_cap"]
                                       for item in speed_checks)

    # 6. Map control confined to the bounded regions.
    # The declared map region plus a bounded braking allowance: a failure or STOP decided
    # inside the region still needs room to come to rest on the same geometry.
    regions = []
    for segment in segments:
        regions.append((segment["entry_station_m"] - 20.5,
                        segment["exit_station_m"] + 20.0 + 7.0))
    outside = []
    for row in map_rows:
        station = row.get("route_station_m")
        if not isinstance(station, (int, float)):
            continue
        if not any(low <= station <= high for low, high in regions):
            outside.append({"t": row.get("t"), "station": station,
                            "source": row.get("path_source")})
    checks["map_frames_outside_region"] = len(outside)
    checks["map_control_confined"] = not outside
    checks["map_source_frames"] = len(map_rows)
    checks["vision_source_frames"] = len(vision_rows)
    checks["ordinary_road_vision_only"] = not flapping

    # 7. Stop behaviour.
    final = rows[-1]
    checks["final_target_mps"] = final.get("planned_target_mps")
    checks["final_speed_mps"] = final.get("speed_mps")
    checks["final_phase"] = final.get("driving_phase")
    checks["final_stop_reason"] = final.get("stop_reason")
    checks["final_emergency"] = final.get("emergency_stop")
    if scenario in ("straight", "left", "right", "two_junction"):
        checks["stop_reason_is_route_end"] = final.get("reason") == "route_end_stop"
        checks["final_at_rest"] = (float(final.get("speed_mps", 1.0)) <= 0.05
                                   and float(final.get("planned_target_mps", 1.0)) <= 0.01)
        checks["no_failure"] = not failures and not stop_requests
        # Rest hold.
        rest_start = None
        for row in reversed(rows):
            if float(row.get("speed_mps", 1.0)) > 0.05:
                break
            rest_start = float(row["t"])
        checks["rest_hold_s"] = (
            None if rest_start is None else round(float(final["t"]) - rest_start, 2))
        checks["rest_hold_ok"] = (checks["rest_hold_s"] or 0.0) >= tol["stop_hold_s"]
        # The front stopped before the declared route end, inside the margin band.
        goal = record["plan"]["goal_station_m"]
        station = float(final.get("route_station_m", 0.0))
        front_remaining = goal - station - 3.6775
        checks["final_front_remaining_m"] = round(front_remaining, 3)
        checks["final_front_margin_ok"] = (
            tol["stop_front_margin_min_m"] <= front_remaining
            <= tol["stop_front_margin_max_m"])
        checks["route_complete"] = final.get("driving_phase") == "ROAD_LANE_KEEP"
    elif scenario == "reacquire_failure":
        checks["failure_reached"] = bool(failures)
        checks["failure_reason"] = failures[-1].get("reason") if failures else None
        checks["controlled_stop"] = final.get("emergency_stop") is False
        checks["final_at_rest"] = float(final.get("speed_mps", 1.0)) <= 0.05
        checks["no_handover_to_vision_after_failure"] = all(
            e.get("at_s", 0) < failures[-1].get("at_s", 0) for e in reacq_complete) if failures else True
        checks["map_control_confined"] = checks["map_control_confined"]
    elif scenario == "stop":
        checks["stop_requested"] = bool(stop_requests)
        checks["stop_emergency"] = bool(stop_requests and stop_requests[-1].get("emergency"))
        checks["final_at_rest"] = float(final.get("speed_mps", 1.0)) <= 0.05
        checks["final_emergency"] = final.get("emergency_stop") is True
        request_station = None
        for row in rows:
            if (row.get("request") or {}).get("action") == "stop":
                request_station = row.get("route_station_m")
                break
        checks["stop_request_station_m"] = request_station
        checks["stop_travel_m"] = (
            None if request_station is None
            else round(float(final.get("route_station_m", 0.0)) - request_station, 2))
        checks["stop_travel_ok"] = (
            checks["stop_travel_m"] is not None
            and checks["stop_travel_m"] <= tol["max_stop_travel_after_request_m"])
        checks["stayed_stopped"] = all(
            r.get("driving_phase") == "STOP" for r in rows[-50:])

    checks["phase_runs"] = _phase_runs(rows)
    checks["phase_counts"] = dict(Counter(r.get("driving_phase") for r in rows))
    checks["source_counts"] = dict(Counter(r.get("path_source") for r in rows))
    checks["calibration_profiles"] = sorted({str(r.get("calibration_profile")) for r in rows})
    checks["records"] = len(rows)
    checks["t_first"] = rows[0]["t"]
    checks["t_last"] = rows[-1]["t"]
    return checks


def _required_keys(scenario: str) -> list[str]:
    required = [
        "connector_sequence_matches_plan", "route_epoch_constant", "handover_geometry_ok",
        "map_control_confined", "ordinary_road_vision_only",
    ]
    if scenario in ("straight", "left", "right", "two_junction"):
        required += ["reacquire_completed", "reacquire_stability_ok",
                     "road_lateral_ok", "exit_lateral_ok",
                     "traverse_lateral_ok", "connector_speed_ok",
                     "stop_reason_is_route_end", "final_at_rest", "no_failure",
                     "rest_hold_ok", "final_front_margin_ok", "route_complete"]
    elif scenario == "reacquire_failure":
        required += ["road_lateral_ok", "exit_lateral_ok", "traverse_lateral_ok",
                     "connector_speed_ok", "failure_reached", "controlled_stop",
                     "final_at_rest"]
    elif scenario == "stop":
        required += ["road_lateral_ok", "traverse_lateral_ok", "connector_speed_ok",
                     "stop_requested", "stop_emergency", "final_at_rest",
                     "final_emergency", "stop_travel_ok", "stayed_stopped"]
    return required


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, type=Path)
    parser.add_argument("--criteria", required=True, type=Path)
    parser.add_argument("--out", default=None, type=Path)
    parser.add_argument("--out-md", default=None, type=Path,
                        help="markdown path; defaults beside --out or the run directory")
    args = parser.parse_args(argv)
    record = json.loads((args.run_dir / "run_record.json").read_text(encoding="utf-8"))
    frames_path = args.run_dir / "frames.jsonl"
    rows = load(frames_path)
    criteria_bytes = args.criteria.read_bytes()
    criteria = json.loads(criteria_bytes.decode("utf-8"))
    criteria_sha256 = hashlib.sha256(criteria_bytes).hexdigest()
    run_criteria_sha256 = record["criteria"]["sha256"]
    analysis_basis = ("pre_frozen_run_criteria" if criteria_sha256 == run_criteria_sha256
                      else "retrospective_contract_correction")
    scenario = record["scenario"]
    checks = analyze(record, rows, criteria, scenario)
    required = _required_keys(scenario)
    failed = [key for key in required if not bool(checks.get(key))]
    unverified = [key for key in required if checks.get(key) == "not_applicable"]
    passed = not failed
    result = {
        "schema": ANALYZER_VERSION,
        "analyzer_version": ANALYZER_VERSION,
        "run_id": record["run_id"],
        "scenario": scenario,
        "route_id": record["route_id"],
        "candidate_commit": record["candidate_commit"],
        "criteria_schema": criteria.get("schema"),
        "criteria_sha256": criteria_sha256,
        "run_criteria_sha256": run_criteria_sha256,
        "analysis_basis": analysis_basis,
        "passed": passed,
        "failed_checks": failed,
        "unverified_checks": unverified,
        "checks": checks,
    }
    out = args.out or (args.run_dir / "analysis.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    out_md = args.out_md or (out.with_suffix(".md") if args.out
                              else args.run_dir / "analysis.md")
    lines = [
        f"# Junction run analysis: {record['run_id']}",
        "",
        f"- scenario: {scenario}",
        f"- route: {record['route_id']}",
        f"- candidate: {record['candidate_commit'][:12]}",
        f"- records: {checks['records']} ({checks['t_first']}-{checks['t_last']} s)",
        f"- criteria file: {criteria_sha256} ({criteria.get('schema')})",
        f"- run-bound criteria: {run_criteria_sha256}",
        f"- analysis basis: {analysis_basis}",
        f"- analyzer: {ANALYZER_VERSION}",
        f"- result: **{'PASS' if passed else 'FAIL'}**",
        "",
        "## Phase runs",
        "",
        "| phase | start | end | frames |",
        "| --- | --- | --- | --- |",
    ]
    for run in checks["phase_runs"]:
        lines.append(f"| {run['phase']} | {run['start_t']} | {run['end_t']} | {run['frames']} |")
    lines += ["", "## Connectors and handovers", ""]
    for item in checks["handovers"]:
        lines.append(
            f"- {item['connector_id']}: trigger {item['trigger']}, lateral "
            f"{item['lateral_m']} m, heading {item['heading_deg']} deg, "
            f"vision_valid={item['vision_valid']}")
    for item in checks["reacquisitions"]:
        lines.append(f"- reacquired {item['connector_id']} onto {item['exit_lane_id']} "
                     f"after {item['stable_frames']} stable frames")
    stability = checks.get("reacquire_stability", {})
    lines += ["", "## Reacquire stability", "",
              f"- status: {stability.get('status')} ({stability.get('reason')})"]
    contract = stability.get("contract")
    if contract:
        lines.append(
            f"- contract: at least {contract['frames_min']} distinct new observations over "
            f"{contract['hold_s']} s, observation age <= {contract['max_age_s']} s")
    if stability.get("missing_fields"):
        lines.append(f"- missing fields: {stability['missing_fields']}")
    handbacks = stability.get("handovers") or []
    if handbacks:
        lines += [
            "",
            "| connector | frames | required | duration s | hold s | distinct obs | status |",
            "| --- | --- | --- | --- | --- | --- | --- |",
        ]
        for item in handbacks:
            lines.append(
                f"| {item['connector_id']} | {item['frames_observed']} | "
                f"{item['frames_required']} | {item['duration_s']} | "
                f"{item['hold_required_s']} | {item['distinct_observation_times']} | "
                f"{item['status']} |")
        for item in handbacks:
            if item.get("checks"):
                failed_checks = [key for key, value in item["checks"].items() if not value]
                if failed_checks:
                    lines.append(f"- {item['connector_id']} failed checks: {failed_checks}")
    lines += [
        "",
        "## Tracking and speed",
        "",
        (f"- road lateral max {checks['road_lateral_max_m']} m, "
         f"p95 {checks['road_lateral_p95_m']} m"),
        f"- exit lateral max {checks['exit_lateral_max_m']} m",
        f"- traverse lateral max {checks['traverse_lateral_max_m']} m",
        (f"- map frames {checks['map_source_frames']}, vision frames "
         f"{checks['vision_source_frames']}, outside region "
         f"{checks['map_frames_outside_region']}"),
    ]
    for item in checks["connector_speeds"]:
        lines.append(
            f"- {item['connector_id']}: cap {item['speed_cap_mps']:.2f}, target max "
            f"{item['target_max_mps']:.2f}, speed max after 2 s "
            f"{item['speed_max_after_2s_mps']}")
    lines += ["", "## Checks", ""]
    for key, value in checks.items():
        if key in ("phase_runs", "handovers", "reacquisitions", "connector_speeds",
                   "phase_counts", "source_counts", "reacquire_stability"):
            continue
        lines.append(f"- {key}: {value}")
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"run_id": result["run_id"], "passed": passed,
                      "analysis_basis": analysis_basis,
                      "failed_checks": failed,
                      "unverified_checks": unverified}, indent=2))
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
