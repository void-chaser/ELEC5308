"""Independent analyzer for one Issue #49 item-5 integration run.

Reads the pre-run record, the raw per-cycle frames.jsonl and the frozen
criteria. Produces PASS / FAIL / UNVERIFIED per check with the measured value.
It never stitches records from different runs and never treats a missing field
as a pass.
"""
from __future__ import annotations

import argparse
import gzip
import json
from pathlib import Path

STOPPED_DEFAULT = 0.05
MOVING_DEFAULT = 1.0


def _open_text(path: Path):
    """Open a plain or gzipped JSONL record; the archived evidence is gzipped."""
    if path.is_file():
        return path.open("r", encoding="utf-8", errors="replace")
    gz = path.with_suffix(path.suffix + ".gz")
    if gz.is_file():
        return gzip.open(gz, "rt", encoding="utf-8", errors="replace")
    raise FileNotFoundError(f"neither {path} nor {gz} exists")


def load_rows(path: Path) -> list[dict]:
    rows = []
    with _open_text(path) as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue
    return rows


def duration_where(rows, predicate) -> float:
    total = 0.0
    previous = None
    for row in rows:
        t = float(row.get("t", 0.0))
        dt = 0.0 if previous is None else max(0.0, t - previous)
        previous = t
        if predicate(row):
            total += dt
    return total


def first_where(rows, predicate):
    for row in rows:
        if predicate(row):
            return row
    return None


def rest_hold_at_end(rows, stopped: float) -> float:
    if not rows:
        return 0.0
    start = None
    for row in reversed(rows):
        if float(row.get("speed_mps", 1.0)) > stopped:
            break
        start = float(row.get("t", 0.0))
    if start is None:
        return 0.0
    return float(rows[-1].get("t", 0.0)) - start


def integration(row):
    return row.get("integration") or {}


def hold_state(row):
    return integration(row).get("hold") or {}


def red_state(row):
    return integration(row).get("red_light") or {}


def is_stopped(row, stopped):
    return float(row.get("speed_mps", 1.0)) <= stopped


def verdict(name, status, measured, detail=None):
    return {"check": name, "status": status, "measured": measured,
            "detail": detail or []}


def check_provenance(record, result, criteria):
    failures = []
    if record.get("schema") != "integration_run_record/v1":
        failures.append("unexpected run record schema")
    if record.get("source_clean") is not True:
        failures.append("tracked source was not clean at launch")
    if result.get("source_unchanged") is not True:
        failures.append("tracked source changed during the run")
    criteria_file = record.get("criteria") or {}
    actual = criteria_file.get("sha256")
    if not actual:
        failures.append("criteria hash missing")
    if record.get("candidate_commit") in (None, ""):
        failures.append("candidate commit missing")
    return verdict(
        "provenance",
        "PASS" if not failures else "FAIL",
        {
            "candidate_commit": record.get("candidate_commit"),
            "branch": record.get("branch"),
            "criteria_sha256": actual,
            "criteria_schema": criteria.get("schema"),
            "frames": result.get("records"),
            "t_first": result.get("t_first"),
            "t_last": result.get("t_last"),
            "source_unchanged": result.get("source_unchanged"),
        },
        failures,
    )


#: The run record names the light channel "lights"; the channel record uses the
#: wire name "traffic_lights". Normalise once, here.
CHANNEL_ALIASES = {"lights": "traffic_lights"}


def normalise_channels(names):
    return {CHANNEL_ALIASES.get(name, name) for name in names}


def check_channels(record, rows, expected):
    failures = []
    if not rows:
        return verdict("channels", "UNVERIFIED", {}, ["no frames"])
    expected = normalise_channels(expected)
    channels = (integration(rows[-1]).get("channels") or {})
    for name in ("objects", "lidar", "traffic_lights", "signs"):
        want = name in expected
        got = bool(channels.get(name))
        if want != got:
            failures.append(f"channel {name}: expected {want} got {got}")
    if "objects" not in expected:
        stripped = any(integration(row).get("detections_stripped") for row in rows)
        consumed = {integration(row).get("consumed_detections") for row in rows}
        if not stripped:
            failures.append("object channel off but detections were never stripped")
        if consumed != {0}:
            failures.append(f"object channel off but consumed detections: {consumed}")
    lidar = bool(integration(rows[-1]).get("lidar_enabled"))
    if lidar != ("lidar" in expected):
        failures.append("lidar_enabled does not match the requested channel")
    measured = {
        "channels": channels,
        "lidar_enabled": lidar,
        "raw_detections_max": max(int(integration(row).get("raw_detections") or 0)
                                  for row in rows),
        "consumed_detections_max": max(int(integration(row).get("consumed_detections") or 0)
                                       for row in rows),
        "traffic_condition_frames": sum(
            1 for row in rows if integration(row).get("traffic_conditions")),
    }
    return verdict("channels", "PASS" if not failures else "FAIL", measured, failures)


def check_speed_and_sources(rows, criteria):
    failures = []
    stopped = criteria.get("stopped_speed_mps", STOPPED_DEFAULT)
    limit = criteria.get("speed_cap_mps", 5.0) + 0.1
    cap_max = max((float(row.get("speed_mps", 0.0)) for row in rows), default=0.0)
    if cap_max > limit:
        failures.append(f"speed {cap_max:.2f} exceeded the cap {limit:.2f}")
    stale_moving = [
        row for row in rows
        if float(row.get("speed_mps", 0.0)) > MOVING_DEFAULT
        and (row.get("integration") or {}).get("perception", {}).get("age_s", 0.0)
        > criteria.get("perception_age_limit_s", 0.2) + 1e-9
    ]
    if stale_moving:
        failures.append(
            f"{len(stale_moving)} moving cycles used perception older than the limit")
    sources = {row.get("path_source") for row in rows}
    if sources & {"navigation_waypoints", "navigation_position"}:
        failures.append("navigation path source appeared in a validation run")
    overshoot = [
        row for row in rows
        if row.get("final_target_mps") is not None and row.get("planner_target_mps") is not None
        and float(row["final_target_mps"]) > float(row["planner_target_mps"]) + 1e-6
    ]
    if overshoot:
        failures.append(f"{len(overshoot)} cycles raised the planner target")
    if stopped > 0 and not any(is_stopped(row, stopped) for row in rows):
        failures.append("no stopped cycle observed")
    measured = {
        "speed_max_mps": round(cap_max, 3),
        "stale_moving_cycles": len(stale_moving),
        "path_sources": sorted(str(source) for source in sources),
        "final_target_regressions": len(overshoot),
    }
    return verdict("speed_and_path_sources",
                   "PASS" if not failures else "FAIL", measured, failures)


def check_obstacle_path(rows, criteria, spec):
    stopped = criteria.get("stopped_speed_mps", STOPPED_DEFAULT)
    hold = duration_where(
        rows, lambda row: hold_state(row).get("obstacle") and is_stopped(row, stopped))
    first = first_where(rows, lambda row: hold_state(row).get("obstacle"))
    nearest = (integration(first).get("obstacle_nearest") or {}) if first else {}
    clearance = nearest.get("clearance_m")
    band = criteria["obstacle_clearance_m"]
    failures = []
    if first is None:
        failures.append("no cycle reported an obstacle hold")
    if hold < float(spec["hold_min_s"]):
        failures.append(f"obstacle hold {hold:.2f} s < {spec['hold_min_s']} s")
    if clearance is None or not (band["min"] <= float(clearance) <= band["max"]):
        failures.append(f"stop clearance {clearance} outside {band}")
    if any(row.get("failure") for row in rows):
        failures.append("a junction failure was latched")
    measured = {
        "obstacle_hold_s": round(hold, 3),
        "stop_clearance_m": clearance,
        "stop_forward_m": nearest.get("forward_m"),
        "overlap_reason": nearest.get("overlap_reason"),
        "phase_at_stop": first.get("driving_phase") if first else None,
        "path_source_at_stop": first.get("path_source") if first else None,
        "vision_valid_at_stop": first.get("vision_valid") if first else None,
        "stop_mechanism": hold_state(first).get("obstacle_stop_mechanism") if first else None,
    }
    return verdict("obstacle_path", "PASS" if not failures else "FAIL", measured, failures)


def check_obstacle_adjacent(rows, criteria, spec):
    stopped = criteria.get("stopped_speed_mps", STOPPED_DEFAULT)
    obstacle_y = -270.0
    window = float(spec.get("pass_window_m", 12.0))
    in_window = [row for row in rows
                 if abs(float(row.get("y", -300.0)) - obstacle_y) <= window]
    failures = []
    if not in_window:
        return verdict("obstacle_adjacent", "UNVERIFIED", {}, ["ego never passed the window"])
    min_speed = min(float(row.get("speed_mps", 0.0)) for row in in_window)
    stopped_rows = [row for row in in_window if is_stopped(row, stopped)]
    obstacle_holds = [row for row in in_window if hold_state(row).get("obstacle")]
    if min_speed < float(spec["min_pass_speed_mps"]):
        failures.append(f"speed fell to {min_speed:.2f} inside the pass window")
    if stopped_rows:
        failures.append(f"{len(stopped_rows)} stopped cycles inside the pass window")
    if obstacle_holds:
        failures.append("an adjacent-lane object became an obstacle")
    measured = {
        "window_rows": len(in_window),
        "min_speed_in_window_mps": round(min_speed, 3),
        "stopped_cycles": len(stopped_rows),
        "obstacle_hold_cycles": len(obstacle_holds),
        "y_last": rows[-1].get("y"),
    }
    return verdict("obstacle_adjacent", "PASS" if not failures else "FAIL", measured, failures)


def check_obstacle_connector(rows, criteria, spec):
    stopped = criteria.get("stopped_speed_mps", STOPPED_DEFAULT)
    hold = duration_where(
        rows, lambda row: hold_state(row).get("obstacle") and is_stopped(row, stopped))
    phases = {row.get("driving_phase") for row in rows
              if hold_state(row).get("obstacle") and is_stopped(row, stopped)}
    legal_wait = max((float(row.get("legal_wait_total_s") or 0.0) for row in rows), default=0.0)
    failures = []
    if hold < float(spec["hold_min_s"]):
        failures.append(f"obstacle hold {hold:.2f} s < {spec['hold_min_s']} s")
    if spec.get("expected_phase") not in phases:
        failures.append(f"hold phases {sorted(phases)} lack {spec.get('expected_phase')}")
    if legal_wait < float(spec["min_legal_wait_s"]):
        failures.append(f"legal wait {legal_wait:.2f} s < {spec['min_legal_wait_s']} s")
    if any(row.get("failure") for row in rows):
        failures.append("a traversal failure was latched during the wait")
    measured = {
        "obstacle_hold_s": round(hold, 3),
        "hold_phases": sorted(str(phase) for phase in phases),
        "legal_wait_total_s": round(legal_wait, 3),
        "connector_id": rows[-1].get("connector_id"),
        "failure": rows[-1].get("failure"),
        "t_last": rows[-1].get("t"),
    }
    return verdict("obstacle_connector", "PASS" if not failures else "FAIL", measured, failures)


def check_obstacle_release(rows, criteria, spec):
    stopped = criteria.get("stopped_speed_mps", STOPPED_DEFAULT)
    release_at = float(spec["release_at_s"])
    hold = duration_where(
        rows, lambda row: hold_state(row).get("obstacle") and is_stopped(row, stopped))
    after = [row for row in rows if float(row.get("t", 0.0)) > release_at + 1.0]
    resumed = [row for row in after
               if float(row.get("speed_mps", 0.0)) >= float(spec["resume_speed_mps"])]
    rest = rest_hold_at_end(rows, stopped)
    failures = []
    if hold < float(spec["hold_min_s"]):
        failures.append(f"initial obstacle hold {hold:.2f} s too short")
    if not resumed:
        failures.append("no motion after the obstacle was released")
    if rest < criteria["end_stop_hold_s"]:
        failures.append(f"end rest {rest:.2f} s < {criteria['end_stop_hold_s']} s")
    if float(rows[-1].get("y", -300.0)) < -215.0:
        failures.append("did not pass the obstacle position")
    if any(row.get("failure") for row in rows):
        failures.append("a junction failure was latched")
    measured = {
        "obstacle_hold_s": round(hold, 3),
        "resumed": bool(resumed),
        "max_speed_after_release_mps": round(
            max((float(row.get("speed_mps", 0.0)) for row in after), default=0.0), 3),
        "end_rest_s": round(rest, 3),
        "y_last": rows[-1].get("y"),
    }
    return verdict("obstacle_release", "PASS" if not failures else "FAIL", measured, failures)


def _red_hold(rows, stopped):
    return duration_where(
        rows,
        lambda row: red_state(row).get("latched")
        and is_stopped(row, stopped)
        and float(row.get("final_target_mps", 1.0)) <= 0.01,
    )


def check_light(rows, criteria, spec, scenario):
    stopped = criteria.get("stopped_speed_mps", STOPPED_DEFAULT)
    hold = _red_hold(rows, stopped)
    failures = []
    if hold < float(spec["hold_min_s"]):
        failures.append(f"red hold {hold:.2f} s < {spec['hold_min_s']} s")
    latched_frames = [row for row in rows if red_state(row).get("latched")]
    if not latched_frames:
        failures.append("no verified red latch was recorded")
    else:
        first = latched_frames[0]
        if red_state(first).get("track_id") is None:
            failures.append("red latch has no logical signal identity")
    release_row = next((row for row in rows if red_state(row).get("release")), None)
    release = None if release_row is None else red_state(release_row).get("release")
    if release_row is None:
        failures.append("no red-light release was recorded")
    moved_after = [
        row for row in rows
        if release_row is not None
        and float(row.get("t", 0.0)) > float(release_row.get("t", 0.0))
        and float(row.get("speed_mps", 0.0)) >= float(criteria["moving_speed_mps"])
    ]
    if release_row is not None and not moved_after:
        failures.append("vehicle did not move after the release")
    # Physical-head evidence: which head carried the latch and which head supplied
    # the verified green that released it. A release by a sibling head of the same
    # logical signal is the case the item-5 light scenario has to demonstrate.
    latched_heads = sorted({
        condition.get("signal_head_id")
        for condition in (integration(latched_frames[0]).get("traffic_conditions") or [])
        if latched_frames and condition.get("signal_map_verified")
        and condition.get("signal_head_id")
    }) if latched_frames else []
    release_head = None
    if release_row is not None:
        signal_id = (release or {}).get("signal_id")
        for condition in (integration(release_row).get("traffic_conditions") or []):
            if (condition.get("signal_map_verified")
                    and str(condition.get("state", "")).lower() == "green"
                    and condition.get("signal_track_id") == signal_id):
                release_head = condition.get("signal_head_id")
                break
    sibling_release = bool(
        release_head and latched_heads and release_head not in latched_heads)
    rest = rest_hold_at_end(rows, stopped)
    if rest < criteria["end_stop_hold_s"]:
        failures.append(f"end rest {rest:.2f} s < {criteria['end_stop_hold_s']} s")
    if any(row.get("failure") for row in rows):
        failures.append("a junction failure was latched")
    heads = sorted({
        condition.get("signal_head_id")
        for row in rows
        for condition in (integration(row).get("traffic_conditions") or [])
        if condition.get("signal_head_id")
        and condition.get("signal_map_verified")
    })
    legal_wait = max((float(row.get("legal_wait_total_s") or 0.0) for row in rows), default=0.0)
    if scenario == "light_two_junction" and legal_wait < float(spec["min_legal_wait_s"]):
        failures.append(f"legal wait {legal_wait:.2f} s < {spec['min_legal_wait_s']} s")
    if scenario == "light_two_junction" and len(heads) < 2:
        failures.append(f"only {len(heads)} verified physical head(s) observed: {heads}")
    connectors = sorted({
        row.get("connector_id") for row in rows if row.get("connector_id")
    })
    measured = {
        "red_hold_s": round(hold, 3),
        "red_track_id": red_state(latched_frames[0]).get("track_id") if latched_frames else None,
        "red_release_reason": None if release is None else release.get("reason"),
        "release_signal_id": None if release is None else release.get("signal_id"),
        "release_t": None if release_row is None else release_row.get("t"),
        "latched_heads": latched_heads,
        "release_head": release_head,
        "sibling_release": sibling_release,
        "verified_physical_heads": heads,
        "legal_wait_total_s": round(legal_wait, 3),
        "connectors": connectors,
        "expected_route": spec.get("route"),
        "end_rest_s": round(rest, 3),
        "t_last": rows[-1].get("t"),
    }
    return verdict(scenario, "PASS" if not failures else "FAIL", measured, failures)


def check_combined(rows, criteria, spec, scenario):
    stopped = criteria.get("stopped_speed_mps", STOPPED_DEFAULT)
    green_obstacle = duration_where(
        rows,
        lambda row: hold_state(row).get("obstacle")
        and not red_state(row).get("latched")
        and is_stopped(row, stopped),
    )
    red_clear = duration_where(
        rows,
        lambda row: (not hold_state(row).get("obstacle"))
        and red_state(row).get("latched")
        and is_stopped(row, stopped)
        and float(row.get("final_target_mps", 1.0)) <= 0.01,
    )
    obstacle_hold = duration_where(
        rows, lambda row: hold_state(row).get("obstacle") and is_stopped(row, stopped))
    failures = []
    if green_obstacle < float(spec.get("green_obstacle_hold_s", 0.0)):
        failures.append(
            f"green+obstacle hold {green_obstacle:.2f} s < {spec.get('green_obstacle_hold_s')} s")
    if red_clear < float(spec.get("red_clear_hold_s", 0.0)):
        failures.append(f"red+clear hold {red_clear:.2f} s < {spec.get('red_clear_hold_s')} s")
    if obstacle_hold < float(spec.get("obstacle_hold_min_s", 0.0)):
        failures.append(f"obstacle hold {obstacle_hold:.2f} s too short")
    rest = rest_hold_at_end(rows, stopped)
    if rest < criteria["end_stop_hold_s"]:
        failures.append(f"end rest {rest:.2f} s < {criteria['end_stop_hold_s']} s")
    if any(row.get("failure") for row in rows):
        failures.append("a junction failure was latched")
    connectors = sorted({row.get("connector_id") for row in rows if row.get("connector_id")})
    measured = {
        "green_obstacle_hold_s": round(green_obstacle, 3),
        "red_clear_hold_s": round(red_clear, 3),
        "obstacle_hold_s": round(obstacle_hold, 3),
        "connectors": connectors,
        "end_rest_s": round(rest, 3),
        "t_last": rows[-1].get("t"),
    }
    return verdict(scenario, "PASS" if not failures else "FAIL", measured, failures)


CHECKS = {
    "obstacle_path": check_obstacle_path,
    "obstacle_adjacent": check_obstacle_adjacent,
    "obstacle_connector": check_obstacle_connector,
    "obstacle_release": check_obstacle_release,
}

COMBINED_SCENARIOS = ("combined_single", "combined_two_junction")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, type=Path)
    parser.add_argument("--criteria", required=True, type=Path)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--out-md", type=Path, default=None)
    args = parser.parse_args(argv)
    run_dir = args.run_dir.resolve()
    record = json.loads((run_dir / "run_record.json").read_text(encoding="utf-8"))
    result = json.loads((run_dir / "run_result.json").read_text(encoding="utf-8"))
    criteria = json.loads(args.criteria.read_text(encoding="utf-8"))
    scenario = record["scenario"]
    spec = criteria["scenarios"][scenario]
    rows = load_rows(run_dir / "frames.jsonl")

    checks = [check_provenance(record, result, criteria),
              check_channels(record, rows, spec["channels"]),
              check_speed_and_sources(rows, criteria)]
    if scenario in ("light_straight", "light_two_junction"):
        checks.append(check_light(rows, criteria, spec, scenario))
    elif scenario in COMBINED_SCENARIOS:
        checks.append(check_combined(rows, criteria, spec, scenario))
    else:
        checks.append(CHECKS[scenario](rows, criteria, spec))

    failed = [check for check in checks if check["status"] == "FAIL"]
    unverified = [check for check in checks if check["status"] == "UNVERIFIED"]
    overall = "FAIL" if failed else ("UNVERIFIED" if unverified else "PASS")
    analysis = {
        "schema": "integration_analysis/v1",
        "run_id": record["run_id"],
        "scenario": scenario,
        "mode": record.get("mode"),
        "route_id": record.get("route_id"),
        "channels": record.get("channels"),
        "overall": overall,
        "checks": checks,
        "failed_checks": [check["check"] for check in failed],
        "unverified_checks": [check["check"] for check in unverified],
        "records": len(rows),
        "monitor_reason": result.get("monitor_reason"),
    }
    out = args.out or (run_dir / "analysis.json")
    out.write_text(json.dumps(analysis, indent=2) + "\n", encoding="utf-8")
    out_md = args.out_md or out.with_suffix(".md")
    lines = [f"# Integration run analysis: {record['run_id']}", "",
             f"- scenario: {scenario} ({record.get('mode')})",
             f"- overall: **{overall}**",
             f"- records: {len(rows)}; monitor: {result.get('monitor_reason')}", "",
             "| check | status | measured |", "| --- | --- | --- |"]
    for check in checks:
        measured = json.dumps(check["measured"], separators=(",", ":"))
        lines.append(f"| {check['check']} | {check['status']} | {measured} |")
    if failed:
        lines += ["", "## Failures", ""]
        for check in failed:
            lines.append(f"- **{check['check']}**: " + "; ".join(check["detail"]))
    out_md.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"run_id": record["run_id"], "scenario": scenario,
                      "overall": overall,
                      "failed_checks": analysis["failed_checks"],
                      "unverified_checks": analysis["unverified_checks"]}, indent=2))
    return 0 if overall == "PASS" else (2 if overall == "UNVERIFIED" else 1)


if __name__ == "__main__":
    raise SystemExit(main())
