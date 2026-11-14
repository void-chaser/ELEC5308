"""Independent issue-#24 offset and freshness analyzer for one Webots trace.

The projection, sign convention and heading extraction are implemented here
from the map JSON only. This module deliberately does not import
lane_change_observation or any src/ projection helper, so it can act as an
oracle for the controller's trace.

Checks 1-5 gate the run; check 6 (lane-tangent heading error) is reported only.
Historical traces written before the B3 fix have 0.0 on pre-projection denial
rows, so check 5 will fail them by design.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_GRAPH = ROOT / "examples" / "webots_demo" / "waypoints" / "group2_city_navigation_waypoints.json"
AUTHORIZED_RESULTS = {"accepted", "maintained"}
AUTHORIZED_REASONS = {"planner_accepted_exact_edge"}
MIN_GAP_M = 15.0
MAX_OFFSET_DIFF_M = 1e-6
MAX_STEP_INCREASE_M = 0.005
ARRIVAL_LIMIT_M = 0.35
START_WINDOW_M = (3.2, 3.8)


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def load_graph(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict) or "lanes" not in data or "waypoints" not in data:
        raise ValueError(f"{path} is not a waypoint graph")
    return data


def lane_geometry(graph, lane_id):
    lane = graph["lanes"].get(lane_id)
    if not isinstance(lane, dict):
        return None
    nodes = [graph["waypoints"][node_id] for node_id in lane["waypoint_ids"]]
    points = [(float(node["x"]), float(node["y"])) for node in nodes]
    stations = [float(node["road_s_m"]) for node in nodes]
    return points, stations


def project(points, stations, x, y):
    """Return (station, signed-left, tangent heading, distance) or None."""
    if len(points) < 2:
        return None
    best = None
    for index in range(len(points) - 1):
        ax, ay = points[index]
        bx, by = points[index + 1]
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            continue
        length = math.sqrt(length_sq)
        t = ((x - ax) * dx + (y - ay) * dy) / length_sq
        t = max(0.0, min(1.0, t))
        px, py = ax + t * dx, ay + t * dy
        delta_x, delta_y = x - px, y - py
        distance = math.hypot(delta_x, delta_y)
        signed_left = (dx * delta_y - dy * delta_x) / length
        station = stations[index] + t * (stations[index + 1] - stations[index])
        heading = math.atan2(dy, dx)
        candidate = (distance, station, signed_left, heading)
        if best is None or candidate[0] < best[0]:
            best = candidate
    if best is None:
        return None
    return best[1], best[2], best[3], best[0]


def resolve_trace(run_dir):
    run_dir = Path(run_dir)
    for candidate in (run_dir / "ego_trace.jsonl", run_dir / "webots" / "ego_trace.jsonl"):
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f"no ego_trace.jsonl under {run_dir}")


def load_rows(trace_path):
    rows = []
    with open(trace_path, encoding="utf-8") as handle:
        for line_number, line in enumerate(handle, 1):
            try:
                row = json.loads(line)
            except ValueError as error:
                raise ValueError(f"{trace_path}:{line_number}: {error}") from error
            if not isinstance(row, dict):
                raise TypeError(f"{trace_path}:{line_number}: not an object")
            rows.append(row)
    return rows


def _finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


def _raw_status_reason(row, prefix):
    """Return (ok, detail) for the raw status/gap/closing columns."""
    status = row.get(f"{prefix}_ttc_status")
    gap = row.get(f"{prefix}_gap_m")
    closing = row.get(f"{prefix}_closing_speed_mps")
    if status is None:
        return False, f"{prefix}_ttc_status missing"
    if status == "clear":
        return (gap is None and closing is None), "clear requires gap=None and closing=None"
    if status == "unknown":
        return gap is None, "unknown requires gap=None"
    if status == "finite":
        ok = _finite(gap) and _finite(closing) and float(closing) > 1e-9
        return ok, "finite requires numeric gap and positive numeric closing"
    if status == "no_closing":
        ok = _finite(gap) and _finite(closing) and float(closing) <= 1e-9
        return ok, "no_closing requires numeric gap and zero numeric closing"
    if status == "closing_speed_invalid":
        return _finite(gap), "closing_speed_invalid requires a numeric gap"
    return True, ""


def _authorized(row):
    return (row.get("final_gate_result") in AUTHORIZED_RESULTS
            or row.get("final_gate_reason") in AUTHORIZED_REASONS)


def check_offset_consistency(rows, graph):
    failures = []
    max_diff = 0.0
    checked = 0
    for index, row in enumerate(rows):
        offset = row.get("lateral_offset_m")
        if offset is None:
            continue
        checked += 1
        lane_id = row.get("to_lane_id")
        geometry = lane_geometry(graph, lane_id) if isinstance(lane_id, str) else None
        position = row.get("ego_position_xy_m")
        if geometry is None or not isinstance(position, (list, tuple)) or len(position) < 2:
            failures.append({"row": index, "time_s": row.get("simulation_time_s"),
                             "reason": "missing lane or pose"})
            continue
        projection = project(geometry[0], geometry[1], float(position[0]), float(position[1]))
        if projection is None:
            failures.append({"row": index, "time_s": row.get("simulation_time_s"),
                             "reason": "projection failed"})
            continue
        oracle = -projection[1]
        difference = abs(float(offset) - oracle)
        max_diff = max(max_diff, difference)
        if difference > MAX_OFFSET_DIFF_M:
            failures.append({"row": index, "time_s": row.get("simulation_time_s"),
                             "trace": float(offset), "oracle": oracle,
                             "difference_m": difference})
    return {
        "status": "PASS" if not failures else "FAIL",
        "rows": checked,
        "max_difference_m": max_diff,
        "failures": failures[:10],
        "failure_count": len(failures),
    }


def _segments(rows):
    segments = []
    current = []
    for row in rows:
        offset = row.get("lateral_offset_m")
        if row.get("planner_state") == "EXECUTING" and offset is not None:
            current.append(row)
        elif current:
            segments.append(current)
            current = []
    if current:
        segments.append(current)
    return segments


def check_convergence(rows):
    segments = [segment for segment in _segments(rows) if len(segment) >= 2]
    if not segments:
        return {"status": "NOT_APPLICABLE", "reason": "no EXECUTING offset segment",
                "segments": 0}
    segment = max(segments, key=len)
    offsets = [float(row["lateral_offset_m"]) for row in segment]
    side = segment[0].get("side")
    if side not in ("left", "right"):
        return {"status": "FAIL", "reason": "side missing", "segments": len(segments)}
    sign = 1.0 if side == "left" else -1.0
    start_ok = START_WINDOW_M[0] <= abs(offsets[0]) <= START_WINDOW_M[1]
    end_ok = abs(offsets[-1]) <= ARRIVAL_LIMIT_M
    crossing = next((i for i, value in enumerate(offsets) if sign * value <= 0.0), None)
    before = offsets if crossing is None else offsets[:crossing]
    sign_ok = all(sign * value >= -1e-9 for value in before)
    increases = []
    violations = []
    limit = len(offsets) - 1 if crossing is None else crossing
    for i in range(1, limit + 1):
        delta = abs(offsets[i]) - abs(offsets[i - 1])
        if delta > 0.0:
            increases.append(delta)
        if delta > MAX_STEP_INCREASE_M:
            violations.append({"index": i, "time_s": segment[i].get("simulation_time_s"),
                               "increase_m": delta})
    post_ok = True if crossing is None else all(
        abs(value) <= ARRIVAL_LIMIT_M for value in offsets[crossing:]
    )
    failures = []
    if not start_ok:
        failures.append(f"start |offset|={abs(offsets[0]):.3f} outside {START_WINDOW_M}")
    if not end_ok:
        failures.append(f"end |offset|={abs(offsets[-1]):.3f} > {ARRIVAL_LIMIT_M}")
    # A valid arrival may approach the centre from one side without crossing
    # it; the end |offset| <= 0.35 m check is the arrival criterion. Crossing
    # only tightens the sign/step checks for the remaining rows.
    if not sign_ok:
        failures.append("offset sign wrong before the zero crossing")
    if violations:
        failures.append(f"{len(violations)} step increases > {MAX_STEP_INCREASE_M} m")
    if not post_ok:
        failures.append(f"|offset| > {ARRIVAL_LIMIT_M} after the zero crossing")
    return {
        "status": "PASS" if not failures else "FAIL",
        "segments": len(segments),
        "rows": len(segment),
        "side": side,
        "start_offset_m": offsets[0],
        "end_offset_m": offsets[-1],
        "arrival_residual_m": offsets[-1],
        "max_abs_offset_m": max(abs(value) for value in offsets),
        "zero_crossing_index": crossing,
        "crossed_zero": crossing is not None,
        "increase_steps": len(increases),
        "max_single_step_increase_m": max(increases) if increases else 0.0,
        "step_violations": violations[:10],
        "failures": failures,
    }


def check_authorized_freshness(rows):
    failures = []
    authorized = 0
    for index, row in enumerate(rows):
        if not _authorized(row):
            continue
        authorized += 1
        reasons = []
        observation_age = row.get("observation_age_s")
        packet_age = row.get("packet_age_s")
        if not _finite(observation_age) or not (-0.02 <= float(observation_age) <= 0.15):
            reasons.append(f"observation_age_s={observation_age}")
        if not _finite(packet_age) or not (-0.02 <= float(packet_age) <= 0.15):
            reasons.append(f"packet_age_s={packet_age}")
        if row.get("coverage_valid") is not True:
            reasons.append(f"coverage_valid={row.get('coverage_valid')}")
        if row.get("lateral_offset_m") is None:
            reasons.append("lateral_offset_m null")
        if reasons:
            failures.append({"row": index, "time_s": row.get("simulation_time_s"),
                             "reasons": reasons})
    return {
        "status": "PASS" if not failures else "FAIL",
        "authorized_rows": authorized,
        "failure_count": len(failures),
        "failures": failures[:10],
    }


def check_authorized_clearance(rows):
    failures = []
    authorized = 0
    for index, row in enumerate(rows):
        if not _authorized(row):
            continue
        authorized += 1
        reasons = []
        for prefix in ("front", "rear"):
            ok, detail = _raw_status_reason(row, prefix)
            if not ok:
                reasons.append(f"{prefix}: {detail}")
                continue
            gap = row.get(f"{prefix}_gap_m")
            if _finite(gap) and float(gap) < MIN_GAP_M:
                reasons.append(f"{prefix}: gap {float(gap):.3f} < {MIN_GAP_M}")
        if reasons:
            failures.append({"row": index, "time_s": row.get("simulation_time_s"),
                             "reasons": reasons})
    return {
        "status": "PASS" if not failures else "FAIL",
        "authorized_rows": authorized,
        "failure_count": len(failures),
        "failures": failures[:10],
    }


def check_null_semantics(rows):
    failures = []
    finite_on_post_projection_denial = 0
    early_rows = 0
    for index, row in enumerate(rows):
        offset = row.get("lateral_offset_m")
        # observed_source_road_s_m is written only after the lane projection
        # succeeded. A truth-stale denial can therefore have a null observation
        # timestamp but a finite offset; that is post-projection evidence, not
        # the pre-projection default B3 removed.
        projection_ran = _finite(row.get("observed_source_road_s_m"))
        early = (not projection_ran
                 and (row.get("observation_constructed") is False
                      or row.get("observation_timestamp_s") is None))
        if early:
            early_rows += 1
            if offset is not None:
                failures.append({"row": index, "time_s": row.get("simulation_time_s"),
                                 "offset": offset,
                                 "reason": "pre-projection denial carries an offset"})
            continue
        if row.get("builder_denial_reason") is not None:
            if offset == 0.0:
                failures.append({"row": index, "time_s": row.get("simulation_time_s"),
                                 "offset": offset,
                                 "reason": "denied row carries 0.0"})
            elif offset is not None:
                finite_on_post_projection_denial += 1
    return {
        "status": "PASS" if not failures else "FAIL",
        "early_denial_rows": early_rows,
        "finite_on_post_projection_denial": finite_on_post_projection_denial,
        "failure_count": len(failures),
        "failures": failures[:10],
    }


def heading_error_metrics(rows, graph):
    maximum = 0.0
    count = 0
    for row in rows:
        if row.get("planner_state") != "EXECUTING":
            continue
        offset = row.get("lateral_offset_m")
        lane_id = row.get("to_lane_id")
        position = row.get("ego_position_xy_m")
        heading = row.get("ego_heading_rad")
        geometry = lane_geometry(graph, lane_id) if isinstance(lane_id, str) else None
        if offset is None or geometry is None or not _finite(heading):
            continue
        projection = project(geometry[0], geometry[1], float(position[0]), float(position[1]))
        if projection is None:
            continue
        error = abs(math.degrees(wrap_angle(float(heading) - projection[2])))
        maximum = max(maximum, error)
        count += 1
    return {"rows": count, "max_abs_deg": maximum}


def analyse(rows, graph, *, convergence_required=True):
    checks = {
        "offset_consistency": check_offset_consistency(rows, graph),
        "execution_convergence": check_convergence(rows),
        "authorized_freshness": check_authorized_freshness(rows),
        "authorized_clearance": check_authorized_clearance(rows),
        "null_semantics": check_null_semantics(rows),
    }
    if checks["execution_convergence"]["status"] == "NOT_APPLICABLE":
        convergence_ok = True
    elif convergence_required:
        convergence_ok = checks["execution_convergence"]["status"] == "PASS"
    else:
        convergence_ok = True
    required = [
        checks["offset_consistency"]["status"] == "PASS",
        convergence_ok,
        checks["authorized_freshness"]["status"] == "PASS",
        checks["authorized_clearance"]["status"] == "PASS",
        checks["null_semantics"]["status"] == "PASS",
    ]
    return {
        "artifact": "issue24_offset_trace_analysis",
        "checks": checks,
        "heading_error": heading_error_metrics(rows, graph),
        "convergence_required": convergence_required,
        "overall": "PASS" if all(required) else "FAIL",
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path, help="run directory containing ego_trace.jsonl")
    parser.add_argument("--graph", type=Path, default=DEFAULT_GRAPH,
                        help="waypoint graph used by the run (default: navigation graph)")
    parser.add_argument("--output", type=Path, default=None,
                        help="write the JSON result here (default: stdout only)")
    parser.add_argument("--convergence-mode", choices=("required", "report"), default="required",
                        help="'report' is for fault cases where convergence is not expected")
    args = parser.parse_args(argv)
    trace_path = resolve_trace(args.run_dir)
    rows = load_rows(trace_path)
    graph = load_graph(args.graph)
    result = analyse(rows, graph, convergence_required=args.convergence_mode == "required")
    result["trace"] = str(trace_path)
    result["graph"] = str(args.graph)
    if args.output is not None:
        args.output.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n",
                               encoding="utf-8")
    for name, check in result["checks"].items():
        print(f"{name}: {check['status']}")
    print(f"heading_error_max_deg: {result['heading_error']['max_abs_deg']:.4f}")
    print(f"overall: {result['overall']}")
    return 0 if result["overall"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
