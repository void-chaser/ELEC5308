"""Analyse the frozen 11 x 2 main-destination matrix.

The report is derived only from the formal run records, raw frames and the
checked-in destination plan.  It verifies the candidate, criteria hash, source
purity, parking completion, light-condition pair, and the actually traversed
junction/connector coverage.  It never edits a run.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
CONTROLLER = ROOT / "examples/webots_demo/controllers/group2_demo"
if str(CONTROLLER) not in sys.path:
    sys.path.insert(0, str(CONTROLLER))

import destination_routes
import junction_plan
import route_trajectory_coverage
import vision_road_route

START_POSE = (-1.75, -300.0, math.pi / 2)
EXPECTED_CRITERIA = "vision_navigation_main11_formal.json"


def load_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def phase_signature(frames_path: Path, go_s: float) -> dict:
    rows = [json.loads(line) for line in frames_path.read_text(encoding="utf-8").splitlines()]
    at = min(rows, key=lambda row: abs(float(row["t"]) - go_s))
    integ = at.get("integration") or {}
    conditions = tuple(sorted(
        (str(item.get("state")),
         None if item.get("distance_m") is None
         else round(float(item.get("distance_m")) / 10.0) * 10)
        for item in (integ.get("traffic_conditions") or [])))
    red = integ.get("red_light") or {}
    holds = []
    open_hold = False
    for row in rows:
        active = (row.get("integration", {}).get("hold") or {}).get("traffic_light")
        if active and not open_hold:
            holds.append([float(row["t"]), float(row["t"]), row])
            open_hold = True
        elif active and open_hold:
            holds[-1][1] = float(row["t"])
        elif not active:
            open_hold = False
    first = holds[0] if holds else None
    return {
        "go_conditions": conditions,
        "go_red_latched": bool(red.get("latched")),
        "go_red_track_id": red.get("track_id"),
        "go_red_remaining_m": (None if red.get("remaining_m") is None
                               else round(float(red["remaining_m"]), 1)),
        "first_red_hold_t": None if first is None else round(first[0], 2),
        "first_red_hold_s": None if first is None else round(first[1] - first[0], 2),
        "red_hold_windows": len(holds),
    }


def _lane_records(graph, lane_ids) -> list[dict]:
    rows = []
    for lane_id in sorted(lane_ids):
        lane = graph["lanes"].get(lane_id)
        if lane is None:
            continue
        rows.append({
            "lane": lane_id,
            "road": lane["road_id"],
            "direction": lane["direction"],
            "index": lane["lane_index"],
            "count": vision_road_route.lane_count(graph, lane),
        })
    return rows


def coverage_for(router, graph, destination: str, frames_path: Path) -> dict:
    """Plan coverage and actual-trajectory coverage, reported separately.

    A lane is counted only from the recorded poses; a connector is counted only
    when the trajectory crossed its whole station window.  The logged connector
    id is kept alongside, never used as proof.
    """
    plan = router.plan(START_POSE, destination, 1)
    poses = []
    logged = set()
    last_state = None
    for line in frames_path.read_text(encoding="utf-8").splitlines():
        row = json.loads(line)
        state = (row.get("vision_navigation", {}) or {}).get("state")
        if state is not None:
            last_state = state
        connector = (row.get("vision_navigation", {}) or {}).get("connector_id")
        if connector:
            logged.add(connector)
        poses.append({"t": row.get("t"), "x": row["x"], "y": row["y"],
                      "heading_rad": row["heading_rad"]})
    planned_lanes = sorted({w["lane_id"] for w in plan.route["waypoints"]
                            if w.get("lane_id")})
    measured = route_trajectory_coverage.analyse(
        graph, plan.plan, poses, planned_lanes, logged)
    return {
        "destination": destination,
        "bay": None if plan.parking is None else plan.parking.destination_id,
        "bay_side": None if plan.parking is None
        else ("right" if plan.parking.side < 0 else "left"),
        "bay_heading_deg": None if plan.parking is None
        else round(math.degrees(plan.parking.bay_heading_rad), 1),
        "bay_center": None if plan.parking is None
        else [round(float(plan.parking.bay_center[0]), 3),
              round(float(plan.parking.bay_center[1]), 3)],
        "route_length_m": round(plan.plan.goal_station_m, 1),
        "estimated_travel_time_s": plan.route.get("estimated_travel_time_s"),
        "class": plan.classification,
        "segments": [
            {**segment, "frames": segment["samples"],
             "seen": segment["passed"]}
            for segment in measured["segments"]],
        "plan_segments": [
            {"junction": segment.junction_id, "connector": segment.connector_id,
             "action": segment.action, "entry": segment.entry_lane_id,
             "exit": segment.exit_lane_id}
            for segment in plan.plan.segments],
        "handover": measured["handover"],
        "lanes": _lane_records(graph, measured["driven_lanes"]),
        "plan_lanes": _lane_records(graph, measured["planned_lanes"]),
        "non_travel_planned_lanes": measured["non_travel_planned_lanes"],
        "ambiguous_frames": measured["ambiguous_frames"],
        "off_lane_frames": measured["off_lane_frames"],
        "off_lane_junction_frames": measured["off_lane_junction_frames"],
        "unverified_lanes": measured["unverified_lanes"],
        "planned_lane_count": measured["planned_lane_count"],
        "driven_lane_count": measured["driven_lane_count"],
        "all_planned_lanes_driven": measured["all_planned_lanes_driven"],
        "all_segments_seen": measured["all_segments_passed"],
        "all_segments_logged": measured["all_segments_logged"],
        "all_handovers_passed": measured["all_handovers_passed"],
        "parked": last_state == "PARKED",
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evidence", type=Path,
                        default=ROOT / "docs/issue49-evidence/20261105-parking")
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--out-md", type=Path, default=None)
    parser.add_argument("--candidate", default=None,
                        help="pinned candidate commit; default = the single commit "
                             "all 22 run records agree on")
    parser.add_argument("--exit-selection", action="store_true",
                        help="analyse the selected exit-selection graph (final candidate)")
    parser.add_argument("--run-prefix", default="main11-formal",
                        help="evidence directory prefix before -dNN-pY")
    args = parser.parse_args(argv)
    evidence = args.evidence.resolve()
    graph, source, sha = junction_plan.load_graph(
        exit_selection=args.exit_selection)
    router = destination_routes.DestinationRouter(
        graph, graph_source=source, graph_sha256=sha)
    runs = {}
    for index in range(1, 12):
        for tag, go in (("p1", 4.5), ("p2", 34.5)):
            run = f"{args.run_prefix}-d{index:02d}-{tag}"
            folder = evidence / run
            record = load_json(folder / "run_record.json")
            analysis = load_json(folder / "analysis.json")
            provenance = next((check for check in analysis["checks"]
                               if check["check"] == "provenance"), {})
            parking = next((check for check in analysis["checks"]
                            if check["check"] == "parking"), {})
            frames_path = folder / "frames.jsonl"
            result = load_json(folder / "run_result.json")
            runs[run] = {
                "status": analysis["overall"],
                "wall_duration_s": result.get("wall_duration_s"),
                "sim_last_s": result.get("t_last"),
                "candidate": record["candidate_commit"],
                "criteria": provenance.get("measured", {}).get("criteria_sha256"),
                "source_unchanged": provenance.get("measured", {}).get("source_unchanged"),
                "passed": result.get("passed"),
                "bootstrap": record.get("acceptance_bootstrap"),
                "destination": record["destination_id"],
                "phase_tag": tag,
                "phase": phase_signature(frames_path, go),
                "parking": parking.get("measured", {}),
                "coverage": coverage_for(router, graph, record["destination_id"],
                                         frames_path),
            }
    observed_candidates = sorted({record["candidate"] for record in runs.values()})
    candidate = args.candidate or (observed_candidates[0]
                                   if len(observed_candidates) == 1 else None)
    all_same_candidate = (len(observed_candidates) == 1
                          and (args.candidate is None
                               or observed_candidates[0] == args.candidate))
    matrix = []
    all_pairs_different = True
    def run_errors(run):
        center = run["coverage"]["bay_center"]
        bay_heading = run["coverage"]["bay_heading_deg"]
        if center is None or bay_heading is None:
            return None, None
        x = run["parking"].get("final_x")
        y = run["parking"].get("final_y")
        final_heading = run["parking"].get("final_heading_deg")
        if x is None or y is None or final_heading is None:
            return None, None
        heading = math.radians(final_heading)
        return (round(math.hypot(x - center[0], y - center[1]), 3),
                round(abs(math.degrees(math.atan2(
                    math.sin(heading - math.radians(bay_heading)),
                    math.cos(heading - math.radians(bay_heading))))), 2))

    for index in range(1, 12):
        d = f"d{index:02d}"
        a = runs[f"{args.run_prefix}-{d}-p1"]
        b = runs[f"{args.run_prefix}-{d}-p2"]
        different = a["phase"] != b["phase"]
        all_pairs_different = all_pairs_different and different
        matrix.append({
            "label": f"D{index}",
            "destination": a["destination"],
            "bay": a["coverage"]["bay"],
            "bay_side": a["coverage"]["bay_side"],
            "phase_a": a["parking"].get("final_state"),
            "phase_b": b["parking"].get("final_state"),
            "phase_a_phase": a["parking"].get("final_phase"),
            "phase_b_phase": b["parking"].get("final_phase"),
            "light_a": a["phase"],
            "light_b": b["phase"],
            "light_different": different,
            "final_x_a": a["parking"].get("final_x"),
            "final_y_a": a["parking"].get("final_y"),
            "final_heading_a": a["parking"].get("final_heading_deg"),
            "bay_center": a["coverage"]["bay_center"],
            "bay_heading": a["coverage"]["bay_heading_deg"],
            "position_error_a": run_errors(a)[0],
            "heading_error_a": run_errors(a)[1],
            "position_error_b": run_errors(b)[0],
            "heading_error_b": run_errors(b)[1],
            "route_length_m": a["coverage"]["route_length_m"],
            "estimated_travel_time_s": a["coverage"]["estimated_travel_time_s"],
            "route_class": a["coverage"]["class"],
            "sim_time_a_s": a["sim_last_s"],
            "sim_time_b_s": b["sim_last_s"],
            "planned_lanes_a": a["coverage"]["planned_lane_count"],
            "driven_lanes_a": a["coverage"]["driven_lane_count"],
            "all_planned_lanes_driven_a": a["coverage"]["all_planned_lanes_driven"],
            "all_segments_seen_a": a["coverage"]["all_segments_seen"],
            "all_handovers_passed_a": a["coverage"]["all_handovers_passed"],
        })
    all_parked = all(item["phase_a"] == "PARKED" and item["phase_b"] == "PARKED"
                     for item in matrix)
    junctions = {}
    turns = Counter()
    roads = set()
    lanes = set()
    directed = set()
    lane_counts = Counter()
    side_counts = Counter()
    all_segments = 0
    seen_segments = 0
    unique_segments = set()
    unique_bays = {}
    plan_segments = 0
    plan_failures = []
    handover_failures = []
    for run_id, record in runs.items():
        coverage = record["coverage"]
        for segment in coverage["segments"]:
            junctions.setdefault(segment["junction"], set()).add(segment["action"])
            turns[segment["action"]] += 1
            seen_segments += int(segment["seen"])
            unique_segments.add((segment["junction"], segment["connector"],
                                 segment["action"], segment["entry"], segment["exit"]))
        for _segment in coverage["plan_segments"]:
            all_segments += 1
            plan_segments += 1
        if not coverage["all_segments_seen"]:
            plan_failures.append(run_id)
        if not coverage["all_handovers_passed"]:
            handover_failures.append(run_id)
        unique_bays[coverage["bay"]] = coverage["bay_side"]
        for lane in coverage["lanes"]:
            roads.add(lane["road"])
            lanes.add(lane["lane"])
            directed.add((lane["road"], lane["direction"]))
            lane_counts[lane["count"]] += 1
        side_counts[coverage["bay_side"]] += 1
    report = {
        "schema": "issue49_main11_analysis/v1",
        "candidate": candidate,
        "candidate_commits_observed": observed_candidates,
        "criteria": EXPECTED_CRITERIA,
        "graph_sha256": sha,
        "runs": runs,
        "matrix": matrix,
        "all_22_parked": all_parked,
        "all_22_source_unchanged": all(
            run["source_unchanged"] for run in runs.values()),
        "all_22_passed": all(run["passed"] for run in runs.values()),
        "acceptance_bootstrap": sorted({
            json.dumps(run["bootstrap"], sort_keys=True) for run in runs.values()}),
        "all_22_same_candidate": all_same_candidate,
        "all_pairs_light_different": all_pairs_different,
        "all_22_planned_lanes_driven": all(
            run["coverage"]["all_planned_lanes_driven"] for run in runs.values()),
        "all_22_segments_traversed": not plan_failures,
        "all_22_handovers_passed": not handover_failures,
        "runs_with_incomplete_segment_passage": sorted(plan_failures),
        "runs_with_incomplete_handover": sorted(handover_failures),
        "coverage": {
            "junctions": {key: sorted(value) for key, value in sorted(junctions.items())},
            "turn_counts": dict(turns),
            "roads": sorted(roads),
            "directed_roads": sorted(directed),
            "lanes": sorted(lanes),
            "lane_count_distribution": {str(k): v for k, v in sorted(lane_counts.items())},
            "parking_side_counts": dict(side_counts),
            "segments": plan_segments,
            "segments_seen": seen_segments,
            "planned_lanes": sum(run["coverage"]["planned_lane_count"]
                                 for run in runs.values()),
            "driven_lanes": sum(run["coverage"]["driven_lane_count"]
                                for run in runs.values()),
            "ambiguous_frames": sum(run["coverage"]["ambiguous_frames"]
                                    for run in runs.values()),
            "off_lane_frames": sum(run["coverage"]["off_lane_frames"]
                                   for run in runs.values()),
            "off_lane_junction_frames": sum(
                run["coverage"]["off_lane_junction_frames"]
                for run in runs.values()),
            "unique_segments": len(unique_segments),
            "unique_parking_bays": len(unique_bays),
            "unique_parking_sides": {
                side: sum(1 for value in unique_bays.values() if value == side)
                for side in ("left", "right")},
            "graph_totals": {
                "roads": len(graph["roads"]),
                "directed_roads": sum(
                    len({lane["direction"] for lane in graph["lanes"].values()
                         if lane["road_id"] == road_id})
                    for road_id in graph["roads"]),
                "lanes": len(graph["lanes"]),
                "junctions": len(graph.get("junctions", {})),
            },
        },
    }
    out = args.out or (evidence / "main11_analysis.json")
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    md = [
        "# Fixed-start S -> 11 destinations: formal matrix",
        "",
        f"Candidate: {report['candidate']}",
        f"Criteria: {report['criteria']}",
        f"Graph sha256: {sha}",
        "",
        "| target | destination | bay | side | phase A | phase B | A GO red / first hold | B GO red / first hold | different |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for item in matrix:
        a, b = item["light_a"], item["light_b"]
        def go_text(sig):
            red = ("latched " + str(sig["go_red_remaining_m"]) + "m"
                   if sig["go_red_latched"] else "unlatched")
            hold = ("none" if sig["first_red_hold_t"] is None
                    else f"{sig['first_red_hold_t']}s/{sig['first_red_hold_s']}s")
            return f"{red} / {hold}"
        md.append(
            f"| {item['label']} | {item['destination']} | {item['bay']} | "
            f"{item['bay_side']} | {item['phase_a']} / {item['phase_a_phase']} | "
            f"{item['phase_b']} / {item['phase_b_phase']} | "
            f"{go_text(a)} | {go_text(b)} | {item['light_different']} |")
    md += [
        "",
        "| target | bay | position error A/B (m) | heading error A/B (deg) |",
        "| --- | --- | --- | --- |",
    ]
    for item in matrix:
        md.append(
            f"| {item['label']} | {item['bay']} | "
            f"{item['position_error_a']} / {item['position_error_b']} | "
            f"{item['heading_error_a']} / {item['heading_error_b']} |")
    md += [
        "",
        "| target | route m | est. s | sim A/B (s) | planned/driven lanes | segments passed | handover |",
        "| --- | --- | --- | --- | --- | --- | --- |",
    ]
    for item in matrix:
        md.append(
            f"| {item['label']} | {item['route_length_m']} | "
            f"{item['estimated_travel_time_s']} | "
            f"{item['sim_time_a_s']} / {item['sim_time_b_s']} | "
            f"{item['planned_lanes_a']} / {item['driven_lanes_a']} | "
            f"{item['all_segments_seen_a']} | {item['all_handovers_passed_a']} |")
    md += [
        "",
        "Lane and connector coverage above is measured from the recorded poses, not from the plan:",
        "a lane needs a real projected span of at least 10 m and 5 frames, and a connector needs",
        "one continuous trajectory pass through its whole station window.",
        "",
        f"All 22 PARKED: {all_parked}",
        f"All 22 source unchanged: {report['all_22_source_unchanged']}",
        f"All 22 same candidate: {report['all_22_same_candidate']}",
        f"All 11 light pairs differ: {all_pairs_different}",
        (f"Segments seen: {seen_segments}/{all_segments} "
         f"({report['coverage']['unique_segments']} unique across 11 routes)"),
        "",
        "## Junction coverage",
        "",
    ]
    for junction, actions in report["coverage"]["junctions"].items():
        md.append(f"- {junction}: {', '.join(actions)}")
    md += [
        "",
        f"Turns: {report['coverage']['turn_counts']}",
        (f"Directed roads: {len(report['coverage']['directed_roads'])}/"
         f"{report['coverage']['graph_totals']['directed_roads']}"),
        (f"Lanes: {len(report['coverage']['lanes'])}/"
         f"{report['coverage']['graph_totals']['lanes']}"),
        f"Lane-count distribution: {report['coverage']['lane_count_distribution']}",
        f"Parking side counts: {report['coverage']['parking_side_counts']}",
    ]
    (args.out_md or (evidence / "main11_analysis.md")).write_text(
        "\n".join(md) + "\n", encoding="utf-8")
    print(json.dumps({
        "out": str(out), "all_22_parked": all_parked,
        "all_pairs_light_different": all_pairs_different,
        "segments_seen": f"{seen_segments}/{all_segments}",
        "junctions": len(junctions),
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
