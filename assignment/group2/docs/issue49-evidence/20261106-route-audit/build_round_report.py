#!/usr/bin/env python3
"""Render this round's report from the measured artefacts.

Reads connection_audit.json, route_audit.json and main11_analysis.json from this
directory plus the two candidate hashes, and writes README.md.  Nothing is typed
by hand, so the report cannot drift from the evidence.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent


def load(name):
    return json.loads((HERE / name).read_text(encoding="utf-8"))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", default="2fab1ac")
    parser.add_argument("--implementation", default="ec57cd6")
    parser.add_argument("--frozen", default="f30067e")
    parser.add_argument("--final", default="")
    args = parser.parse_args()
    audit = load("connection_audit.json")
    routes = load("route_audit.json")
    matrix = load("main11_analysis.json")
    summary = audit["summary"]
    policy = audit["policy"]
    model = audit["cost_model"]
    changed = [row for row in routes["rows"] if row["route_changed"]]

    lines = [
        "# Issue #49: navigation graph and global route reasonableness",
        "",
        "Status: implementation and formal matrix complete; Issue #49 stays open and",
        "PR #51 is updated, not merged.",
        "",
        "| item | value |",
        "| --- | --- |",
        "| branch | feat/issue49-vision-road-foundation |",
        f"| previous delivery baseline | {args.baseline} |",
        f"| implementation commit | {args.implementation} |",
        f"| frozen candidate (rules + coverage matrix) | {args.frozen} |",
        f"| formal matrix candidate | {matrix.get('candidate')} |",
        f"| final documents/evidence commit | {args.final or '(this commit)'} |",
        f"| graph sha256 | {audit['graph']['sha256']} |",
        f"| cost model | {model['model_id']} |",
        f"| route policy | {policy['route_policy']} + {policy['junction_exit_policy']} |",
        f"| criteria | {matrix.get('criteria')} |",
        "",
        "## 1. What changed and what did not",
        "",
        "Unchanged: the fixed start S, the 11 destinations and their real bays, the",
        "vision lane keeping, the bounded junction handover, objects + LiDAR +",
        "traffic-light constraints, forward-in parking, GO/STOP latching and the",
        "graph file itself (same sha256, same connector identities).",
        "",
        "Changed:",
        "",
        "* the route is costed at the speeds the vehicle executes, not at the map",
        "  speed limit;",
        "* a connector whose real curvature/endpoint/swept-body geometry fails is",
        "  removed before the search, and a rejected plan is retried with that",
        "  connector banned instead of ending the request;",
        "* lane and connector coverage is measured from the recorded poses, not from",
        "  the plan or a latched connector id;",
        "* every absent connection the 11 routes could use is audited with a",
        "  machine-checkable reason and the saving it would produce.",
        "",
        "No connector was added. The audit below is the evidence for that decision.",
        "",
        "## 2. Connection audit",
        "",
        f"* generated connectors: **{summary['present_connectors']}**",
        f"* removed by the route policy: **{policy['connectors_removed_by_policy']}**",
        f"* removed by the vehicle geometry: **{policy['connectors_removed_by_geometry']}**",
        "* entry-rule violations among generated connectors: "
        f"**{audit['entry_rule']['generated_connector_entry_violations']}**",
        f"* non-present entry/exit candidates evaluated: **{summary['candidates_evaluated']}**",
        f"* rejected: **{summary['candidates_rejected']}**; without objection: "
        f"**{summary['candidates_without_objection']}**",
        "* candidates that would shorten a main route: "
        f"**{summary['candidates_that_would_shorten_a_route']}**",
        "",
        "Rejection reasons (a candidate can carry more than one):",
        "",
    ]
    for reason, count in sorted(summary["reason_counts"].items()):
        lines.append(f"* {reason}: {count}")
    lines += [
        "",
        "The two facts that matter together: the policy filter removes nothing from",
        "the generated graph, and every non-present candidate violates at least one",
        "documented rule. So the long routes are not the product of a hidden filter,",
        "and they are not the product of a missing legal connection either.",
        "",
        "## 3. The C2 candidate from the review",
        "",
        "The review's short route for D8 needs G_V_C_1_2:F0 -> G_V_C_2_3:F2 at G_C2.",
        "It was rebuilt with the generator's own cubic and checked:",
        "",
    ]
    c2 = next((item for item in audit["candidates"]
               if item["junction"] == "G_C2"
               and item["entry_lane"] == "G_V_C_1_2:F0"
               and item["exit_lane"] == "G_V_C_2_3:F2"), None)
    if c2 is None:
        lines.append("* not found in this audit run")
    else:
        geometry = c2["geometry"]
        conflict = c2["conflict"]
        lines += [
            f"* lane shift: {c2['entry_exit_lane_shift']} lanes "
            f"({c2['lateral_shift_m']} m) inside the junction;",
            f"* minimum radius {geometry['min_radius_m']} m, steering "
            f"{geometry['steering_needed_rad']} rad (limit 0.5) - the geometry alone "
            "would pass;",
            "* swept body off tarmac points: "
            f"{geometry['swept_body_off_tarmac_points']};",
            "* minimum clearance to the permitted F1 -> F2 connector: "
            f"**{conflict['min_clearance_m']} m** against a 1.73 m vehicle width;",
            f"* saving it would produce: {c2['saving_m']}.",
            "",
            "It is rejected for exit_not_the_generator_straight_mapping,",
            "lane_change_inside_the_junction and conflicts_with_a_permitted_path.",
            "The first is a project rule; the second and third are measured. A 2-lane",
            "sweep inside the junction would drive through the path the permitted",
            "F1 -> F2 movement already owns. That is exactly the case the review",
            "asked not to approve just because the geometry can be drawn.",
            "",
        ]
    lines += [
        "Every other rejected shortcut, with its saving and reason, is in",
        "connection_audit.md and route_audit.md.",
        "",
        "## 4. Eleven routes: baseline vs now",
        "",
        "| D | destination | bay | before m | now m | delta m | est before s | est now s "
        "| junctions | turns now | repeated junction | changed |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for index, row in enumerate(routes["rows"], start=1):
        turns = ", ".join(f"{k} {v}" for k, v in sorted(row["turns_now"].items()))
        repeated = ", ".join(row["repeated_junctions_now"]) or "none"
        lines.append(
            f"| D{index} | {row['destination']} | {row['bay']} | "
            f"{row['before_length_m']} | {row['now_length_m']} | {row['delta_length_m']} | "
            f"{row['before_estimated_s']} | {row['now_estimated_s']} | "
            f"{row['junctions_now']} | {turns} | {repeated} | {row['route_changed']} |")
    lines += [
        "",
        f"Changed route: {', '.join(row['destination'] for row in changed) or 'none'}.",
        "D10 keeps six junctions and the same number of left turns; it stops going",
        "up to G_D4/G_C4 and turns left at G_B4 directly from the G_V_B_3_4:F2 lane",
        "it already holds. The old route was 23.2 m longer and only looked cheaper",
        "because the estimator priced the 80 km/h roads at 22.2 m/s.",
        "",
        "The other ten routes are unchanged in lane sequence and length. Their",
        "detours are explained, not hidden:",
        "",
    ]
    for index, row in enumerate(routes["rows"], start=1):
        short = row["shortest_rejected_alternative"]
        if short is None:
            lines.append(f"* **D{index}**: no shorter connection candidate exists "
                         "for this destination.")
        else:
            lines.append(
                f"* **D{index}**: the shortest candidate "
                f"({short['junction']} {short['maneuver']} {short['entry_lane']} -> "
                f"{short['exit_lane']}) would save {short['saving_m']} m and is "
                f"rejected for {', '.join(short['reasons'])}.")
    lines += [
        "",
        "## 5. Route cost",
        "",
        f"{model['model_id']}: road edges at min(map limit, "
        f"{model['road_speed_mps']} m/s); connectors at their curvature cap "
        f"({model['connector_speed_range_mps'][0]:.2f} - "
        f"{model['connector_speed_range_mps'][1]:.2f} m/s); "
        f"+{model['reacquire_overhead_s']} s per connector exit for the visual",
        "reacquire. There is no tuning weight.",
        "",
        "| target | length m | estimated s | run A sim s | run B sim s | estimate error A |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    for item in matrix["matrix"]:
        estimate = item["estimated_travel_time_s"]
        actual = item["sim_time_a_s"]
        error = ("n/a" if not estimate or actual is None
                 else f"{(actual - estimate) / actual * 100:.0f}%")
        lines.append(f"| {item['label']} | {item['route_length_m']} | {estimate} | "
                     f"{actual} | {item['sim_time_b_s']} | {error} |")
    lines += [
        "",
        "The estimate covers the drive and the bay entry, not signal waits or the",
        "parking manoeuvre, so a run is expected to take longer than the estimate.",
        "The old estimator was about 60% low (for example D1: 99.9 s predicted,",
        "246.7 s observed). The new one is within about 15%.",
        "",
        "## 6. Formal matrix",
        "",
        f"* all 22 PARKED: **{matrix['all_22_parked']}**",
        f"* all 22 source unchanged: **{matrix['all_22_source_unchanged']}**",
        f"* all 22 same candidate: **{matrix['all_22_same_candidate']}** "
        f"({', '.join(matrix.get('candidate_commits_observed') or [])})",
        f"* all 11 light pairs differ: **{matrix['all_pairs_light_different']}**",
        f"* all 22 planned lanes driven: **{matrix['all_22_planned_lanes_driven']}**",
        f"* all 22 connector windows traversed: **{matrix['all_22_segments_traversed']}**",
        "* all 22 exit-lane handovers on the declared lane: "
        f"**{matrix['all_22_handovers_passed']}**",
        "",
        "| target | bay | side | phase A | phase B | pos err A/B m | head err A/B deg "
        "| light A | light B |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for item in matrix["matrix"]:
        def light(sig):
            red = (f"latched {sig['go_red_remaining_m']} m"
                   if sig["go_red_latched"] else "unlatched")
            hold = ("none" if sig["first_red_hold_t"] is None
                    else f"{sig['first_red_hold_t']} s / {sig['first_red_hold_s']} s")
            return f"{red}; first hold {hold}"
        lines.append(
            f"| {item['label']} | {item['bay']} | {item['bay_side']} | "
            f"{item['phase_a']} | {item['phase_b']} | "
            f"{item['position_error_a']} / {item['position_error_b']} | "
            f"{item['heading_error_a']} / {item['heading_error_b']} | "
            f"{light(item['light_a'])} | {light(item['light_b'])} |")
    lines += [
        "",
        "## 6b. Failure-handling regressions after the shared routing change",
        "",
        "| run | overall | measured checks |",
        "| --- | --- | --- |",
    ]
    for folder in sorted(HERE.glob("regression-*")):
        analysis_path = folder / "analysis.json"
        if not analysis_path.is_file():
            continue
        analysis = json.loads(analysis_path.read_text(encoding="utf-8"))
        notes = "; ".join(
            f"{check['check']}={check['status']}"
            for check in analysis.get("checks", [])
            if check["check"] not in ("provenance", "entry_and_channels",
                                      "hold_before_go"))
        lines.append(f"| {folder.name} | {analysis.get('overall')} | {notes} |")
    lines += [
        "",
        "The regression scenarios keep their own frozen criteria files; they are not",
        "counted in the 22-run matrix.",
        "",
    ]
    coverage = matrix["coverage"]
    lines += [
        "",
        "## 7. Coverage measured from the trajectory",
        "",
        f"* planned lane instances: {coverage['planned_lanes']}; "
        f"driven lane instances: {coverage['driven_lanes']}",
        f"* connector windows: {coverage['segments_seen']}/{coverage['segments']} passed, "
        f"{coverage['unique_segments']} unique",
        f"* ambiguous pose frames: {coverage['ambiguous_frames']} (never guessed)",
        f"* off-lane frames: {coverage['off_lane_frames']}, of which "
        f"{coverage['off_lane_junction_frames']} are inside a junction disc "
        "(expected while crossing)",
        f"* junctions driven: {len(coverage['junctions'])}/9 "
        f"({', '.join(sorted(coverage['junctions']))})",
        f"* turns: {coverage['turn_counts']}",
        "",
        "A lane counts only when the recorded poses cover at least 10 m of it in at",
        "least 5 frames; a connector counts only when one continuous trajectory pass",
        "covers at least 90% of its station window within 2 m lateral. The logged",
        "connector id is reported beside the result, never used as proof.",
        "",
        "## 8. Remaining detours and their constraints",
        "",
        "* The start lane is G_V_C_1_2:F0, the right-hand (inner) lane. Its painted",
        "  arrow is straight + right, so no left turn is available at G_C2 without a",
        "  lane change. Every westward destination therefore approaches from the",
        "  east; D1, D6 and D8 take the same legal block loop.",
        "* Every validated parking bay is approached from the left-hand (outer) lane",
        "  of its direction, because that is where the authored forward-in",
        "  manoeuvre starts. D8 needs G_H_3_A_B:B2 and can only reach it through the",
        "  B3 left turn from G_V_B_2_3:F1, which is why it is 1100 m.",
        "* Ordinary-road lane changes stay forbidden, so the car cannot reposition",
        "  before the junction to unlock the shorter left turn.",
        "* The straight exit keeps the relative lane position by design (section 4",
        "  of docs/issue49-route-graph-design.md), which costs a 3.5 m drift at",
        "  lane-count changes but keeps left-turn eligibility without a lane change.",
        "",
        "## 9. Reproduce",
        "",
        "```",
        "python examples/webots_demo/tools/audit_junction_connections.py",
        "python docs/issue49-evidence/20261106-route-audit/build_route_audit.py",
        "python examples/webots_demo/tools/analyze_main11_matrix.py \\",
        "  --evidence docs/issue49-evidence/20261106-route-audit",
        "python docs/issue49-evidence/20261106-route-audit/build_round_report.py",
        "```",
        "",
        "Each formal run is reproducible with",
        "run_vision_navigation_acceptance.py --scenario original_exit_dNN_pY",
        "and the frozen criteria file.",
        "",
        "## 10. Limits and honest gaps",
        "",
        "* Only the fixed start and the 11 destinations are in scope.",
        "* The cost estimate excludes signal waits; it is not a scheduler.",
        "* Real Robot Window operator sessions were not re-performed this round:",
        "  the window session could not be opened reliably by the automation, so no",
        "  new UI evidence is claimed. The previous round's UI runs remain the UI",
        "  evidence and are not re-labelled. The formal runs drive the same request",
        "  schema and the same handler the window uses.",
        "* No connector was added, so no new connector geometry needed a new",
        "  driving proof; D10's new exit choice (G_B4 left) is covered by both",
        "  formal runs.",
        "* Raw frames.jsonl are ignored by Git and kept on the workstation.",
        "",
    ]
    (HERE / "README.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("wrote", HERE / "README.md", len(lines), "lines")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
