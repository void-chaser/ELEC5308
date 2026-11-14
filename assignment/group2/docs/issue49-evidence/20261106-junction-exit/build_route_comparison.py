#!/usr/bin/env python3
"""Compare the base and exit-selection routes for the fixed S -> D1..D11 set."""
from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
for _path in (ROOT / "examples/webots_demo/tools",
              ROOT / "examples/webots_demo/controllers/group2_demo"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import destination_routes
import junction_plan

START = (-1.75, -300.0, math.pi / 2)


def length(plan):
    ways = plan.route["waypoints"]
    return sum(math.hypot(a["x"] - b["x"], a["y"] - b["y"])
               for a, b in itertools.pairwise(ways))


def summary(plan):
    segments = plan.plan.segments
    counts = {}
    for segment in segments:
        counts[segment.junction_id] = counts.get(segment.junction_id, 0) + 1
    return {
        "length_m": round(length(plan), 1),
        "estimated_travel_time_s": plan.route.get("estimated_travel_time_s"),
        "junction_count": len(segments),
        "turns": {action: sum(1 for s in segments if s.action == action)
                  for action in ("straight", "left", "right")},
        "repeated_junctions": sorted(j for j, count in counts.items() if count > 1),
        "connectors": [
            {"junction": s.junction_id, "connector": s.connector_id,
             "action": s.action, "entry_lane": s.entry_lane_id,
             "exit_lane": s.exit_lane_id, "is_generated": ":X" in s.connector_id}
            for s in segments],
        "classification": plan.classification,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path,
                        default=ROOT / "docs/issue49-evidence/20261106-junction-exit/route_comparison.json")
    args = parser.parse_args(argv)
    base_graph, base_source, base_sha = junction_plan.load_graph()
    new_graph, new_source, new_sha = junction_plan.load_graph(exit_selection=True)
    base_router = destination_routes.DestinationRouter(
        base_graph, graph_source=base_source, graph_sha256=base_sha)
    new_router = destination_routes.DestinationRouter(
        new_graph, graph_source=new_source, graph_sha256=new_sha)
    rows = []
    for record in destination_routes.main_exits():
        before = base_router.plan(START, record["id"], 1)
        after = new_router.plan(START, record["id"], 1)
        rows.append({
            "destination_id": record["id"],
            "label": record["main_label"],
            "parking_space_id": record["parking_space_id"],
            "before": summary(before),
            "after": summary(after),
            "delta_length_m": round(summary(after)["length_m"] - summary(before)["length_m"], 1),
        })
    result = {
        "schema": "issue49_junction_exit_route_comparison/v1",
        "start_pose": list(START),
        "base_graph": {"path": base_source, "sha256": base_sha},
        "selected_graph": {"path": new_source, "sha256": new_sha},
        "destinations": rows,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    lines = [
        "# D1-D11 route comparison: base vs exit selection",
        "",
        f"- base graph: `{base_sha}`",
        f"- selected graph: `{new_sha}`",
        "",
        "| D | destination | before m | after m | delta m | before est s | after est s | J before -> after | turns after | repeated after | generated connector used |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for row in rows:
        before, after = row["before"], row["after"]
        generated = ", ".join(item["connector"] for item in after["connectors"]
                              if item["is_generated"]) or "none"
        turns = ", ".join(f"{key} {value}" for key, value in after["turns"].items() if value)
        repeated = ", ".join(after["repeated_junctions"]) or "none"
        index = row["label"].split()[0]
        lines.append(
            f"| {index} | {row['destination_id']} | {before['length_m']} | "
            f"{after['length_m']} | {row['delta_length_m']} | "
            f"{before['estimated_travel_time_s']} | {after['estimated_travel_time_s']} | "
            f"{before['junction_count']} -> {after['junction_count']} | {turns} | "
            f"{repeated} | {generated} |")
    args.out.with_suffix(".md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "destinations": len(rows)}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
