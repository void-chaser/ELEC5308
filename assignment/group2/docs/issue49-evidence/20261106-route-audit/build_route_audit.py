#!/usr/bin/env python3
"""Render the 11-route baseline/optimised comparison from tracked evidence.

Inputs (all read-only):
  docs/issue49-evidence/20261106-route-audit/connection_audit.json  (current plan)
  git show <baseline>:examples/webots_demo/waypoints/vision_navigation_coverage.json

Output: route_audit.json and route_audit.md beside this script.
"""
from __future__ import annotations

import argparse
import json
import subprocess
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
COVERAGE = "examples/webots_demo/waypoints/vision_navigation_coverage.json"


def git_show(commit: str, path: str) -> dict:
    raw = subprocess.run(["git", "show", f"{commit}:{path}"], cwd=ROOT,
                         capture_output=True, check=True)
    return json.loads(raw.stdout.decode("utf-8"))


def route_stats(connectors: list[dict]) -> dict:
    junctions = [item["junction"] for item in connectors]
    counts = Counter(junctions)
    return {
        "junctions": len(junctions),
        "repeated_junctions": sorted(name for name, count in counts.items() if count > 1),
        "turns": dict(Counter(item["action"] for item in connectors)),
        "entries": [item["entry_lane"] for item in connectors],
        "exits": [item["exit_lane"] for item in connectors],
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline-commit", default="2fab1ac")
    parser.add_argument("--audit", type=Path, default=HERE / "connection_audit.json")
    args = parser.parse_args(argv)
    audit = json.loads(args.audit.read_text(encoding="utf-8"))
    baseline = git_show(args.baseline_commit, COVERAGE)
    before = baseline["profiles"]["vision_default"]["destinations"]
    rows = []
    for destination, route in audit["routes"].items():
        old = before.get(destination, {})
        old_route = old.get("route") or {}
        now = route_stats(route["connectors"])
        was = route_stats(old_route.get("connectors") or [])
        rows.append({
            "destination": destination,
            "bay": route["bay"],
            "approach_lane": route["approach_lane"],
            "before_length_m": old_route.get("route_length_m"),
            "now_length_m": route["route_length_m"],
            "delta_length_m": (None if old_route.get("route_length_m") is None
                               else round(route["route_length_m"]
                                          - old_route["route_length_m"], 1)),
            "before_estimated_s": old_route.get("estimated_travel_time_s"),
            "now_estimated_s": route["estimated_travel_time_s"],
            "junctions_before": was["junctions"],
            "junctions_now": now["junctions"],
            "turns_before": was["turns"],
            "turns_now": now["turns"],
            "repeated_junctions_before": was["repeated_junctions"],
            "repeated_junctions_now": now["repeated_junctions"],
            "route_changed": (now["entries"] != was["entries"]),
            "class": route["class"],
            "shortest_rejected_alternative": (
                route["rejected_shortcuts"][0] if route["rejected_shortcuts"] else None),
        })
    report = {"schema": "issue49_route_audit/v1",
              "baseline_commit": args.baseline_commit,
              "candidate_commit": audit["graph"],
              "graph_sha256": audit["graph"]["sha256"],
              "rows": rows}
    (HERE / "route_audit.json").write_text(json.dumps(report, indent=2) + "\n",
                                           encoding="utf-8")
    lines = ["# Eleven-route audit: baseline vs this round", "",
             f"Baseline commit: {args.baseline_commit}",
             f"Graph sha256: {audit['graph']['sha256']}", "",
             "| D | destination | bay | before m | now m | delta | before est s | now est s "
             "| junctions | turns now | repeated | changed |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for index, row in enumerate(rows, start=1):
        lines.append(
            f"| D{index} | {row['destination']} | {row['bay']} | "
            f"{row['before_length_m']} | {row['now_length_m']} | {row['delta_length_m']} | "
            f"{row['before_estimated_s']} | {row['now_estimated_s']} | "
            f"{row['junctions_now']} | {row['turns_now']} | "
            f"{', '.join(row['repeated_junctions_now']) or 'none'} | "
            f"{row['route_changed']} |")
    lines += ["", "## Why each long route is long", ""]
    for index, row in enumerate(rows, start=1):
        short = row["shortest_rejected_alternative"]
        if short is None:
            text = "no shorter connection candidate exists at all"
        else:
            text = (f"the shortest candidate {short['junction']} {short['maneuver']} "
                    f"{short['entry_lane']} -> {short['exit_lane']} would save "
                    f"{short['saving_m']} m and is rejected for "
                    f"{', '.join(short['reasons'])}")
        lines.append(f"- **D{index} {row['destination']}**: {text}.")
    (HERE / "route_audit.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"rows": len(rows), "changed": [
        row["destination"] for row in rows if row["route_changed"]]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
