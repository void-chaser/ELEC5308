"""Summarise the frozen item-5 acceptance matrix into markdown and JSON."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
EVIDENCE = ROOT / "docs/issue49-evidence/20261105-item5/acceptance"
SCENARIOS = (
    "obstacle_path", "obstacle_adjacent", "obstacle_connector", "obstacle_release",
    "light_straight", "light_two_junction", "combined_single", "combined_two_junction",
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    rows = []
    overall = "PASS"
    for scenario in SCENARIOS:
        run_dir = EVIDENCE / scenario
        record = json.loads((run_dir / "run_record.json").read_text(encoding="utf-8"))
        result = json.loads((run_dir / "run_result.json").read_text(encoding="utf-8"))
        analysis = json.loads((run_dir / "analysis.json").read_text(encoding="utf-8"))
        check = analysis["checks"][-1]
        status = analysis["overall"]
        if status != "PASS":
            overall = status if overall == "PASS" else overall
        rows.append({
            "scenario": scenario,
            "run_id": record["run_id"],
            "status": status,
            "candidate_commit": record["candidate_commit"],
            "world": record["world"]["path"],
            "world_sha256": record["world"]["sha256"],
            "criteria_sha256": record["criteria"]["sha256"],
            "traffic_schedule_sha256": (
                None if not record.get("traffic_schedule")
                else record["traffic_schedule"]["sha256"]),
            "channels": record["channels"],
            "route_id": record.get("route_id"),
            "records": analysis["records"],
            "t_last": result.get("t_last"),
            "wall_duration_s": result.get("wall_duration_s"),
            "source_unchanged": result.get("source_unchanged"),
            "measured": check["measured"],
            "failed_checks": analysis["failed_checks"],
        })
    payload = {"overall": overall, "runs": rows}
    if args.out is not None:
        args.out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"overall": overall, "runs": len(rows)}))
    return 0 if overall == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
