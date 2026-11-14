"""Summarise the normal-entry acceptance matrix into one JSON record."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
EVIDENCE = ROOT / "docs/issue49-evidence/20261105-vision-navigation/acceptance-final"
SCENARIOS = ("idle", "single_junction", "two_junctions", "phase_shift",
             "detour", "stop", "reject")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    runs = []
    overall = "PASS"
    for scenario in SCENARIOS:
        run_dir = EVIDENCE / scenario
        record = json.loads((run_dir / "run_record.json").read_text(encoding="utf-8"))
        result = json.loads((run_dir / "run_result.json").read_text(encoding="utf-8"))
        analysis = json.loads((run_dir / "analysis.json").read_text(encoding="utf-8"))
        if analysis["overall"] != "PASS":
            overall = "FAIL" if analysis["overall"] == "FAIL" else overall
        runs.append({
            "scenario": scenario,
            "run_id": record["run_id"],
            "status": analysis["overall"],
            "destination_id": record.get("destination_id"),
            "candidate_commit": record["candidate_commit"],
            "world_sha256": record["world"]["sha256"],
            "criteria_sha256": record["criteria"]["sha256"],
            "records": analysis["records"],
            "t_last": result.get("t_last"),
            "wall_duration_s": result.get("wall_duration_s"),
            "source_unchanged": result.get("source_unchanged"),
            "cpu_crash": result.get("controller_crash"),
            "checks": {check["check"]: check["status"] for check in analysis["checks"]},
            "measured": {check["check"]: check["measured"] for check in analysis["checks"]},
            "failed_checks": analysis["failed_checks"],
        })
    payload = {"overall": overall, "runs": runs}
    if args.out is not None:
        args.out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"overall": overall, "runs": len(runs)}))
    return 0 if overall == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
