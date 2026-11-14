"""Summarise one city RTF A/B into runs.json and ab-summary.md.

Runs are grouped into cohorts by their directory prefix, because a cohort is a
set of runs taken under one host state and only runs inside a cohort may be
compared with each other. Within each cohort the arms are described with
median/mean/p10/p90/min/max, and every arm that has a BASE peer also gets a
median ratio.

Only runs whose run.json lists no problem are summarised, and every per-run
number is kept, including slow samples.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

COHORTS = (
    ("ab-", "A-protocol-contended"),
    ("abq-", "B-protocol-quiet"),
    ("abl-", "ablation-contended"),
    ("ablq-", "ablation-quiet"),
    ("amp-", "fp16-reference"),
    ("quiet-", "fp32-reference"),
    ("cbase-", "A-A-control"),
    ("gate-", "integrity-gate"),
    ("loop-", "closed-loop"),
)


def cohort_of(run_id: str) -> str:
    """Return the cohort a run belongs to, from its directory prefix."""
    for prefix, name in COHORTS:
        if run_id.startswith(prefix):
            return name
    return "other"


def nearest_rank(values: list[float], fraction: float) -> float:
    """Return a nearest-rank percentile of an already sorted sample."""
    if not values:
        return float("nan")
    rank = max(0, min(len(values) - 1, math.ceil(fraction * len(values)) - 1))
    return values[rank]


def describe(values: list[float]) -> dict:
    ordered = sorted(values)
    if not ordered:
        return {"n": 0}
    return {
        "n": len(ordered),
        "values": ordered,
        "mean": math.fsum(ordered) / len(ordered),
        "median": nearest_rank(ordered, 0.50),
        "p10": nearest_rank(ordered, 0.10),
        "p90": nearest_rank(ordered, 0.90),
        "min": ordered[0],
        "max": ordered[-1],
        "spread_over_median": ((ordered[-1] - ordered[0]) / nearest_rank(ordered, 0.50)
                                if nearest_rank(ordered, 0.50) else None),
    }


def load_runs(root: Path) -> list[dict]:
    runs = []
    for report_path in sorted(root.glob("runs/*/run.json")):
        report = json.loads(report_path.read_text(encoding="utf-8"))
        report["run_dir"] = report_path.parent.name
        runs.append(report)
    return runs


def build_summary(root: Path) -> dict:
    runs = load_runs(root)
    cohorts: dict[str, dict] = {}
    for run in runs:
        cohort = cohort_of(run["run_id"])
        entry = cohorts.setdefault(cohort, {"runs": [], "arms": {}})
        entry["runs"].append(run)
    for cohort, entry in cohorts.items():
        valid = [run for run in entry["runs"]
                 if not run.get("problems") and run.get("rtf")]
        arms: dict[str, dict] = {}
        for arm in sorted({run["arm"] for run in entry["runs"]}):
            selected = [run for run in valid if run["arm"] == arm]
            arms[arm] = {
                "runs": len([run for run in entry["runs"] if run["arm"] == arm]),
                "valid_runs": len(selected),
                "rtf": describe([float(run["rtf"]["rtf"]) for run in selected]),
                "chain": [
                    {
                        "run_id": run["run_id"],
                        "rtf": run["rtf"],
                        "gpu_median_mhz": (run.get("gpu_clock") or {}).get("median_mhz"),
                        "telemetry": {
                            key: run["telemetry"].get(key)
                            for key in ("mileage_m", "driving_moving_share",
                                        "hard_stop_samples", "max_speed_mps",
                                        "final_speed_mps", "final_target_speed_mps")
                        },
                    }
                    for run in selected
                ],
            }
        base_median = arms.get("BASE", {}).get("rtf", {}).get("median")
        for data in arms.values():
            median = data["rtf"].get("median")
            data["median_ratio_vs_base"] = (median / base_median
                                            if base_median and median else None)
        entry["arms"] = arms
        entry["problems"] = [
            {"run_id": run["run_id"], "arm": run["arm"], "problems": run["problems"]}
            for run in entry["runs"] if run.get("problems")
        ]
    order = sorted(runs, key=lambda item: item.get("started_at_unix") or 0.0)
    return {
        "schema": 2,
        "root": str(root),
        "cohorts": cohorts,
        "order": [{"run_id": run["run_id"], "arm": run["arm"],
                   "cohort": cohort_of(run["run_id"]),
                   "started_at_unix": run.get("started_at_unix")} for run in order],
    }


def _format(value, digits: int = 4) -> str:
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return "n/a"
    if isinstance(value, float):
        return f"{value:.{digits}f}"
    return str(value)


def render_markdown(summary: dict) -> str:
    lines = ["# City RTF A/B", ""]
    for cohort, entry in summary["cohorts"].items():
        lines.append(f"## {cohort}")
        lines.append("")
        lines.append("| arm | runs | valid | median RTF | ratio vs BASE | mean | p10 | p90 | min | max |")
        lines.append("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
        for arm, data in entry["arms"].items():
            rtf = data["rtf"]
            if not rtf.get("n"):
                lines.append(f"| {arm} | {data['runs']} | {data['valid_runs']} | no valid run | | | | | |")
                continue
            lines.append(
                f"| {arm} | {data['runs']} | {data['valid_runs']} | "
                f"{_format(rtf['median'])} | {_format(data['median_ratio_vs_base'])} | "
                f"{_format(rtf['mean'])} | {_format(rtf['p10'])} | "
                f"{_format(rtf['p90'])} | {_format(rtf['min'])} | {_format(rtf['max'])} |"
            )
        lines.append("")
        lines.append("| run | arm | interval RTF | sim span s | wall span s | mileage m | "
                     "moving share | hard stops | GPU MHz |")
        lines.append("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
        for arm, data in entry["arms"].items():
            for chain in data["chain"]:
                rtf = chain["rtf"]
                telemetry = chain["telemetry"]
                lines.append(
                    f"| {chain['run_id']} | {arm} | {_format(rtf['rtf'])} | "
                    f"{_format(rtf['sim_span_s'], 2)} | {_format(rtf['wall_span_s'], 2)} | "
                    f"{_format(telemetry['mileage_m'], 3)} | "
                    f"{_format(telemetry['driving_moving_share'], 3)} | "
                    f"{telemetry['hard_stop_samples']} | "
                    f"{_format(chain['gpu_median_mhz'], 0)} |"
                )
        if entry["problems"]:
            lines.append("")
            for item in entry["problems"]:
                lines.append(f"- invalid {item['run_id']} ({item['arm']}): "
                             + "; ".join(item["problems"]))
        lines.append("")
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--evidence", required=True)
    parser.add_argument("--json", default="runs.json")
    parser.add_argument("--markdown", default="ab-summary.md")
    args = parser.parse_args(argv)
    root = Path(args.evidence).resolve()
    if not root.is_dir():
        print("missing evidence directory: " + str(root), file=sys.stderr)
        return 2
    summary = build_summary(root)
    (root / args.json).write_text(json.dumps(summary, indent=2), encoding="utf-8")
    markdown = render_markdown(summary)
    (root / args.markdown).write_text(markdown, encoding="utf-8")
    print(markdown)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
