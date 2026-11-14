"""Create the Group 2 autonomy scorecard from labelled, independent evidence."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from group2_autonomy.scoring import (
    RUBRIC_VERSION,
    measurements_from_perception,
    measurements_from_runs,
    measurements_from_traces,
    measurements_from_waypoint_cases,
    score_measurements,
)


def read_json(path: Path):
    with path.open(encoding="utf-8") as file:
        return json.load(file)


def read_jsonl(path: Path) -> list[dict]:
    with path.open(encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def merge_unique(target: dict, values: dict) -> None:
    duplicates = set(target) & set(values)
    if duplicates:
        raise ValueError(f"Duplicate metric evidence: {', '.join(sorted(duplicates))}")
    target.update(values)


SAFETY_EVENT_FIELDS = ("pedestrian_collisions", "serious_collisions", "red_light_violations")


def safety_events_from_runs(runs: list[dict]) -> dict[str, int] | None:
    """Check each reported run count before counts can cancel in the total."""
    for run_number, run in enumerate(runs, start=1):
        if not isinstance(run, dict):
            raise TypeError(f"Run {run_number} must be a JSON object")
        for field in SAFETY_EVENT_FIELDS:
            if field not in run:
                continue
            value = run[field]
            if type(value) is not int:
                raise TypeError(f"Run {run_number} {field} must be a non-negative integer")
            if value < 0:
                raise ValueError(f"Run {run_number} {field} must be a non-negative integer")

    if all(all(field in run for field in SAFETY_EVENT_FIELDS) for run in runs):
        return {field: sum(run[field] for run in runs) for field in SAFETY_EVENT_FIELDS}
    return None


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--measurements", type=Path, help="Additional measured metrics JSON")
    parser.add_argument("--perception-report", type=Path, help="Labelled perception report.json")
    parser.add_argument("--runs", type=Path, help="Independent Webots truth, one run per JSONL line")
    parser.add_argument("--trace", type=Path, action="append",
                        help="Passive Webots trace JSONL; repeat for each episode")
    parser.add_argument("--waypoint-case", type=Path, action="append",
                        help="Frozen world-space checkpoint case; one per --trace, in the same order")
    parser.add_argument("--step-ms", type=float,
                        help="Actual Webots basic step duration, required with --trace")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    metrics: dict = {}
    safety_events = None
    if args.measurements:
        manual = read_json(args.measurements)
        if manual.get("rubric_version") != RUBRIC_VERSION:
            raise ValueError(f"Measurements must declare rubric_version={RUBRIC_VERSION}")
        merge_unique(metrics, manual.get("metrics", {}))
        safety_events = manual.get("safety_events")
    if args.perception_report:
        report = read_json(args.perception_report)
        merge_unique(metrics, measurements_from_perception(report, str(args.perception_report)))
    if args.runs:
        runs = read_jsonl(args.runs)
        if not runs:
            raise ValueError("Run truth file has no runs")
        run_safety_events = safety_events_from_runs(runs)
        merge_unique(metrics, measurements_from_runs(runs, str(args.runs)))
        if run_safety_events is not None:
            if safety_events is not None:
                raise ValueError("Safety events provided in both measurements and runs")
            safety_events = run_safety_events
    waypoint_details = None
    if args.waypoint_case and not args.trace:
        parser.error("--waypoint-case requires matching --trace inputs")
    if args.trace:
        if args.step_ms is None:
            parser.error("--step-ms is required when --trace is used")
        traces = [read_jsonl(path) for path in args.trace]
        merge_unique(metrics, measurements_from_traces(
            traces, ", ".join(str(path) for path in args.trace), step_ms=args.step_ms
        ))
        if args.waypoint_case:
            if len(args.waypoint_case) != len(traces):
                parser.error("Provide exactly one --waypoint-case per --trace")
            cases = [read_json(path) for path in args.waypoint_case]
            source = ", ".join(str(path) for path in
                               [*args.trace, *args.waypoint_case])
            waypoint_metrics, waypoint_details = measurements_from_waypoint_cases(
                traces, cases, source,
            )
            merge_unique(metrics, waypoint_metrics)

    card = score_measurements(metrics, safety_events=safety_events)
    if waypoint_details is not None:
        card["waypoint_cases"] = waypoint_details
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(card, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({key: card[key] for key in (
        "rubric_version", "verified_score", "verified_weight", "pending_weight",
        "final_score", "safety_gate", "passed"
    )}, ensure_ascii=False, indent=2))
    print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
