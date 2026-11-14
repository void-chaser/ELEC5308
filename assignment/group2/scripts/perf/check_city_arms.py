"""Rebuild the behaviour gate for a city evidence directory.

Every judgement is one explicit comparison: a named field from the run's own
run.json, the value that was read, the threshold it was compared against, and
the resulting boolean. Nothing is inferred and no check can pass while its value
fails.

Two speed fields exist and only one of them may be judged:

* `telemetry.speed_above_1mps_share` covers the whole recording, including the
  parked tail after the route is finished. A 70 s run that completes the 377 m
  route spends about 47 s driving and the rest parked, so this value is around
  0.66 for a perfectly healthy run. It is reported as a reference and is never
  used by a check.
* `telemetry.driving_moving_share` covers only the window between the first and
  the last sample above 1 m/s, which is the question the gate actually asks: was
  the car moving whenever it was supposed to be driving?

Run groups differ only in how far the car had to travel before the stop, so the
distance threshold is per group: the 25-30 s integrity gate runs get 50 m, the
70 s and 120 s runs get 300 m (the route is 377 m).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

#: A run is a short integrity gate when its directory carries this prefix; the
#: gate runs stop after 25-30 s of simulated time.
GATE_PREFIX = "gate-"

#: Distance the ego must actually cover. The gate runs are cut short by design.
MIN_MOVED_GATE_M = 50.0
MIN_MOVED_LONG_M = 300.0

#: Share of the driving window that must be above 1 m/s.
MIN_MOVING_SHARE_DRIVING = 0.80

#: "Stopped" and "not commanded to move" tolerances, in m/s.
STOPPED_SPEED_MPS = 0.05
STOPPED_TARGET_MPS = 0.01
#: A run that is still driving when its budget expires must actually be moving.
TRUNCATED_MOVING_SPEED_MPS = 0.5

HARD_STOP_LIMIT = 0

REFERENCE_NOTE = (
    "whole-recording share, including the parked tail after arrival; "
    "reference only, never judged"
)


def _number(value) -> float | None:
    """Return a finite float, or None when the value cannot be compared."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _truth(value) -> bool | None:
    return bool(value) if isinstance(value, bool) else None


def _comparison(actual, threshold, passed: bool, **extra) -> dict:
    record = {"actual": actual, "passed": bool(passed)}
    record.update(extra)
    record["threshold"] = threshold
    return record


def _group_of(run_id: str) -> str:
    return "gate" if run_id.startswith(GATE_PREFIX) else "long"


def _moved_threshold(group: str) -> float:
    return MIN_MOVED_GATE_M if group == "gate" else MIN_MOVED_LONG_M


def _end_state(report: dict, telemetry: dict) -> dict:
    """Decide how the run ended, with the reason recorded next to the verdict."""
    final_speed = _number(telemetry.get("final_speed_mps"))
    final_target = _number(telemetry.get("final_target_speed_mps"))
    killed = _truth(report.get("killed_after_target_sim_time"))
    if killed is None:
        phases = report.get("phases") or {}
        killed = phases.get("stopped_by") == "sim_time"
    arrived = (final_speed is not None and final_target is not None
               and final_speed <= STOPPED_SPEED_MPS
               and final_target <= STOPPED_TARGET_MPS)
    truncated = (bool(killed) and final_speed is not None and final_target is not None
                 and final_target > STOPPED_TARGET_MPS
                 and final_speed > TRUNCATED_MOVING_SPEED_MPS)
    if arrived:
        basis = "arrived"
    elif truncated:
        basis = "truncated_while_driving_by_design"
    else:
        basis = "stalled"
    return {
        "actual": {
            "final_speed_mps": final_speed,
            "final_target_speed_mps": final_target,
            "killed_after_target_sim_time": killed,
        },
        "basis": basis,
        "passed": basis != "stalled",
        "threshold": (
            f"speed <= {STOPPED_SPEED_MPS} m/s and target <= {STOPPED_TARGET_MPS} m/s, "
            f"or cut at the budget while still driving above "
            f"{TRUNCATED_MOVING_SPEED_MPS} m/s"
        ),
    }


def check_run(run_dir: Path) -> dict:
    """Return the full judgement of one run directory."""
    report = json.loads((run_dir / "run.json").read_text(encoding="utf-8"))
    run_id = str(report.get("run_id") or run_dir.name)
    telemetry = report.get("telemetry") or {}
    group = _group_of(run_id)

    route_accepted = _truth((report.get("phases") or {}).get("route_accepted"))
    moved_m = _number(telemetry.get("mileage_m"))
    share_driving = _number(telemetry.get("driving_moving_share"))
    hard_stops = _number(telemetry.get("hard_stop_samples"))
    killed = _truth(report.get("killed_after_target_sim_time"))
    if killed is None:
        killed = (report.get("phases") or {}).get("stopped_by") == "sim_time"

    moved_limit = _moved_threshold(group)
    checks = {
        "route_accepted": _comparison(
            route_accepted, True, route_accepted is True),
        "moved_m": _comparison(
            moved_m, moved_limit, moved_m is not None and moved_m >= moved_limit,
            group=group),
        "moving_share_driving": _comparison(
            share_driving, MIN_MOVING_SHARE_DRIVING,
            share_driving is not None and share_driving >= MIN_MOVING_SHARE_DRIVING),
        "end_state_ok": _end_state(report, telemetry),
        "no_hard_stops": _comparison(
            hard_stops, HARD_STOP_LIMIT,
            hard_stops is not None and hard_stops <= HARD_STOP_LIMIT),
        "clean_exit_to_target": _comparison(
            killed, True, killed is True),
    }
    failed = sorted(name for name, record in checks.items() if not record["passed"])
    route = None
    route_summary = run_dir / "route_summary.json"
    if route_summary.is_file():
        payload = json.loads(route_summary.read_text(encoding="utf-8"))
        route = {
            "start_id": payload.get("start_id"),
            "goal_id": payload.get("goal_id"),
            "destination_id": payload.get("destination_id"),
            "waypoint_count": payload.get("waypoint_count"),
            "lane_change_edges": payload.get("lane_change_edges"),
        }
    return {
        "run_id": run_id,
        "arm": report.get("arm"),
        "group": group,
        "verdict": "PASS" if not failed else "FAIL",
        "failed_checks": failed,
        "checks": checks,
        "reference": {
            "speed_above_1mps_share": _number(telemetry.get("speed_above_1mps_share")),
            "note": REFERENCE_NOTE,
        },
        "route": route,
        "rtf": ((report.get("rtf") or {}).get("rtf")),
    }


def build_report(evidence_root: Path) -> dict:
    """Check every run under <evidence_root>/runs and summarise the verdicts."""
    runs_root = evidence_root / "runs"
    run_dirs = sorted((path for path in runs_root.iterdir()
                       if path.is_dir() and (path / "run.json").is_file()),
                      key=lambda path: path.name)
    runs = [check_run(path) for path in run_dirs]
    failures = [run["run_id"] for run in runs if run["verdict"] != "PASS"]
    by_group: dict[str, dict] = {}
    for run in runs:
        bucket = by_group.setdefault(run["group"], {"total": 0, "passed": 0})
        bucket["total"] += 1
        bucket["passed"] += 0 if run["verdict"] != "PASS" else 1
    return {
        "schema": 1,
        "criteria": {
            "route_accepted": "run.json phases.route_accepted is true",
            "moved_m": {
                "gate_min_m": MIN_MOVED_GATE_M,
                "long_min_m": MIN_MOVED_LONG_M,
                "source": "telemetry.mileage_m",
            },
            "moving_share_driving": {
                "min": MIN_MOVING_SHARE_DRIVING,
                "source": "telemetry.driving_moving_share",
                "window": "first to last 1 Hz sample above 1 m/s",
            },
            "end_state_ok": (
                "stopped with a zero target, or cut at the budget while still driving"),
            "no_hard_stops": "telemetry.hard_stop_samples == 0",
            "clean_exit_to_target": "run.json killed_after_target_sim_time is true",
            "not_judged": {
                "telemetry.speed_above_1mps_share": REFERENCE_NOTE,
            },
        },
        "evidence_root": evidence_root.name,
        "runs": runs,
        "summary": {
            "total": len(runs),
            "passed": len(runs) - len(failures),
            "failed": len(failures),
            "failed_run_ids": failures,
            "by_group": by_group,
        },
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--evidence", required=True,
                        help="evidence root containing runs/<run>/run.json")
    parser.add_argument("--output", default=None,
                        help="defaults to <evidence>/all-run-checks.json")
    args = parser.parse_args(argv)
    root = Path(args.evidence).resolve()
    if not (root / "runs").is_dir():
        print("missing runs directory under " + str(root), file=sys.stderr)
        return 2
    report = build_report(root)
    destination = Path(args.output) if args.output else root / "all-run-checks.json"
    # newline="\n" keeps the output byte-identical to the committed evidence on
    # every platform; the default would translate to CRLF on Windows and make a
    # regeneration look like a change.
    destination.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n",
                           encoding="utf-8", newline="\n")
    print(json.dumps(report["summary"], indent=2, sort_keys=True))
    return 0 if report["summary"]["failed"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
