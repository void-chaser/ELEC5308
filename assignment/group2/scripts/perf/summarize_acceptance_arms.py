"""Compare the two issue-21 acceptance arms field by field.

Each arm is one bounded normal_F_left run (LANE_CHANGE_TEST_MODE=1). The
comparison is built from the run's own artefacts, not from a summary written by
hand:

* publisher behaviour  <- <run>/webots/publisher_packets.jsonl
* packet age          <- <run>/webots/ego_trace.jsonl (packet_age_s)
* lane-change timeline <- <run>/webots/ego_trace.jsonl (final_gate_result,
                         execution_start_source_road_s_m, completion_feedback)
* verdicts             <- <run>/adapter_report.json and <run>/issue21_analysis/summary.json
* oracle values        <- <run>/webots/acceptance_summary.json (cross-check only)

The acceptance summary's own oracles are reported next to the recomputed values
so a reader can see they agree; the judgement always uses the recomputed ones.
"""

from __future__ import annotations

import argparse
import gzip
import itertools
import json
import math
import statistics
import sys
from pathlib import Path

#: The truth publisher wakes once per 10 ms physics step in test mode.
EXPECTED_PUBLISH_HZ = 100.0
PUBLISH_HZ_TOLERANCE = 0.5

#: Contract: a consumed snapshot may not be older than this.
MAX_PACKET_AGE_S = 0.15

#: One control step at the city's 10 ms basic time step.
CONTROL_STEP_S = 0.01
STEP_TOLERANCE_S = CONTROL_STEP_S + 1e-3


def _percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    rank = max(0, min(len(ordered) - 1, math.ceil(fraction * len(ordered)) - 1))
    return ordered[rank]


def _evidence_file(path: Path) -> Path | None:
    """Return the readable file, accepting the gzipped evidence copy."""
    if path.is_file():
        return path
    gzipped = path.with_suffix(path.suffix + ".gz")
    return gzipped if gzipped.is_file() else None


def _load_json(path: Path) -> dict | None:
    if not path.is_file():
        return None
    return json.loads(path.read_text(encoding="utf-8"))


def _jsonl(path: Path) -> list[dict]:
    """Read a JSONL file, transparently accepting the gzipped evidence copy."""
    source = path if path.is_file() else path.with_suffix(path.suffix + ".gz")
    rows = []
    if not source.is_file():
        return rows
    opener = gzip.open if source.suffix == ".gz" else open
    with opener(source, "rt", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue
    return rows


def publisher_stats(path: Path) -> dict:
    """Return the publisher's observed rate, sequence health and duplicates."""
    rows = _jsonl(path)
    if not rows:
        return {"available": False}
    times = [float(row["simulation_time_s"]) for row in rows]
    sequences = [int(row["payload"]["sequence"]) for row in rows]
    span = times[-1] - times[0]
    return {
        "available": True,
        "packets": len(rows),
        "span_s": span,
        "observed_hz": (len(rows) - 1) / span if span > 0 else None,
        "sequence_first": sequences[0],
        "sequence_last": sequences[-1],
        "sequence_contiguous": all(b == a + 1 for a, b in itertools.pairwise(sequences)),
        "duplicate_sequences": len(sequences) - len(set(sequences)),
        "duplicate_timestamps": len(times) - len(set(times)),
        "coverage_valid_packets": sum(1 for row in rows
                                      if row["payload"].get("coverage_valid") is True),
        "source": str(path),
    }


def trace_stats(path: Path) -> dict:
    """Return the receiver-side packet age and the lane-change timeline."""
    rows = _jsonl(path)
    if not rows:
        return {"available": False}
    ages = [float(row["packet_age_s"]) for row in rows
            if isinstance(row.get("packet_age_s"), (int, float))]
    accepted = next((row for row in rows if row.get("final_gate_result") == "accepted"), None)
    completed = next((row for row in rows if row.get("completion_feedback") is not None), None)
    execution = next((row for row in rows
                      if row.get("execution_start_source_road_s_m") is not None), None)

    transitions = []
    for row in rows:
        key = (row.get("final_gate_result"), row.get("final_gate_reason"))
        if not transitions or transitions[-1]["result"] != key[0] or transitions[-1]["reason"] != key[1]:
            transitions.append({"result": key[0], "reason": key[1],
                                "first_time_s": row["simulation_time_s"], "rows": 0})
        transitions[-1]["rows"] += 1
        transitions[-1]["last_time_s"] = row["simulation_time_s"]

    moved = 0.0
    positions = [row.get("ego_position_xy_m") for row in rows]
    for previous, current in itertools.pairwise(positions):
        if (isinstance(previous, list) and isinstance(current, list)
                and len(previous) >= 2 and len(current) >= 2):
            moved += math.hypot(current[0] - previous[0], current[1] - previous[1])
    speeds = [float(row["ego_speed_mps"]) for row in rows
              if isinstance(row.get("ego_speed_mps"), (int, float))]
    return {
        "available": True,
        "rows": len(rows),
        "sim_span_s": [rows[0]["simulation_time_s"], rows[-1]["simulation_time_s"]],
        "packet_age_samples": len(ages),
        "packet_age_min_s": min(ages) if ages else None,
        "packet_age_median_s": statistics.median(ages) if ages else None,
        "packet_age_p95_s": _percentile(ages, 0.95),
        "packet_age_max_s": max(ages) if ages else None,
        "accepted_time_s": accepted["simulation_time_s"] if accepted else None,
        "accepted_reason": accepted.get("final_gate_reason") if accepted else None,
        "execution_start_time_s": execution["simulation_time_s"] if execution else None,
        "completion_time_s": completed["simulation_time_s"] if completed else None,
        "completed_edge_key": (completed["completion_feedback"] or {}).get("edge_key")
        if completed else None,
        "gate_transitions": transitions,
        "moved_m": moved,
        "ego_speed_max_mps": max(speeds) if speeds else None,
        "source": str(path),
    }


def arm_stats(run_dir: Path) -> dict:
    """Return everything the comparison needs for one arm."""
    webots = run_dir / "webots"
    adapter = _load_json(run_dir / "adapter_report.json")
    acceptance = _load_json(webots / "acceptance_summary.json")
    analysis = _load_json(run_dir / "issue21_analysis" / "summary.json")
    assertions = {}
    if adapter:
        for item in adapter.get("assertion_mapping", []):
            assertions[item.get("assertion")] = item.get("status")
    return {
        "run_dir": str(run_dir),
        "adapter_status": (adapter or {}).get("status"),
        "final_analysis_status": (adapter or {}).get("final_analysis_status")
        or ((adapter or {}).get("final_analysis") or {}).get("status"),
        "assertions": assertions,
        "analysis_status": (analysis or {}).get("status"),
        "analysis_assertions": {
            item.get("assertion"): item.get("status")
            for item in (analysis or {}).get("scenario_assertions", [])
            if isinstance(item, dict)
        },
        "publisher": publisher_stats(webots / "publisher_packets.jsonl"),
        "trace": trace_stats(webots / "ego_trace.jsonl"),
        "oracles": {
            "publisher_packet_oracle": (acceptance or {}).get("publisher_packet_oracle"),
            "receiver_publisher_correlation": (
                acceptance or {}).get("receiver_publisher_correlation"),
            "lane_change_completion_oracle": (
                acceptance or {}).get("lane_change_completion_oracle"),
        },
    }


def _delta(left, right) -> float | None:
    if isinstance(left, (int, float)) and isinstance(right, (int, float)):
        return abs(float(left) - float(right))
    return None


def compare(base: dict, opt: dict) -> dict:
    """Return per-field agreement between the two arms and the verdict."""
    base_pub, opt_pub = base["publisher"], opt["publisher"]
    base_trace, opt_trace = base["trace"], opt["trace"]
    checks = {}

    def record(name: str, passed: bool, detail: dict) -> None:
        checks[name] = {"passed": bool(passed), **detail}

    record("publisher_rate_is_100_hz",
           base_pub.get("observed_hz") is not None
           and opt_pub.get("observed_hz") is not None
           and abs(base_pub["observed_hz"] - EXPECTED_PUBLISH_HZ) <= PUBLISH_HZ_TOLERANCE
           and abs(opt_pub["observed_hz"] - EXPECTED_PUBLISH_HZ) <= PUBLISH_HZ_TOLERANCE,
           {"base_hz": base_pub.get("observed_hz"), "opt_hz": opt_pub.get("observed_hz"),
            "expected_hz": EXPECTED_PUBLISH_HZ, "tolerance_hz": PUBLISH_HZ_TOLERANCE})
    record("sequence_contiguous",
           base_pub.get("sequence_contiguous") is True
           and opt_pub.get("sequence_contiguous") is True,
           {"base": base_pub.get("sequence_contiguous"),
            "opt": opt_pub.get("sequence_contiguous")})
    record("no_duplicate_timestamps",
           base_pub.get("duplicate_timestamps") == 0
           and opt_pub.get("duplicate_timestamps") == 0,
           {"base": base_pub.get("duplicate_timestamps"),
            "opt": opt_pub.get("duplicate_timestamps")})
    record("no_duplicate_sequences",
           base_pub.get("duplicate_sequences") == 0
           and opt_pub.get("duplicate_sequences") == 0,
           {"base": base_pub.get("duplicate_sequences"),
            "opt": opt_pub.get("duplicate_sequences")})
    record("packet_age_within_contract",
           base_trace.get("packet_age_max_s") is not None
           and opt_trace.get("packet_age_max_s") is not None
           and base_trace["packet_age_max_s"] <= MAX_PACKET_AGE_S
           and opt_trace["packet_age_max_s"] <= MAX_PACKET_AGE_S,
           {"base_max_s": base_trace.get("packet_age_max_s"),
            "opt_max_s": opt_trace.get("packet_age_max_s"),
            "limit_s": MAX_PACKET_AGE_S})

    accepted_delta = _delta(base_trace.get("accepted_time_s"), opt_trace.get("accepted_time_s"))
    completed_delta = _delta(base_trace.get("completion_time_s"), opt_trace.get("completion_time_s"))
    record("lane_change_accepted_within_one_step",
           accepted_delta is not None and accepted_delta <= STEP_TOLERANCE_S,
           {"base_s": base_trace.get("accepted_time_s"),
            "opt_s": opt_trace.get("accepted_time_s"),
            "delta_s": accepted_delta, "tolerance_s": STEP_TOLERANCE_S})
    record("lane_change_completed_within_one_step",
           completed_delta is not None and completed_delta <= STEP_TOLERANCE_S,
           {"base_s": base_trace.get("completion_time_s"),
            "opt_s": opt_trace.get("completion_time_s"),
            "delta_s": completed_delta, "tolerance_s": STEP_TOLERANCE_S})
    record("same_accepted_reason",
           base_trace.get("accepted_reason") == opt_trace.get("accepted_reason"),
           {"base": base_trace.get("accepted_reason"),
            "opt": opt_trace.get("accepted_reason")})

    def transitions(arm: dict) -> list[tuple]:
        return [(item["result"], item["reason"]) for item in arm["trace"].get("gate_transitions", [])]

    record("same_gate_conclusion",
           transitions(base) == transitions(opt),
           {"base": transitions(base), "opt": transitions(opt)})
    record("same_final_assertions",
           base["assertions"] == opt["assertions"] and bool(base["assertions"]),
           {"base": base["assertions"], "opt": opt["assertions"]})
    record("both_arms_passed",
           base["adapter_status"] == "FINAL_PASS" and opt["adapter_status"] == "FINAL_PASS",
           {"base": base["adapter_status"], "opt": opt["adapter_status"]})

    failed = sorted(name for name, item in checks.items() if not item["passed"])
    return {"checks": checks, "failed_checks": failed,
            "verdict": "PASS" if not failed else "FAIL"}


def _fmt(value, digits: int = 3) -> str:
    if isinstance(value, float):
        return f"{value:.{digits}f}"
    return "n/a" if value is None else str(value)


def render_markdown(result: dict) -> str:
    """Render the comparison as a table a reviewer can read."""
    base, opt = result["arms"]["base"], result["arms"]["opt"]
    lines = ["# issue-21 acceptance: BASE vs OPT", ""]
    lines.append(f"Verdict: **{result['comparison']['verdict']}**")
    lines.append("")
    lines.append("| field | BASE | OPT | agreement |")
    lines.append("| --- | --- | --- | --- |")
    rows = [
        ("publisher packets", base["publisher"].get("packets"), opt["publisher"].get("packets")),
        ("publisher observed Hz", _fmt(base["publisher"].get("observed_hz")),
         _fmt(opt["publisher"].get("observed_hz"))),
        ("sequence range", f"{base['publisher'].get('sequence_first')}..{base['publisher'].get('sequence_last')}",
         f"{opt['publisher'].get('sequence_first')}..{opt['publisher'].get('sequence_last')}"),
        ("sequence contiguous", base["publisher"].get("sequence_contiguous"),
         opt["publisher"].get("sequence_contiguous")),
        ("duplicate timestamps", base["publisher"].get("duplicate_timestamps"),
         opt["publisher"].get("duplicate_timestamps")),
        ("packet age median s", _fmt(base["trace"].get("packet_age_median_s"), 4),
         _fmt(opt["trace"].get("packet_age_median_s"), 4)),
        ("packet age p95 s", _fmt(base["trace"].get("packet_age_p95_s"), 4),
         _fmt(opt["trace"].get("packet_age_p95_s"), 4)),
        ("packet age max s", _fmt(base["trace"].get("packet_age_max_s"), 4),
         _fmt(opt["trace"].get("packet_age_max_s"), 4)),
        ("packet age samples", base["trace"].get("packet_age_samples"),
         opt["trace"].get("packet_age_samples")),
        ("lane change accepted s", _fmt(base["trace"].get("accepted_time_s")),
         _fmt(opt["trace"].get("accepted_time_s"))),
        ("lane change completed s", _fmt(base["trace"].get("completion_time_s")),
         _fmt(opt["trace"].get("completion_time_s"))),
        ("moved m", _fmt(base["trace"].get("moved_m"), 3),
         _fmt(opt["trace"].get("moved_m"), 3)),
        ("ego speed max m/s", _fmt(base["trace"].get("ego_speed_max_mps"), 3),
         _fmt(opt["trace"].get("ego_speed_max_mps"), 3)),
        ("adapter status", base["adapter_status"], opt["adapter_status"]),
        ("analysis status", base["analysis_status"], opt["analysis_status"]),
    ]
    for label, left, right in rows:
        same = "same" if left == right else "differs"
        lines.append(f"| {label} | {left} | {right} | {same} |")
    lines.append("")
    lines.append("| check | verdict | detail |")
    lines.append("| --- | --- | --- |")
    for name, item in result["comparison"]["checks"].items():
        lines.append(f"| {name} | {'PASS' if item['passed'] else 'FAIL'} | "
                     f"{json.dumps({k: v for k, v in item.items() if k != 'passed'}, sort_keys=True)} |")
    lines.append("")
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--base", required=True, help="BASE arm run directory")
    parser.add_argument("--opt", required=True, help="OPT arm run directory")
    parser.add_argument("--output", default=None,
                        help="defaults to <opt>/../comparison.json")
    args = parser.parse_args(argv)
    base_dir, opt_dir = Path(args.base).resolve(), Path(args.opt).resolve()
    for directory in (base_dir, opt_dir):
        if _evidence_file(directory / "webots" / "ego_trace.jsonl") is None:
            print("missing ego_trace.jsonl(.gz) in " + str(directory), file=sys.stderr)
            return 2
    result = {
        "schema": 1,
        "criterion": {
            "publish_hz": EXPECTED_PUBLISH_HZ,
            "packet_age_max_s": MAX_PACKET_AGE_S,
            "timeline_tolerance_s": STEP_TOLERANCE_S,
        },
        "arms": {"base": arm_stats(base_dir), "opt": arm_stats(opt_dir)},
    }
    result["comparison"] = compare(result["arms"]["base"], result["arms"]["opt"])
    destination = (Path(args.output) if args.output
                   else opt_dir.parent / "comparison.json")
    destination.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n",
                           encoding="utf-8")
    markdown = render_markdown(result)
    destination.with_suffix(".md").write_text(markdown, encoding="utf-8")
    print(markdown)
    return 0 if result["comparison"]["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
