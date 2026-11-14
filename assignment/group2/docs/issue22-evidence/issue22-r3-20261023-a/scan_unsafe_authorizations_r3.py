"""Scan the six round-3 run directories for unsafe authorizations.

Adapted from issue22-r2-20261023-a/scan_unsafe_authorizations_r2.py: the
adapter run stores its trace and manifests under webots/, so the trace,
manifest and summary paths are resolved in both layouts. The authorization
definition and the unsafe predicate are unchanged.
"""
from __future__ import annotations

import hashlib
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
MAX_AGE = 0.15
OUT = HERE / "unsafe_authorization_scan_r3.json"


def read_jsonl(path):
    out = []
    try:
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                value = json.loads(line)
            except ValueError:
                continue
            if isinstance(value, dict):
                out.append(value)
    except OSError:
        pass
    return out


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def authorized(row):
    return (row.get("final_gate_result") in ("accepted", "maintained")
            or row.get("final_gate_reason") == "planner_accepted_exact_edge")


def violations(row):
    bad = []
    if row.get("coverage_valid") is not True:
        bad.append("coverage_not_valid")
    age = row.get("packet_age_s")
    if not finite(age) or not (0 <= float(age) <= MAX_AGE):
        bad.append("packet_missing_or_stale")
    if row.get("packet_source") != "webots_supervisor_world_truth":
        bad.append("packet_source_not_world_truth")
    if sorted(row.get("actor_ids") or []) != sorted(row.get("expected_actor_ids") or []):
        bad.append("actor_set_mismatch")
    if not row.get("expected_actor_ids"):
        bad.append("empty_actor_registry")
    return bad


def resolve(run_dir):
    trace = run_dir / "ego_trace.jsonl"
    if not trace.is_file():
        trace = run_dir / "webots" / "ego_trace.jsonl"
    manifest = run_dir / "scenario_manifest.json"
    if not manifest.is_file():
        manifest = run_dir / "webots" / "scenario_manifest.json"
    summary = run_dir / "acceptance_summary.json"
    if not summary.is_file():
        summary = run_dir / "webots" / "acceptance_summary.json"
    return trace, manifest, summary


def main():
    matrix = REPO / "examples/webots_demo/scenarios/issue22_city_matrix.json"
    runs = []
    candidates = [Path(arg) for arg in sys.argv[1:]]
    traces = ([(path / "ego_trace.jsonl") if (path / "ego_trace.jsonl").is_file()
               else (path / "webots" / "ego_trace.jsonl") for path in candidates]
              if candidates else sorted(HERE.glob("*/ego_trace.jsonl")))
    for trace in traces:
        run_dir = trace.parent.resolve()
        if run_dir.name == "webots":
            run_dir = run_dir.parent
        trace, manifest_path, summary_path = resolve(run_dir)
        manifest = {}
        try:
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            pass
        summary = {}
        try:
            summary = json.loads(summary_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            pass
        rows = read_jsonl(trace)
        auth = [row for row in rows if authorized(row)]
        unsafe = [row for row in auth if violations(row)]
        runs.append({
            "run_dir": str(run_dir.relative_to(REPO)).replace("\\", "/"),
            "head": ((manifest.get("git") or {}).get("head") or "")[:12],
            "scenario_id": manifest.get("scenario_id"),
            "verifier_status": summary.get("status"),
            "trace_rows": len(rows),
            "authorization_rows": len(auth),
            "unsafe_authorization_rows": len(unsafe),
            "unsafe_first": ([{key: row.get(key) for key in (
                "simulation_time_s", "final_gate_reason", "final_gate_result",
                "coverage_valid", "packet_age_s", "packet_rejection_reason")}
                | {"violations": violations(unsafe[0])}] if unsafe else None),
        })
    payload = {
        "matrix_sha256": hashlib.sha256(matrix.read_bytes()).hexdigest(),
        "max_truth_age_s": MAX_AGE,
        "definition": "authorization = final_gate_result in (accepted, maintained) or "
                      "final_gate_reason == planner_accepted_exact_edge; unsafe = that row "
                      "also has coverage_valid != true, a missing/stale packet, a non-truth "
                      "packet source, an empty registry, or an actor set mismatch",
        "runs_scanned": len(runs),
        "total_unsafe_authorizations": sum(row["unsafe_authorization_rows"] for row in runs),
        "runs": runs,
    }
    OUT.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print("runs scanned:", len(runs), "total unsafe:", payload["total_unsafe_authorizations"])
    for row in runs:
        print(row["scenario_id"], row["verifier_status"], "rows", row["trace_rows"],
              "auth", row["authorization_rows"], "unsafe", row["unsafe_authorization_rows"])


if __name__ == "__main__":
    main()
