"""Scan the given round-2 run directories for unsafe authorizations."""
from __future__ import annotations

import hashlib
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
MAX_AGE = 0.15
OUT = HERE / "unsafe_authorization_scan_r2.json"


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


def main():
    matrix = REPO / "examples/webots_demo/scenarios/issue22_city_matrix.json"
    runs = []
    candidates = [Path(arg) for arg in sys.argv[1:]]
    traces = ([(path / "ego_trace.jsonl") for path in candidates]
              if candidates else sorted(HERE.glob("*/ego_trace.jsonl")))
    for trace in traces:
        run_dir = trace.parent.resolve()
        manifest = {}
        try:
            manifest = json.loads((run_dir / "scenario_manifest.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            pass
        summary = {}
        try:
            summary = json.loads((run_dir / "acceptance_summary.json").read_text(encoding="utf-8"))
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
        if row["authorization_rows"] or row["unsafe_authorization_rows"]:
            print(row["scenario_id"], row["verifier_status"], "rows", row["trace_rows"],
                  "auth", row["authorization_rows"], "unsafe", row["unsafe_authorization_rows"])


if __name__ == "__main__":
    main()