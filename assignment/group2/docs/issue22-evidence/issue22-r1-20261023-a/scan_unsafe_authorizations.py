"""Scan every recorded run for an authorization of a lane change on invalid evidence."""
from __future__ import annotations
import json, math
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
OUT = REPO / "docs/issue22-evidence/issue22-r1-20261023-a"
MAX_AGE = 0.15

def rows(p):
    out = []
    try:
        for line in p.read_text(encoding="utf-8", errors="replace").splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                v = json.loads(line)
            except ValueError:
                continue
            if isinstance(v, dict):
                out.append(v)
    except OSError:
        pass
    return out

def finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))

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

runs = []
for base in ("docs/issue22-evidence", "docs/issue29-evidence"):
    for trace in sorted((REPO / base).rglob("ego_trace.jsonl")):
        d = trace.parent
        manifest = {}
        try:
            manifest = json.loads((d / "scenario_manifest.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            pass
        summary = {}
        try:
            summary = json.loads((d / "acceptance_summary.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            pass
        tr = rows(trace)
        auth = [r for r in tr if authorized(r)]
        unsafe = [r for r in auth if violations(r)]
        runs.append({
            "run_dir": str(d.relative_to(REPO)).replace("\\", "/"),
            "head": ((manifest.get("git") or {}).get("head") or "")[:12],
            "scenario_id": manifest.get("scenario_id"),
            "verifier_status": summary.get("status"),
            "trace_rows": len(tr),
            "authorization_rows": len(auth),
            "unsafe_authorization_rows": len(unsafe),
            "unsafe_first": ([{k: r.get(k) for k in ("simulation_time_s", "final_gate_reason",
                                                     "final_gate_result", "coverage_valid",
                                                     "packet_age_s", "packet_rejection_reason")}
                              | {"violations": violations(unsafe[0])}] if unsafe else None),
        })

total_unsafe = sum(r["unsafe_authorization_rows"] for r in runs)
payload = {"max_truth_age_s": MAX_AGE,
           "definition": "authorization = final_gate_result in (accepted, maintained) or "
                         "final_gate_reason == planner_accepted_exact_edge; unsafe = that row "
                         "also has coverage_valid != true, a missing/stale packet, a non-truth "
                         "packet source, an empty registry, or an actor set mismatch",
           "runs_scanned": len(runs), "total_unsafe_authorizations": total_unsafe,
           "runs": runs}
(OUT / "unsafe_authorization_scan.json").write_text(json.dumps(payload, indent=2) + "\n",
                                                    encoding="utf-8")
print("runs scanned:", len(runs), "total unsafe:", total_unsafe)
for r in runs:
    if r["authorization_rows"] or r["unsafe_authorization_rows"]:
        print(f'{r["run_dir"]:95s} head={r["head"]} status={r["verifier_status"]} '
              f'rows={r["trace_rows"]} auth={r["authorization_rows"]} unsafe={r["unsafe_authorization_rows"]}')
