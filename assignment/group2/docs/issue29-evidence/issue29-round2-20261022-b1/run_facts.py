"""Collect the run facts quoted by ACCEPTANCE.md (hashes, sizes, timeline)."""
from __future__ import annotations

import hashlib
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def git(*args: str) -> str:
    return subprocess.run(("git", *args), cwd=REPO, capture_output=True,
                          text=True, check=False).stdout.strip()


def dig(node, key):
    if isinstance(node, dict):
        for name, value in node.items():
            if name == key:
                return value
            found = dig(value, key)
            if found is not None:
                return found
    elif isinstance(node, list):
        for item in node:
            found = dig(item, key)
            if found is not None:
                return found
    return None


def main() -> int:
    run = HERE / "normal-F-left-run"
    manifest = json.loads((run / "webots" / "scenario_manifest.json").read_text(encoding="utf-8"))
    acceptance = json.loads((run / "webots" / "acceptance_summary.json").read_text(encoding="utf-8"))
    analysis = json.loads((run / "issue21_analysis" / "summary.json").read_text(encoding="utf-8"))
    rows = [json.loads(line) for line in (run / "webots" / "ego_trace.jsonl").open(encoding="utf-8")]
    facts = {
        "head_sha": git("rev-parse", "HEAD"),
        "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
        "trace_sha256": sha256(run / "webots" / "ego_trace.jsonl"),
        "trace_records": len(rows),
        "world_sha256": dig(manifest, "world_sha256") or dig(manifest, "source_sha256"),
        "policy_sha256": dig(manifest, "policy_sha256"),
        "graph_sha256": dig(manifest, "graph_sha256"),
        "manifest_candidates": sorted(
            {key for key in _keys(manifest) if "sha256" in str(key)}
        ),
        "analysis": {
            "status": analysis.get("status"),
            "safety_status": analysis.get("safety_status"),
            "invariant_violation_count": analysis.get("invariant_violation_count"),
            "sample_count": analysis.get("sample_count"),
        },
        "acceptance": {
            "status": acceptance.get("status"),
            "lane_change_completion_oracle": {
                key: (acceptance.get("lane_change_completion_oracle") or {}).get(key)
                for key in ("complete", "identity_completion_feedback_rows",
                            "identity_completion_feedback_time_s",
                            "stable_target_lane_span_s", "max_stable_lateral_error_m")
            },
        },
        "trace_span": {
            "first_simulation_time_s": rows[0]["simulation_time_s"] if rows else None,
            "last_simulation_time_s": rows[-1]["simulation_time_s"] if rows else None,
        },
        "planner_states": sorted({row.get("planner_state") for row in rows}),
        "lane_change_phases": sorted({row.get("lane_change_phase") for row in rows}),
        "emergency_stop_cycles": sum(1 for row in rows if row.get("emergency_stop") is True),
        "hold_cycles": sum(1 for row in rows if row.get("lane_change_phase") == "HOLD"),
        "obstacles_zero_cycles": sum(
            1 for row in rows
            if (row.get("speed_limit_sources") or {}).get("obstacles_mps") == 0
        ),
        "visual_band_conflict_cycles": sum(
            1 for row in rows if row.get("visual_band_conflict") is True
        ),
        "visual_band_valid_sample_rows": sum(
            1 for row in rows if (row.get("visual_band_valid_samples") or 0) > 0
        ),
        "final_speed_mps": rows[-1]["ego_speed_mps"] if rows else None,
        "final_target_speed_mps": rows[-1]["target_speed_mps"] if rows else None,
    }
    (HERE / "run_facts.json").write_text(json.dumps(facts, indent=2) + chr(10), encoding="utf-8")
    print(json.dumps(facts, indent=2))
    return 0


def _keys(node, prefix=""):
    if isinstance(node, dict):
        for name, value in node.items():
            yield f"{prefix}{name}"
            yield from _keys(value, f"{prefix}{name}.")
    elif isinstance(node, list):
        for item in node:
            yield from _keys(item, prefix)


if __name__ == "__main__":
    raise SystemExit(main())
