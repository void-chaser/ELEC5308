"""Offline re-analysis of the six issue-#24 phase-C runs.

This driver re-runs the committed analyzer against the phase-C traces without
launching Webots. It writes, per case, a self-contained receipt that pins the
analyzer version, the inputs, the exact command, the process exit code and the
check statuses, and it records whether the fresh result matches the phase-C
committed JSON.
"""
from __future__ import annotations

import hashlib
import json
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
ANALYZER = ROOT / "examples" / "webots_demo" / "tools" / "analyze_issue24_offset_trace.py"
GRAPH = ROOT / "examples" / "webots_demo" / "waypoints" / "group2_city_navigation_waypoints.json"
C1 = ROOT / "docs" / "issue24-evidence" / "issue24-r1-20261024-c1"
D1 = ROOT / "docs" / "issue24-evidence" / "issue24-r1-20261024-d1"

# Convergence mode per case, derived from the phase-C acceptance targets:
# four open-lane cases and the pre-execution pause must converge; the
# during-execution pause is interrupted mid-manoeuvre, so convergence is
# reported but not required.
CASES = (
    ("open_lane_F_right", "required",
     "open-lane acceptance requires analyzer 1-5 PASS"),
    ("open_lane_F_left", "required",
     "open-lane acceptance requires analyzer 1-5 PASS"),
    ("open_lane_B_left", "required",
     "open-lane acceptance requires analyzer 1-5 PASS"),
    ("open_lane_B_right", "required",
     "open-lane acceptance requires analyzer 1-5 PASS"),
    ("publisher_pause_before_edge_execution_F", "required",
     "pre-execution pause: the manoeuvre resumes and completes, so convergence is required"),
    ("publisher_pause_during_execution_B_left", "report",
     "interrupted mid-manoeuvre: acceptance requires checks 3 and 5, not convergence"),
)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True,
                          check=True).stdout.strip()


def _diff(actual, expected, path: str, out: list[str]) -> None:
    """Collect semantic differences, ignoring the recorded trace/graph paths."""
    if path in ("trace", "graph"):
        return
    if isinstance(actual, dict) and isinstance(expected, dict):
        for key in sorted(set(actual) | set(expected)):
            if key not in actual or key not in expected:
                out.append(f"{path}.{key}: only in one result")
            else:
                _diff(actual[key], expected[key], f"{path}.{key}", out)
        return
    if isinstance(actual, list) and isinstance(expected, list):
        if len(actual) != len(expected):
            out.append(f"{path}: length {len(actual)} != {len(expected)}")
            return
        for index, (left, right) in enumerate(zip(actual, expected)):
            _diff(left, right, f"{path}[{index}]", out)
        return
    if actual != expected:
        out.append(f"{path}: {actual!r} != {expected!r}")


def main() -> int:
    D1.mkdir(parents=True, exist_ok=True)
    head = git("rev-parse", "HEAD")
    blob = git("rev-parse", f"HEAD:{ANALYZER.relative_to(ROOT).as_posix()}")
    analyzer_sha = sha256_file(ANALYZER)
    graph_sha = sha256_file(GRAPH)
    receipts = []
    failures = 0
    for case, mode, why in CASES:
        run_dir = C1 / case
        trace = run_dir / "ego_trace.jsonl"
        committed_path = run_dir / "issue24_offset_analysis.json"
        out_dir = D1 / case
        out_dir.mkdir(parents=True, exist_ok=True)
        output = out_dir / "issue24_offset_analysis.json"
        command = [sys.executable, "-B", str(ANALYZER.relative_to(ROOT)),
                   str(run_dir.relative_to(ROOT)), "--output", str(output.relative_to(ROOT)),
                   "--convergence-mode", mode]
        started = utc_now()
        completed = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
        finished = utc_now()
        (out_dir / "analyzer_stdout.log").write_text(completed.stdout, encoding="utf-8")
        (out_dir / "analyzer_stderr.log").write_text(completed.stderr, encoding="utf-8")

        fresh = json.loads(output.read_text(encoding="utf-8")) if output.is_file() else None
        committed = (json.loads(committed_path.read_text(encoding="utf-8"))
                     if committed_path.is_file() else None)
        differences: list[str] = []
        if fresh is None or committed is None:
            differences.append("missing fresh or committed analysis JSON")
        else:
            _diff(fresh, committed, "", differences)
        checks = ({name: check.get("status")
                   for name, check in (fresh or {}).get("checks", {}).items()})
        receipt = {
            "case": case,
            "reviewedCommit": head,
            "analyzerPath": ANALYZER.relative_to(ROOT).as_posix(),
            "analyzerGitBlob": blob,
            "analyzerSha256": analyzer_sha,
            "command": " ".join(command),
            "commandArgv": command,
            "startedAt": started,
            "finishedAt": finished,
            "exitCode": completed.returncode,
            "convergenceMode": mode,
            "convergenceModeRationale": why,
            "convergenceRequired": bool((fresh or {}).get("convergence_required")),
            "inputSha256": {
                "ego_trace.jsonl": sha256_file(trace) if trace.is_file() else None,
                "group2_city_navigation_waypoints.json": graph_sha,
                "ego_trace_bytes": trace.stat().st_size if trace.is_file() else None,
            },
            "outputSha256": {
                "issue24_offset_analysis.json": sha256_file(output) if output.is_file() else None,
            },
            "overall": (fresh or {}).get("overall"),
            "checks": checks,
            "matchesCommittedPhaseC": not differences,
            "committedComparison": {
                "committedOverall": (committed or {}).get("overall"),
                "differences": differences[:20],
                "differenceCount": len(differences),
            },
            "phaseCCommitedExitCode": _committed_codes(case),
        }
        (D1 / f"{case}.receipt.json").write_text(
            json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
        receipts.append(receipt)
        if completed.returncode != 0 or differences:
            failures += 1
        print(f"{case}: exit={completed.returncode} mode={mode} overall={receipt['overall']} "
              f"match={receipt['matchesCommittedPhaseC']} ({len(differences)} diffs)")

    summary = {
        "artifact": "issue24_phase_d_reanalysis",
        "reviewedCommit": head,
        "analyzerGitBlob": blob,
        "analyzerSha256": analyzer_sha,
        "graphSha256": graph_sha,
        "python": sys.version.split()[0],
        "cases": len(receipts),
        "failures": failures,
        "receipts": [
            {key: receipt[key] for key in
             ("case", "exitCode", "convergenceMode", "overall", "checks",
              "matchesCommittedPhaseC")}
            for receipt in receipts
        ],
    }
    (D1 / "d1_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"failures={failures}")
    return 0 if failures == 0 else 1


def _committed_codes(case: str):
    path = C1 / f"{case}.codes.json"
    if not path.is_file():
        return {"present": False,
                "note": "no exit-code record was written for this case in phase C"}
    codes = json.loads(path.read_text(encoding="utf-8-sig"))
    return {"present": True, **codes}


if __name__ == "__main__":
    raise SystemExit(main())
