"""Explain the phase-C analyzer exit codes by replaying the analyzer version of each run.

Phase C wrote <case>.codes.json immediately after each case with the analyzer
LASTEXITCODE, but the analyzer then changed three times before the phase-C
evidence commit. This driver checks the hypothesis "the recorded exit code
belongs to the analyzer version that existed at that time" by materialising each
historical version from git and re-running it against the same trace with an
explicit graph argument.
"""
from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
ANALYZER_REL = "examples/webots_demo/tools/analyze_issue24_offset_trace.py"
GRAPH = ROOT / "examples/webots_demo" / "waypoints" / "group2_city_navigation_waypoints.json"
C1 = ROOT / "docs" / "issue24-evidence" / "issue24-r1-20261024-c1"
D1 = ROOT / "docs" / "issue24-evidence" / "issue24-r1-20261024-d1"

# (case, version label, commit, convergence mode, recorded phase-C code)
# The commit chosen for each case is the newest analyzer commit at the moment the
# case's codes.json was written (commit timestamps are in the D1 report).
CASES = (
    ("open_lane_F_right", "phase-C start (no codes.json written)", "dbc8e20", "required", None),
    ("open_lane_F_left", "before the crossed_zero relaxation", "dbc8e20", "required", 1),
    ("open_lane_B_left", "after the crossed_zero relaxation", "f39057c", "required", 0),
    ("open_lane_B_right", "after the crossed_zero relaxation", "f39057c", "required", 0),
    ("publisher_pause_before_edge_execution_F", "before the null-scope fix", "f39057c", "required", 1),
    ("publisher_pause_during_execution_B_left", "after the null-scope fix", "d16725c", "required", 1),
)


def git(*args):
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True,
                          check=True).stdout


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def main():
    D1.mkdir(parents=True, exist_ok=True)
    results = []
    with tempfile.TemporaryDirectory() as raw:
        temp = Path(raw)
        for case, label, tag, mode, recorded in CASES:
            source = git("show", tag + ":" + ANALYZER_REL)
            script = temp / ("analyzer_" + tag + "_" + case + ".py")
            script.write_text(source, encoding="utf-8")
            supports_mode = "--convergence-mode" in source
            output = temp / (case + "_" + tag + ".json")
            command = [sys.executable, "-B", str(script),
                       str((C1 / case).relative_to(ROOT)),
                       "--graph", str(GRAPH),
                       "--output", str(output)]
            if supports_mode:
                command += ["--convergence-mode", mode]
            started = utc_now()
            completed = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
            finished = utc_now()
            analysis = json.loads(output.read_text(encoding="utf-8")) if output.is_file() else {}
            checks = {name: check.get("status")
                      for name, check in analysis.get("checks", {}).items()}
            results.append({
                "case": case,
                "analyzerCommit": tag,
                "analyzerVersionLabel": label,
                "supportsConvergenceMode": supports_mode,
                "recordedPhaseCExitCode": recorded,
                "replayedExitCode": completed.returncode,
                "replayMatchesRecorded": (recorded is None or recorded == completed.returncode),
                "replayedOverall": analysis.get("overall"),
                "replayedChecks": checks,
                "startedAt": started,
                "finishedAt": finished,
                "command": " ".join(command),
                "stdoutTail": completed.stdout.strip().splitlines()[-8:],
            })
            print(case + " @" + tag + ": replay=" + str(completed.returncode)
                  + " recorded=" + str(recorded) + " overall=" + str(analysis.get("overall")))
    mismatches = [item for item in results if not item["replayMatchesRecorded"]]
    payload = {
        "artifact": "issue24_phase_c_exit_code_explanation",
        "method": ("materialise the analyzer source of each phase-C commit with "
                   "'git show <commit>:<path>' and re-run it against the same trace"),
        "cases": results,
        "mismatches": len(mismatches),
    }
    (D1 / "phase_c_exit_code_explanation.json").write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print("mismatches=" + str(len(mismatches)))
    return 0 if not mismatches else 1


if __name__ == "__main__":
    raise SystemExit(main())
