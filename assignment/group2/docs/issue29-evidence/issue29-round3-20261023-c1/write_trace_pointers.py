"""Write a TRACE_POINTER.md next to each round-3 raw ego trace.

The traces are 15-40 MB JSONL recordings; they stay on the workstation and are
identified by sha256 and line count here. Run from the repository root.
"""

from __future__ import annotations

import hashlib
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
RUNS = [
    ("docs/issue29-evidence/issue29-round3-20261023-c1/normal-F-left-run/webots/ego_trace.jsonl",
     "issue29-round3-20261023-c1 / normal_F_left lidar shadow run (S1)",
     "normal-F-left-run.console.log"),
    ("docs/issue29-evidence/issue29-round3-20261023-c1/neg-adjacent-lane-actor-F-left/ego_trace.jsonl",
     "issue29-round3-20261023-c1 / adjacent_lane_actor_F_left lidar shadow control (S2)",
     "neg-adjacent-lane-actor-F-left.console.log"),
]


def digest(path):
    h = hashlib.sha256()
    lines = 0
    size = 0
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 22), b""):
            size += len(chunk)
            h.update(chunk)
            lines += chunk.count(b"\n")
    return h.hexdigest(), lines, size


def main() -> int:
    report = {}
    for relative, label, console in RUNS:
        path = ROOT / relative
        sha, lines, size = digest(path)
        report[relative] = {"sha256": sha, "lines": lines, "size_bytes": size}
        text = (
            "# Trace pointer\n\n"
            f"Run: {label}\n\n"
            "The per-cycle ego trace of this run is **not committed**: it is a raw\n"
            f"Webots recording of {size / 1e6:.1f} MB, above the repository's 5 MB\n"
            "evidence budget. The exact bytes stay on the workstation that produced the\n"
            "run and are identified by the hash below.\n\n"
            "| item | value |\n|---|---|\n"
            f"| local path (repo-relative) | {relative} |\n"
            f"| size | {size} bytes ({size / 1e6:.2f} MB) |\n"
            f"| lines | {lines} |\n"
            f"| sha256 | {sha} |\n\n"
            "One record is written per 10 ms control step; the raw lidar scan of a\n"
            "sample appears in the lidar_scan field of the cycle it was taken. The\n"
            f"console log of the run is {console}.\n"
        )
        (ROOT / relative).parent.joinpath("TRACE_POINTER.md").write_text(
            text, encoding="utf-8", newline="\n")
        print("wrote", relative)
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
