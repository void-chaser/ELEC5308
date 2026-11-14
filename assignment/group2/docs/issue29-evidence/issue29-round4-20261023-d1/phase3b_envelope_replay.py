"""Round-4 phase 3b: redo the round-3 P1/P3 replay with the envelope enabled.

The envelope only lowers a non-zero obstacle target, so the lidar-only channel
must stay at 0 zero-speed cycles on S1 and P3 must stay at 22/22. The module
reuses the round-3 replay verbatim and only swaps its planner factory, so the
comparison is the same code path with one constructor argument added.
"""
from __future__ import annotations

import argparse
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
R3 = ROOT / "docs" / "issue29-evidence" / "issue29-round3-20261023-c1"
sys.path.insert(0, str(R3))
sys.path.insert(0, str(ROOT / "src"))

import phase3_replay as replay  # noqa: E402
from group2_autonomy.planning.basic_planner import BasicPlanner  # noqa: E402

ENVELOPE_MPS2 = 2.5


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--p1-trace", required=True)
    parser.add_argument("--p2-trace", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)

    original = replay.planner

    def planner_with_envelope() -> BasicPlanner:
        instance = original()
        instance.obstacle_envelope_decel_mps2 = ENVELOPE_MPS2
        return instance

    replay.planner = planner_with_envelope
    try:
        replay.main(["--p1-trace", args.p1_trace, "--p2-trace", args.p2_trace,
                     "--out", args.out])
    finally:
        replay.planner = original

    report = json.loads(pathlib.Path(args.out).read_text(encoding="utf-8"))
    p1 = report["p1"]["lidar_only"]
    print(json.dumps({
        "envelope_decel_mps2": ENVELOPE_MPS2,
        "p1_lidar_zero_cycles": p1["zero_speed_cycles"],
        "p1_lidar_cycles": p1["cycles"],
        "p3_mismatches": len([row for row in report["p3"] if not row["match"]]),
        "p3_rows": len(report["p3"]),
    }, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
