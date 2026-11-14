"""Dump the full state of one r3c record (issue #29 phase A)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

TRACE = Path(
    "docs/issue21-evidence/serial-round-20261022-r3a/"
    "run-normal-F-left-r3c/webots/ego_trace.jsonl"
)

SKIP = {"actor_ids", "scene_actor_ids", "expected_actor_ids"}


def main() -> int:
    target = float(sys.argv[1])
    rows = [json.loads(line) for line in TRACE.open(encoding="utf-8") if line.strip()]
    row = min(rows, key=lambda r: abs(r["simulation_time_s"] - target))
    print(f"--- record at t={row['simulation_time_s']}")
    for key in sorted(row):
        if key in SKIP and row[key]:
            print(f"  {key}=({len(row[key])} actors) first={row[key][0]}")
            continue
        value = row[key]
        if key == "planned_local_path_m" and value:
            print(f"  planned_local_path_m len={len(value)}")
            for pt in value:
                print(f"      ({pt[0]:8.3f}, {pt[1]:7.3f})")
            continue
        if value is None or value == [] or value == {}:
            continue
        print(f"  {key}={value}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
