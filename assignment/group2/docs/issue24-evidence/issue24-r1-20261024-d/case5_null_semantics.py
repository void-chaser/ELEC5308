"""Reproducible measurements for the case-5 null-semantics deviation.

Reads the six phase-C traces and reports:
  * the projection-ran signal (observed_source_road_s_m) against the offset value;
  * whether a denied observation can reach an authorized gate result;
  * the case-5 fault window breakdown.
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
C1 = ROOT / "docs" / "issue24-evidence" / "issue24-r1-20261024-c1"
CASES = (
    "open_lane_F_right",
    "open_lane_F_left",
    "open_lane_B_left",
    "open_lane_B_right",
    "publisher_pause_before_edge_execution_F",
    "publisher_pause_during_execution_B_left",
)
AUTHORIZED = ("accepted", "maintained")


def rows(case):
    with open(C1 / case / "ego_trace.jsonl", encoding="utf-8") as handle:
        return [json.loads(line) for line in handle]


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def main():
    report = {"artifact": "issue24_case5_null_semantics", "cases": {}, "window": None}
    for case in CASES:
        data = rows(case)
        stats = {
            "rows": len(data),
            "station_finite": 0,
            "station_finite_offset_null": 0,
            "station_null_offset_finite": 0,
            "offset_zero_rows": 0,
            "denied_with_finite_offset": 0,
            "denied_and_authorized": 0,
            "authorized_rows": 0,
            "authorized_with_null_offset": 0,
            "constructed_true_offset_null": 0,
            "constructed_false_offset_finite": 0,
        }
        for row in data:
            station = row.get("observed_source_road_s_m")
            offset = row.get("lateral_offset_m")
            station_ok = finite(station)
            offset_ok = finite(offset)
            stats["station_finite"] += 1 if station_ok else 0
            stats["station_finite_offset_null"] += 1 if (station_ok and offset is None) else 0
            stats["station_null_offset_finite"] += 1 if ((not station_ok) and offset_ok) else 0
            stats["offset_zero_rows"] += 1 if (offset_ok and float(offset) == 0.0) else 0
            denied = row.get("builder_denial_reason") is not None
            authorized = row.get("final_gate_result") in AUTHORIZED
            stats["denied_with_finite_offset"] += 1 if (denied and offset_ok) else 0
            stats["denied_and_authorized"] += 1 if (denied and authorized) else 0
            stats["authorized_rows"] += 1 if authorized else 0
            stats["authorized_with_null_offset"] += 1 if (authorized and offset is None) else 0
            stats["constructed_true_offset_null"] += 1 if (
                row.get("observation_constructed") is True and offset is None) else 0
            stats["constructed_false_offset_finite"] += 1 if (
                row.get("observation_constructed") is False and offset_ok) else 0
        report["cases"][case] = stats

    window_rows = [row for row in rows("publisher_pause_before_edge_execution_F")
                   if 1.8 <= float(row["simulation_time_s"]) < 2.4]
    breakdown = {}
    for row in window_rows:
        key = (
            str(row.get("observation_constructed")),
            str(row.get("builder_denial_reason")),
            "null" if row.get("lateral_offset_m") is None else "finite",
            str(row.get("final_gate_result")),
        )
        breakdown[" | ".join(key)] = breakdown.get(" | ".join(key), 0) + 1
    report["window"] = {
        "case": "publisher_pause_before_edge_execution_F",
        "window_s": [1.8, 2.4],
        "rows": len(window_rows),
        "finite_offset_rows": sum(1 for row in window_rows
                                  if row.get("lateral_offset_m") is not None),
        "null_offset_rows": sum(1 for row in window_rows
                                if row.get("lateral_offset_m") is None),
        "zero_offset_rows": sum(1 for row in window_rows
                                if finite(row.get("lateral_offset_m"))
                                and float(row["lateral_offset_m"]) == 0.0),
        "authorized_rows": sum(1 for row in window_rows
                               if row.get("final_gate_result") in AUTHORIZED),
        "finite_station_rows": sum(1 for row in window_rows
                                   if finite(row.get("observed_source_road_s_m"))),
        "offset_range_m": [
            min(float(row["lateral_offset_m"]) for row in window_rows
                if row.get("lateral_offset_m") is not None),
            max(float(row["lateral_offset_m"]) for row in window_rows
                if row.get("lateral_offset_m") is not None),
        ],
        "breakdown": breakdown,
    }
    target = ROOT / "docs/issue24-evidence/issue24-r1-20261024-d" / "case5_null_semantics.json"
    target.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report["window"], indent=2))
    for case, stats in report["cases"].items():
        print(case, stats)


if __name__ == "__main__":
    main()
