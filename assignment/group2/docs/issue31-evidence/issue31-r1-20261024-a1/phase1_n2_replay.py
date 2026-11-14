"""Issue #31 phase 1: replay the round-3 N2 trace before and after the fallback.

The round-3 N2 run (``front_gap_below_15_F_left``) ends with 77 cycles whose
planned local path has a single point. Under the pre-#31 code that path cannot
define a corridor, so every cluster was judged inside the corridor (fail
closed) and ``obstacles_mps`` was 0.0. This script recomputes those same 77
cycles twice:

* ``before`` -- the ``range_obstacles.py`` of the branch base, loaded straight
  out of git (``git show <rev>:src/...``), so the pre-change implementation is
  the real one, not a re-typed copy;
* ``after`` -- the working-tree implementation of this branch.

The trace records the full raw scan per cycle (``lidar_scan.range_mm``, 180
beams, plus the mounting and angle parameters), so the scan is rebuilt exactly
as the controller saw it. It does **not** record the camera detections (only
the nearest overlapping one), so both passes replay the lidar channel alone:
the same fused detections are fed through the same speed rule, and only the
corridor rule differs. The recorded ``obstacles_mps`` is reported alongside
for context, not as a target.

Run from the repository root with the elec5308 interpreter:

    $env:PYTHONPATH=src
    python docs/issue31-evidence/issue31-r1-20261024-a1/phase1_n2_replay.py \
        --out docs/issue31-evidence/issue31-r1-20261024-a1/phase1_n2_replay.json
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import subprocess
import sys
import types

ROOT = pathlib.Path(__file__).resolve().parents[3]
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src"))

from group2_autonomy.core import PerceptionResult, RangeScan  # noqa: E402
from group2_autonomy.perception import range_obstacles as after_module  # noqa: E402
from group2_autonomy.planning.basic_planner import BasicPlanner  # noqa: E402

N2_TRACE = (
    ROOT
    / "docs/issue29-evidence/issue29-round3-20261023-c1"
    / "phase4-neg-front-gap-below-15-F-left/ego_trace.jsonl"
)
OLD_SOURCE_PATH = "src/group2_autonomy/perception/range_obstacles.py"

FRONT_OVERHANG_M = 3.6775
SLOW_DISTANCE_M = 10.0
#: The demo's DEGRADED_PATH_SPEED_CAP_MPS. It is the cap a cycle with fewer
#: than two waypoints would get if the planner's own output reached the
#: vehicle; whether it does is what final_target_after checks.
DEGRADED_PATH_SPEED_CAP_MPS = 2.0
OBSTACLE_LANE_MARGIN_M = 0.35
CRUISE_MPS = 25.0
MINIMUM_MPS = 1.0
CAMERA_INFO = {
    "width": 320,
    "height": 180,
    "projection_model": "perspective",
    "horizontal_fov_rad": 1.0,
    "vertical_fov_rad": 2.0 * math.atan((180 / 320) * math.tan(0.5)),
    "camera_height_m": 1.7178,
    "camera_pitch_rad": 0.0,
    "camera_forward_offset_m": 1.72,
}


def load_module_from_git(rev: str) -> tuple[types.ModuleType, str]:
    """Load the pre-change perception module straight out of a git revision."""
    source = subprocess.run(
        ["git", "show", f"{rev}:{OLD_SOURCE_PATH}"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    module = types.ModuleType("range_obstacles_before_issue31")
    module.__file__ = f"<git show {rev}:{OLD_SOURCE_PATH}>"
    exec(compile(source, module.__file__, "exec"), module.__dict__)  # noqa: S102
    return module, source


def read_trace(path: pathlib.Path):
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                yield json.loads(line)


def scan_from_record(record) -> RangeScan:
    return RangeScan(
        timestamp=record["timestamp_s"],
        angle_min_rad=record["angle_min_rad"],
        angle_increment_rad=record["angle_increment_rad"],
        ranges_m=tuple(
            float("inf") if value is None else value / 1000.0
            for value in record["range_mm"]
        ),
        max_range_m=record["max_range_m"],
        mount_forward_m=record["mount_forward_m"],
        mount_left_m=record["mount_left_m"],
        mount_up_m=record["mount_up_m"],
        mount_yaw_rad=record["mount_yaw_rad"],
    )


def planner() -> BasicPlanner:
    """The demo planner geometry, without the issue-#31 cap (speed is the rule's)."""
    return BasicPlanner(
        cruise_speed_mps=CRUISE_MPS,
        minimum_speed_mps=MINIMUM_MPS,
        fallback_speed_mps=0.0,
        min_lane_confidence=0.3,
        slow_distance_m=SLOW_DISTANCE_M,
        obstacle_lane_margin_m=OBSTACLE_LANE_MARGIN_M,
        radius_speed_floor_mps=15.0,
        stop_sign_slow_distance_m=45.0,
        max_perception_age_s=0.30,
        front_overhang_m=FRONT_OVERHANG_M,
    )


def speed_of(detections, timestamp: float, path) -> float:
    """Run the planner obstacle rule on already-fused detections.

    The lidar-only channel is replayed, so every detection the fusion kept is
    a corridor-confirmed obstacle: ``hazard_detections=()`` says the producer
    supplied a hazard subset and lets all of them count, which isolates the
    corridor rule that actually changed.
    """
    instance = planner()
    perception = PerceptionResult(
        timestamp=timestamp,
        detections=tuple(detections),
        hazard_detections=(),
        camera_info=CAMERA_INFO,
    )
    return float(instance._speed_from_obstacles(perception, path, corridor_path=path))


def recorded_other_limit(row):
    """Smallest recorded non-obstacle speed limit of the cycle, or None."""
    sources = row.get("speed_limit_sources") or {}
    limits = [sources.get(key) for key in ("cruise_mps", "curvature_mps", "traffic_mps")]
    finite = []
    for value in limits:
        try:
            number = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(number):
            finite.append(number)
    return min(finite) if finite else None


def one_pass(module, extractor, rows):
    """Fuse and score every recorded cycle with one implementation."""
    samples = []
    for row in rows:
        record = row.get("lidar_scan")
        if not record:
            continue
        path = tuple(
            (float(x), float(y))
            for x, y in row.get("planned_local_path_m") or ()
        )
        scan = scan_from_record(record)
        detections, diagnostics = module.fuse_range_scan(
            scan=scan,
            detections=(),
            camera_info=CAMERA_INFO,
            path=path,
            extractor=extractor,
        )
        nearest = diagnostics.get("nearest_in_corridor")
        samples.append({
            "simulation_time_s": float(row["simulation_time_s"]),
            "path_point_count": len(path),
            "in_corridor_count": diagnostics.get("in_corridor_count"),
            "cluster_count": diagnostics.get("cluster_count"),
            "lidar_only_count": diagnostics.get("lidar_only_count"),
            "nearest_in_corridor": nearest,
            "corridor_source": diagnostics.get("corridor_source"),
            "obstacles_mps": speed_of(detections, scan.timestamp, path),
            "recorded_obstacles_mps": (
                (row.get("speed_limit_sources") or {}).get("obstacles_mps")
            ),
            "recorded_emergency_stop": row.get("emergency_stop"),
            "recorded_target_speed_mps": row.get("target_speed_mps"),
            "recorded_other_limit_mps": recorded_other_limit(row),
            "recorded_gate_reason": row.get("final_gate_reason"),
            "recorded_planner_state": row.get("planner_state"),
            "recorded_lane_change_hold": (
                (row.get("speed_limit_sources") or {}).get("lane_change_hold")
            ),
            "recorded_perception_stale": (
                (row.get("speed_limit_sources") or {}).get("perception_stale")
            ),
        })
    return samples


def summarise(samples, label: str) -> dict:
    """Aggregate one pass over the degenerate-path cycles."""
    speeds = [sample["obstacles_mps"] for sample in samples]
    zeros = [sample for sample in samples if sample["obstacles_mps"] == 0.0]
    return {
        "pass": label,
        "cycles": len(samples),
        "zero_speed_cycles": len(zeros),
        "corridor_holds_an_obstacle_cycles": sum(
            1 for sample in samples if (sample["in_corridor_count"] or 0) > 0
        ),
        "in_corridor_count_min": min(
            (sample["in_corridor_count"] for sample in samples), default=None
        ),
        "in_corridor_count_max": max(
            (sample["in_corridor_count"] for sample in samples), default=None
        ),
        "obstacles_mps_min": min(speeds, default=None),
        "obstacles_mps_max": max(speeds, default=None),
        "recorded_emergency_stop_cycles": sum(
            1 for sample in samples if sample.get("recorded_emergency_stop")
        ),
        "final_target_after_zero_cycles": sum(
            1 for sample in samples if sample.get("final_target_after") == 0.0
        ),
        "final_target_after_max": max(
            (sample["final_target_after"] for sample in samples
             if sample.get("final_target_after") is not None),
            default=None,
        ),
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace", default=str(N2_TRACE))
    parser.add_argument("--base-rev", default="5a901d1")
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)

    old_module, old_source = load_module_from_git(args.base_rev)
    blob = subprocess.run(
        ["git", "rev-parse", f"{args.base_rev}:{OLD_SOURCE_PATH}"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=True,
    ).stdout.strip()

    rows = list(read_trace(pathlib.Path(args.trace)))
    degenerate = [
        row for row in rows
        if len(row.get("planned_local_path_m") or ()) < 2 and row.get("lidar_scan")
    ]

    before = one_pass(
        old_module,
        old_module.RangeObstacleExtractor(
            front_overhang_m=FRONT_OVERHANG_M,
            margin_m=OBSTACLE_LANE_MARGIN_M,
            slow_distance_m=SLOW_DISTANCE_M,
        ),
        degenerate,
    )
    after = one_pass(
        after_module,
        after_module.RangeObstacleExtractor(
            front_overhang_m=FRONT_OVERHANG_M,
            margin_m=OBSTACLE_LANE_MARGIN_M,
            slow_distance_m=SLOW_DISTANCE_M,
        ),
        degenerate,
    )

    # What the vehicle would actually be commanded with the *new* obstacle
    # value, given what the recording says happened to the cycle. A cycle the
    # downstream bridge already replaced with an emergency stop keeps 0.0
    # whatever the obstacle channel now returns.
    for sample in after:
        if sample["recorded_emergency_stop"]:
            sample["final_target_after"] = 0.0
            sample["final_target_basis"] = "recorded emergency_stop (downstream override)"
        else:
            candidates = [
                value for value in (
                    sample["recorded_other_limit_mps"],
                    sample["obstacles_mps"],
                    DEGRADED_PATH_SPEED_CAP_MPS,
                ) if value is not None
            ]
            sample["final_target_after"] = min(candidates)
            sample["final_target_basis"] = (
                "min(recorded other limits, after obstacles_mps, degraded cap)"
            )

    changed = [
        {
            "simulation_time_s": old["simulation_time_s"],
            "path_point_count": old["path_point_count"],
            "before_obstacles_mps": old["obstacles_mps"],
            "after_obstacles_mps": new["obstacles_mps"],
            "before_in_corridor_count": old["in_corridor_count"],
            "after_in_corridor_count": new["in_corridor_count"],
            "after_nearest_in_corridor": new["nearest_in_corridor"],
        }
        for old, new in zip(before, after, strict=True)
        if old["obstacles_mps"] != new["obstacles_mps"]
    ]

    # The replay is only trustworthy if the pre-change pass reproduces what the
    # run recorded for the same cycle.
    replay_mismatches = [
        (old["simulation_time_s"], old["recorded_obstacles_mps"], old["obstacles_mps"])
        for old in before
        if old["recorded_obstacles_mps"] is not None
        and abs(old["recorded_obstacles_mps"] - old["obstacles_mps"]) > 1e-9
    ]

    def stratum(samples, count):
        return [sample for sample in samples if sample["path_point_count"] == count]

    strata = {}
    for count in sorted({sample["path_point_count"] for sample in before}):
        strata[str(count)] = {
            "cycles": len(stratum(before, count)),
            "before": summarise(stratum(before, count), "before"),
            "after": summarise(stratum(after, count), "after"),
        }

    one_point = stratum(after, 1)
    not_zero = [
        (sample["simulation_time_s"], sample["final_target_after"], sample["final_target_basis"])
        for sample in one_point
        if sample["final_target_after"] != 0.0
    ]
    final_target_check = {
        "one_point_cycles": len(one_point),
        "one_point_final_target_zero_cycles": sum(
            1 for sample in one_point if sample["final_target_after"] == 0.0
        ),
        "by_path_point_count": {
            key: {
                "cycles": value["cycles"],
                "final_target_zero_cycles": value["after"]["final_target_after_zero_cycles"],
                "recorded_emergency_stop_cycles": value["after"][
                    "recorded_emergency_stop_cycles"
                ],
            }
            for key, value in strata.items()
        },
        "passed": not not_zero,
    }

    if not_zero:
        # The review that produced this check expects every one-point cycle to
        # end at 0 m/s. Anything else means the downstream override did not
        # cover it after all, and the conclusion must not be published.
        print(json.dumps({
            "final_target_check": final_target_check,
            "unexpected_nonzero_cycles": not_zero[:10],
        }, indent=2))
        return 2

    report = {
        "trace": str(pathlib.Path(args.trace).relative_to(ROOT)),
        "trace_rows": len(rows),
        "degenerate_path_cycles": len(degenerate),
        "before_source": {
            "rev": args.base_rev,
            "path": OLD_SOURCE_PATH,
            "blob": blob,
            "lines": old_source.count(chr(10)) + 1,
        },
        "after_source": {
            "path": OLD_SOURCE_PATH,
            "worktree": True,
        },
        "channel": "lidar_only (camera detections are not recorded in the trace)",
        "before": summarise(before, "before"),
        "after": summarise(after, "after"),
        "by_path_point_count": strata,
        "final_target_check": final_target_check,
        # The recorded emergency-stop flag, the recorded limits and the
        # recomputed final target, per cycle, so the conclusion can be audited
        # without re-deriving it.
        "final_target_samples": [
            {
                "simulation_time_s": sample["simulation_time_s"],
                "path_point_count": sample["path_point_count"],
                "recorded_target_speed_mps": sample["recorded_target_speed_mps"],
                "recorded_emergency_stop": sample["recorded_emergency_stop"],
                "recorded_other_limit_mps": sample["recorded_other_limit_mps"],
                "recorded_obstacles_mps": sample["recorded_obstacles_mps"],
                "recorded_gate_reason": sample["recorded_gate_reason"],
                "recorded_planner_state": sample["recorded_planner_state"],
                "recorded_lane_change_hold": sample["recorded_lane_change_hold"],
                "recorded_perception_stale": sample["recorded_perception_stale"],
                "after_obstacles_mps": sample["obstacles_mps"],
                "final_target_after": sample["final_target_after"],
                "final_target_basis": sample["final_target_basis"],
            }
            for sample in after
        ],
        "replay_mismatches_against_recorded": len(replay_mismatches),
        "replay_mismatch_samples": replay_mismatches[:5],
        "speed_changed_cycles": len(changed),
        "first_changed_cycles": changed[:8],
        "last_changed_cycles": changed[-3:] if changed else [],
        "before_samples": before,
        "after_samples": after,
    }
    pathlib.Path(args.out).write_text(
        json.dumps(report, indent=1) + chr(10), encoding="utf-8", newline=chr(10)
    )
    print(json.dumps({
        "degenerate_path_cycles": report["degenerate_path_cycles"],
        "final_target_check": report["final_target_check"],
        "before": report["before"],
        "after": report["after"],
        "speed_changed_cycles": report["speed_changed_cycles"],
        "first_changed": report["first_changed_cycles"][:3],
    }, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
