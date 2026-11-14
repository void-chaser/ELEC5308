"""Independent analyzer for one road-only Webots verification run.

The analyzer reads the raw per-cycle frames.jsonl, the run record written before the launch,
and the frozen tolerances file. It produces one PASS / FAIL / UNVERIFIED verdict per criterion
with the rows that support it. It never stitches records from different runs and never treats a
missing field as a pass.

Thresholds come only from the frozen criteria file. The boundary-entry check uses the analytic
crossing of the 5.0 m/s ceiling (11.8333 m for the declared constants) and one control period
of sampling tolerance. The 4.92 m/s crossing (11.5448 m) is not a valid 5.0 m/s entry
threshold; this analyzer deliberately exposes the crossing as an argument so a test can show
that 11.8104 m passes the correct threshold and fails the wrong one.

Usage:
    python examples/webots_demo/tools/analyze_road_only_run.py --run <dir> \
        --criteria examples/webots_demo/scenarios/road_only_closed_loop_tolerances.json \
        --json-out <dir>/analysis.json --markdown-out <dir>/analysis.md
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

SCHEMA = "road_only_analysis/v1"
PASS = "PASS"
FAIL = "FAIL"
UNVERIFIED = "UNVERIFIED"
NOT_APPLICABLE = "NOT_APPLICABLE"

FRONT_EXTENT_DEFAULT_M = 3.6775
BODY_HALF_WIDTH_M = 0.865
LANE_HALF_WIDTH_M = 1.75


def sha256_file(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def normalize_criteria(criteria: dict) -> dict:
    """Flatten the criteria groups so every check reads one consistent namespace.

    The frozen file keeps the human-readable grouping under "criteria"; the checks below
    address fields such as cruise, test_end_stop and visual_loss_stop directly.
    """
    flat = dict(criteria)
    groups = criteria.get("criteria")
    if isinstance(groups, dict):
        flat.update(groups)
    return flat


def load_frames(run_dir: Path) -> list[dict]:
    path = Path(run_dir) / "frames.jsonl"
    if not path.is_file():
        raise FileNotFoundError(f"no frames.jsonl under {run_dir}")
    rows = []
    with path.open(encoding="utf-8") as handle:
        for line_number, line in enumerate(handle, 1):
            line = line.strip()
            if not line:
                continue
            row = json.loads(line)
            if not isinstance(row, dict):
                raise TypeError(f"{path}:{line_number}: not an object")
            rows.append(row)
    return rows


def load_json(path: Path) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def _finite(value) -> bool:
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


def _value(row, key):
    return row.get(key)


def _status(passed, applicable=True):
    if not applicable:
        return NOT_APPLICABLE
    return PASS if passed else FAIL


def _wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _longest_run(indices, predicate):
    """Longest contiguous run of indices whose rows satisfy predicate."""
    best = []
    current = []
    for index in indices:
        if predicate(index):
            current.append(index)
        else:
            if len(current) > len(best):
                best = current
            current = []
    if len(current) > len(best):
        best = current
    return best


def _row_indices(rows):
    return list(range(len(rows)))


def cruise_indices(rows, min_speed, min_target=4.99):
    def ok(index):
        row = rows[index]
        return (_finite(row.get("speed_mps"))
                and float(row["speed_mps"]) >= min_speed
                and _finite(row.get("final_target_mps"))
                and float(row["final_target_mps"]) >= min_target)
    return _longest_run(_row_indices(rows), ok)


def _first_index(rows, start, predicate):
    for index in range(max(0, start), len(rows)):
        if predicate(rows[index]):
            return index
    return None


def _duration_s(rows, indices):
    if not indices:
        return 0.0
    return float(rows[indices[-1]]["t"]) - float(rows[indices[0]]["t"])


def check_provenance(record, rows, criteria_path, criteria, *, expected_kind=None):
    evidence = {}
    failures = []
    if not record:
        failures.append("run_record.json is missing")
    else:
        evidence["run_id"] = record.get("run_id")
        evidence["kind"] = record.get("kind")
        evidence["candidate_commit"] = record.get("candidate_commit")
        evidence["branch"] = record.get("branch")
        if expected_kind is not None and record.get("kind") != expected_kind:
            failures.append(f"run kind {record.get('kind')} != expected {expected_kind}")
        if record.get("schema") != "road_only_run_record/v1":
            failures.append("run record schema is not road_only_run_record/v1")
        if record.get("source_clean") is not True:
            failures.append("source tree was not recorded clean at launch")
        recorded_hash = (record.get("criteria") or {}).get("sha256")
        actual_hash = sha256_file(criteria_path)
        evidence["criteria_sha256_recorded"] = recorded_hash
        evidence["criteria_sha256_actual"] = actual_hash
        if recorded_hash != actual_hash:
            failures.append("criteria file hash does not match the run record")
    run_ids = {row.get("run_id") for row in rows}
    evidence["frame_run_ids"] = sorted(str(value) for value in run_ids)
    if len(run_ids) != 1:
        failures.append(f"frames contain {len(run_ids)} run ids")
    if record and rows and rows[0].get("run_id") != record.get("run_id"):
        failures.append("frames run id does not match the run record")
    evidence["frame_count"] = len(rows)
    evidence["criteria_schema"] = criteria.get("schema")
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": evidence,
    }


def check_continuity(rows, expected_dt, max_gap):
    failures = []
    if len(rows) < 2:
        return {"status": FAIL, "failures": ["fewer than two records"],
                "measured": {"records": len(rows)}}
    times = [float(row["t"]) for row in rows if _finite(row.get("t"))]
    if len(times) != len(rows):
        failures.append("a record has a non-finite t")
    non_monotonic = [(index, times[index - 1], times[index])
                     for index in range(1, len(times)) if times[index] <= times[index - 1]]
    if non_monotonic:
        failures.append(f"{len(non_monotonic)} non-increasing timestamps")
    steps = [times[index] - times[index - 1] for index in range(1, len(times))]
    bad_steps = [step for step in steps if abs(step - expected_dt) > 1e-6]
    if bad_steps:
        failures.append(f"{len(bad_steps)} steps differ from {expected_dt} s")
    gaps = [step for step in steps if step > max_gap]
    if gaps:
        failures.append(f"{len(gaps)} gaps exceed {max_gap} s")
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": {
            "records": len(rows),
            "t_first": times[0],
            "t_last": times[-1],
            "duration_s": round(times[-1] - times[0], 4),
            "non_monotonic": len(non_monotonic),
            "max_gap_s": round(max(steps), 6) if steps else None,
        },
    }


def check_control_target(rows, tolerance):
    failures = []
    checked = 0
    worst = 0.0
    for index, row in enumerate(rows):
        final = row.get("final_target_mps")
        planner = row.get("planner_target_mps")
        boundary = row.get("boundary_cap_mps")
        if not _finite(final) or not _finite(planner) or not _finite(boundary):
            failures.append({"row": index, "t": row.get("t"),
                             "reason": "target fields missing"})
            continue
        checked += 1
        expected = min(float(planner), float(boundary))
        difference = abs(float(final) - expected)
        worst = max(worst, difference)
        if difference > tolerance:
            failures.append({"row": index, "t": row.get("t"),
                             "final": final, "expected": expected,
                             "difference": difference})
        if _finite(row.get("speed_mps")) and float(final) < 0.0:
            failures.append({"row": index, "t": row.get("t"), "reason": "negative target"})
    return {
        "status": FAIL if failures else PASS,
        "failures": failures[:10],
        "failure_count": len(failures),
        "measured": {"rows_checked": checked, "max_difference_mps": worst},
    }


def check_cruise(rows, criteria):
    cruise = criteria["cruise"]
    indices = cruise_indices(rows, float(cruise["cruise_speed_min_mps"]),
                             float(criteria["speed_cap_mps"]) - 1e-3)
    if not indices:
        return {"status": FAIL, "failures": ["no cruise interval"],
                "measured": {}}
    duration = _duration_s(rows, indices)
    speeds = [float(rows[index]["speed_mps"]) for index in indices]
    failures = []
    if duration < float(cruise["cruise_min_duration_s"]):
        failures.append(f"cruise duration {duration:.2f} s < "
                        f"{cruise['cruise_min_duration_s']} s")
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": {
            "t_first": rows[indices[0]]["t"],
            "t_last": rows[indices[-1]]["t"],
            "duration_s": round(duration, 3),
            "speed_min_mps": min(speeds),
            "speed_max_mps": max(speeds),
            "rows": len(indices),
        },
    }


def boundary_entry_crossing(criteria, speed_mps=None):
    """Analytic front distance where the cap first falls below the ceiling."""
    speed = float(criteria["speed_cap_mps"] if speed_mps is None else speed_mps)
    return (float(criteria["stop_margin_m"])
            + speed * float(criteria["control_delay_s"])
            + speed * speed / (2.0 * float(criteria["comfort_decel_mps2"])))


def check_boundary_entry(rows, criteria, *, crossing_m=None, sample_tolerance_m=None,
                         cruise=None):
    if cruise is None:
        cruise = cruise_indices(rows, float(criteria["cruise"]["cruise_speed_min_mps"]),
                                float(criteria["speed_cap_mps"]) - 1e-3)
    start = cruise[0] if cruise else 0
    index = _first_index(rows, start, lambda row: row.get("reason") == "test_end_curve")
    if index is None:
        return {"status": FAIL, "failures": ["the boundary never lowered the target"],
                "measured": {}}
    crossing = (boundary_entry_crossing(criteria) if crossing_m is None
                else float(crossing_m))
    sample = (float(criteria["test_end_stop"]["boundary_entry_sample_tolerance_m"])
              if sample_tolerance_m is None else float(sample_tolerance_m))
    row = rows[index]
    front = row.get("front_remaining_m")
    if not _finite(front):
        return {"status": UNVERIFIED, "failures": ["front_remaining_m missing"],
                "measured": {"row": index}}
    front = float(front)
    failures = []
    if front > crossing + 1e-9:
        failures.append(f"boundary started early at front {front:.4f} > crossing {crossing:.4f}")
    if front < crossing - sample:
        failures.append(
            f"boundary started late at front {front:.4f} < crossing {crossing:.4f} - {sample:.4f}")
    first_brake = _first_index(rows, index, lambda item: (
        _finite(item.get("brake")) and float(item["brake"]) > 0.0))
    brake_row = rows[first_brake] if first_brake is not None else None
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": {
            "analytic_ceiling_crossing_m": round(crossing, 6),
            "sample_tolerance_m": sample,
            "entry_row": index,
            "entry_t": row.get("t"),
            "entry_y": row.get("y"),
            "entry_front_remaining_m": front,
            "entry_throttle": row.get("throttle"),
            "entry_brake": row.get("brake"),
            "entry_final_target_mps": row.get("final_target_mps"),
            "entry_boundary_cap_mps": row.get("boundary_cap_mps"),
            "first_actual_brake_t": None if brake_row is None else brake_row.get("t"),
            "first_actual_brake_y": None if brake_row is None else brake_row.get("y"),
            "first_actual_brake_value": None if brake_row is None else brake_row.get("brake"),
            "first_actual_brake_front_remaining_m": (
                None if brake_row is None else brake_row.get("front_remaining_m")),
        },
    }


def check_target_zero(rows, criteria, cruise=None):
    if cruise is None:
        cruise = cruise_indices(rows, float(criteria["cruise"]["cruise_speed_min_mps"]),
                                float(criteria["speed_cap_mps"]) - 1e-3)
    start = cruise[-1] if cruise else 0
    index = _first_index(rows, start, lambda row: (
        _finite(row.get("final_target_mps")) and float(row["final_target_mps"]) <= 1e-4))
    if index is None:
        return {"status": FAIL, "failures": ["final target never reached zero"],
                "measured": {}}
    row = rows[index]
    front = row.get("front_remaining_m")
    if not _finite(front):
        return {"status": UNVERIFIED, "failures": ["front_remaining_m missing"],
                "measured": {"row": index}}
    margin = float(criteria["stop_margin_m"])
    limit = float(criteria["test_end_stop"]["target_zero_margin_error_max_m"])
    error = abs(float(front) - margin)
    failures = [] if error <= limit else [
        f"|front {float(front):.4f} - margin {margin:.4f}| = {error:.4f} > {limit:.4f}"]
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": {
            "row": index,
            "t": row.get("t"),
            "y": row.get("y"),
            "front_remaining_m": float(front),
            "margin_m": margin,
            "margin_error_m": error,
            "speed_mps": row.get("speed_mps"),
            "reason": row.get("reason"),
        },
    }


def check_rest_hold(rows, criteria, hold_min_s=None):
    stop = criteria["test_end_stop"]
    hold_min_s = float(stop["hold_min_s"] if hold_min_s is None else hold_min_s)
    last = rows[-1]
    failures = []
    speeds = [float(row["speed_mps"]) for row in rows if _finite(row.get("speed_mps"))]
    fronts = [float(row["front_remaining_m"]) for row in rows
              if _finite(row.get("front_remaining_m"))]
    if len(speeds) != len(rows) or len(fronts) != len(rows):
        return {"status": UNVERIFIED,
                "failures": ["speed_mps or front_remaining_m missing"],
                "measured": {}}
    if min(fronts) <= 0.0:
        failures.append(f"front reached or passed the test end (min {min(fronts):.4f} m)")
    rest_speed = float(last["speed_mps"])
    if rest_speed > float(stop["speed_at_stop_max_mps"]):
        failures.append(f"rest speed {rest_speed:.3f} > {stop['speed_at_stop_max_mps']}")
    rest_front = float(last["front_remaining_m"])
    if rest_front < float(stop["rest_front_clearance_min_m"]):
        failures.append(f"rest front {rest_front:.4f} < {stop['rest_front_clearance_min_m']}")
    threshold = float(stop["speed_at_stop_max_mps"])
    moved = [index for index in range(1, len(rows))
             if float(rows[index]["speed_mps"]) > threshold]
    hold_start = (moved[-1] + 1) if moved else 0
    hold_s = float(rows[-1]["t"]) - float(rows[hold_start]["t"])
    if hold_s < hold_min_s:
        failures.append(f"hold {hold_s:.2f} s < {hold_min_s} s")
    restarts = [index for index in range(hold_start, len(rows))
                if float(rows[index]["speed_mps"]) > float(stop["restart_speed_max_mps"])]
    if restarts:
        failures.append(f"{len(restarts)} restarts above {stop['restart_speed_max_mps']} m/s")
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": {
            "rest_t": last.get("t"),
            "rest_y": last.get("y"),
            "rest_speed_mps": rest_speed,
            "rest_front_remaining_m": rest_front,
            "min_front_remaining_m": min(fronts),
            "hold_duration_s": round(hold_s, 3),
            "restarts": len(restarts),
        },
    }


def _require_lateral(rows):
    return all(_finite(row.get("lateral_error_m")) for row in rows)


def check_lateral(rows, criteria, *, window=None):
    if not _require_lateral(rows):
        return {"status": UNVERIFIED,
                "failures": ["lateral_error_m missing from one or more records"],
                "measured": {}}
    side = criteria["centred_follow"]
    indices = range(len(rows)) if window is None else window
    errors = [abs(float(rows[index]["lateral_error_m"])) for index in indices]
    if not errors:
        return {"status": UNVERIFIED, "failures": ["empty window"], "measured": {}}
    limit = float(side["lateral_error_max_m"])
    max_error = max(errors)
    body_inside = max_error + BODY_HALF_WIDTH_M < LANE_HALF_WIDTH_M
    failures = []
    if max_error > limit:
        failures.append(f"max |lateral| {max_error:.4f} > {limit}")
    if not body_inside:
        failures.append("body left the lane")
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": {
            "max_abs_lateral_error_m": max_error,
            "body_inside_lane": body_inside,
            "rows": len(errors),
        },
    }


def check_heading(rows, criteria, *, window=None):
    if not all(_finite(row.get("heading_error_rad")) for row in rows):
        return {"status": UNVERIFIED,
                "failures": ["heading_error_rad missing from one or more records"],
                "measured": {}}
    indices = range(len(rows)) if window is None else window
    errors_deg = [abs(math.degrees(float(rows[index]["heading_error_rad"])))
                  for index in indices]
    overall_deg = [abs(math.degrees(float(row["heading_error_rad"]))) for row in rows]
    max_deg = max(errors_deg)
    limit = float(criteria["centred_follow"]["heading_error_max_deg"])
    failures = [] if max_deg <= limit else [f"max |heading error| {max_deg:.2f} deg > {limit}"]
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": {
            "max_abs_heading_error_deg": round(max_deg, 3),
            "max_abs_heading_error_deg_overall": round(max(overall_deg), 3),
            "rows": len(errors_deg),
        },
    }


def check_logged_heading_consistency(rows):
    mismatches = []
    for index, row in enumerate(rows):
        heading = row.get("heading_rad")
        lane = row.get("lane_heading_rad")
        error = row.get("heading_error_rad")
        if not all(_finite(value) for value in (heading, lane, error)):
            mismatches.append({"row": index, "reason": "missing"})
            continue
        expected = _wrap(float(heading) - float(lane))
        if abs(expected - float(error)) > 1e-4:
            mismatches.append({"row": index, "expected": expected, "logged": error})
    return {
        "status": FAIL if mismatches else PASS,
        "failures": mismatches[:10],
        "measured": {"rows_checked": len(rows), "mismatches": len(mismatches)},
    }


def check_offset_convergence(rows, criteria, expected_offset_m):
    conv = criteria["offset_convergence"]
    if not _require_lateral(rows):
        return {"status": UNVERIFIED,
                "failures": ["lateral_error_m missing"], "measured": {}}
    lateral = [float(row["lateral_error_m"]) for row in rows]
    times = [float(row["t"]) for row in rows]
    expected_sign = 1.0 if expected_offset_m > 0 else -1.0
    initial = lateral[0]
    failures = []
    tolerance = float(conv["initial_offset_tolerance_m"])
    if abs(initial - expected_offset_m) > tolerance:
        failures.append(f"initial lateral {initial:.4f} is not the declared "
                        f"{expected_offset_m:.4f} (tolerance {tolerance})")
    limit = float(conv["converged_lateral_error_max_m"])
    entry = next((index for index, value in enumerate(lateral)
                  if abs(value) <= limit and times[index] <= float(conv["converged_within_s"])),
                 None)
    if entry is None:
        failures.append(f"lateral error did not enter +/-{limit} m within "
                        f"{conv['converged_within_s']} s")
    window = []
    if entry is not None:
        min_speed = float(conv["sustained_min_speed_mps"])
        index = entry
        while index < len(rows) and abs(lateral[index]) <= limit \
                and float(rows[index]["speed_mps"]) >= min_speed:
            window.append(index)
            index += 1
        if not window:
            failures.append("no sustained window after entry while driving")
        else:
            sustained = times[window[-1]] - times[window[0]]
            if sustained < float(conv["sustained_window_s"]):
                failures.append(f"sustained window {sustained:.2f} s < "
                                f"{conv['sustained_window_s']} s")
    max_abs = max(abs(value) for value in lateral)
    if max_abs + BODY_HALF_WIDTH_M >= LANE_HALF_WIDTH_M:
        failures.append("body left the lane during the offset run")
    model_pairs = [
        (float(row["model_lateral_offset_m"]), value)
        for row, value in zip(rows, lateral)
        if _finite(row.get("model_lateral_offset_m"))
    ]
    model_mismatch = None
    if model_pairs:
        model_mismatch = max(abs(model - value) for model, value in model_pairs)
        if model_mismatch > float(conv["model_vs_map_lateral_max_m"]):
            failures.append(f"model/map lateral disagreement {model_mismatch:.3f} m > "
                            f"{conv['model_vs_map_lateral_max_m']} m")
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": {
            "initial_lateral_error_m": initial,
            "expected_offset_m": expected_offset_m,
            "expected_sign": "left" if expected_sign > 0 else "right",
            "entry_t": None if entry is None else times[entry],
            "entry_lateral_m": None if entry is None else lateral[entry],
            "sustained_window_s": (
                None if not window else round(times[window[-1]] - times[window[0]], 3)),
            "window_rows": len(window),
            "max_abs_lateral_error_m": max_abs,
            "model_vs_map_max_difference_m": model_mismatch,
            "model_vs_map_rows": len(model_pairs),
            "entry_path_source": None if entry is None else rows[entry].get("path_source"),
        },
    }


def check_offset_persistence(rows, criteria, window_end_t):
    """Apply the frozen 0.1 m band after the declared sustained window, up to braking.

    The frozen convergence check asks for entry within 10 s plus a 3 s sustained window.
    That window can pass while the vehicle is still crossing the band and then settles
    outside it. This check reports the same frozen band over the remaining driving phase,
    so a transient crossing is not presented as steady convergence. It is a stricter
    reading of the same criterion, not a relaxed threshold.
    """
    conv = criteria["offset_convergence"]
    limit = float(conv["converged_lateral_error_max_m"])
    if not _require_lateral(rows):
        return {"status": UNVERIFIED, "failures": ["lateral_error_m missing"],
                "measured": {}}
    braking = next((row["t"] for row in rows if row.get("reason") == "test_end_curve"), None)
    if braking is not None and float(window_end_t) >= float(braking) - 1e-9:
        # The declared sustained window already covers every remaining normal-driving cycle
        # before the test-end braking starts. There is no post-window driving phase to check;
        # the band was held through the end of normal driving.
        return {
            "status": PASS,
            "failures": [],
            "measured": {
                "window_end_t": window_end_t,
                "braking_start_t": braking,
                "note": "the sustained window covers the remaining normal-driving phase",
                "band_m": limit,
            },
        }
    indices = [index for index, row in enumerate(rows)
               if float(row["t"]) > float(window_end_t) + 1e-9
               and (braking is None or float(row["t"]) < float(braking))]
    if not indices:
        return {"status": UNVERIFIED, "failures": ["no driving phase after the window"],
                "measured": {}}
    errors = [abs(float(rows[index]["lateral_error_m"])) for index in indices]
    max_error = max(errors)
    outside = [index for index in indices
               if abs(float(rows[index]["lateral_error_m"])) > limit]
    failures = [] if max_error <= limit else [(
        f"|lateral| left the {limit} m band after the sustained window "
        f"(max {max_error:.4f} m on {len(outside)} cycles)")]
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": {
            "window_end_t": window_end_t,
            "braking_start_t": braking,
            "rows": len(indices),
            "max_abs_lateral_error_m": round(max_error, 4),
            "cycles_outside_band": len(outside),
            "band_m": limit,
        },
    }


def check_vision_loss(rows, criteria):
    stage = criteria["visual_loss_stop"]
    failures = []
    trigger = next((index for index, row in enumerate(rows)
                    if row.get("vision_fault_active") is True), None)
    if trigger is None:
        return {"status": FAIL, "failures": ["the vision fault never triggered"],
                "measured": {}}
    before = rows[:trigger]
    before_active = any(row.get("vision_fault_active") is True for row in before)
    if before_active:
        failures.append("the fault was already active before the detected trigger")
    row = rows[trigger]
    speed = row.get("speed_mps")
    front = row.get("front_remaining_m")
    age = row.get("perception_age_s")
    for name, value in (("speed_mps", speed), ("front_remaining_m", front),
                        ("perception_age_s", age)):
        if not _finite(value):
            return {"status": UNVERIFIED, "failures": [f"{name} missing at trigger"],
                    "measured": {"trigger_row": trigger}}
    if float(speed) < float(stage["trigger_min_speed_mps"]):
        failures.append(f"trigger speed {speed} < {stage['trigger_min_speed_mps']}")
    if float(front) < float(stage["trigger_min_front_remaining_m"]):
        failures.append(f"trigger front {front} < {stage['trigger_min_front_remaining_m']}")
    if not (0.0 <= float(age) <= float(stage["trigger_max_perception_age_s"])):
        failures.append(f"trigger perception age {age} outside the fresh range")
    if float(row.get("final_target_mps", -1.0)) <= float(stage["trigger_min_target_mps"]):
        failures.append("the target was already at or near zero at the trigger")
    if row.get("emergency_stop") is not False:
        failures.append("the trigger cycle was an emergency stop")
    if row.get("vision_valid") is not False:
        failures.append("the planner still considered the lane valid at the trigger")
    if row.get("path_source") != "none":
        failures.append(f"path_source at trigger is {row.get('path_source')}, expected none")
    if row.get("stop_cause") != "vision_unavailable":
        failures.append(f"stop_cause at trigger is {row.get('stop_cause')}")

    after = rows[trigger:]
    boundary_causes = [index for index, item in enumerate(after)
                       if str(item.get("reason") or "").startswith("test_end_")]
    if boundary_causes:
        failures.append(f"the boundary was the limiting reason on {len(boundary_causes)} cycles")
    boundary_limited = []
    for index, item in enumerate(after):
        planner = item.get("planner_target_mps")
        boundary = item.get("boundary_cap_mps")
        if _finite(planner) and _finite(boundary) and float(boundary) < float(planner) - 1e-9:
            boundary_limited.append(trigger + index)
    if boundary_limited:
        failures.append(f"boundary cap limited the target on {len(boundary_limited)} cycles")
    emergency = [index for index, item in enumerate(after) if item.get("emergency_stop") is not False]
    if emergency:
        failures.append(f"emergency stop on {len(emergency)} cycles after the fault")
    ages = [float(item["perception_age_s"]) for item in after
            if _finite(item.get("perception_age_s"))]
    if len(ages) != len(after):
        failures.append("perception_age_s missing after the trigger")
    max_age = max(ages) if ages else None
    if max_age is not None and max_age > float(stage["max_perception_age_s"]):
        failures.append(f"perception age {max_age:.3f} s exceeded the freshness limit")
    fallback = [index for index, item in enumerate(after)
                if item.get("path_source") in ("navigation_waypoints", "navigation_position",
                                               "fallback_line")]
    if fallback:
        failures.append(f"map or line fallback took over on {len(fallback)} cycles")
    if any(item.get("vision_valid") is True for item in after):
        failures.append("vision became valid again during the stop")

    last = rows[-1]
    if not _finite(last.get("speed_mps")):
        return {"status": UNVERIFIED, "failures": ["rest speed missing"], "measured": {}}
    if float(last["speed_mps"]) > float(stage["rest_speed_max_mps"]):
        failures.append(f"rest speed {last['speed_mps']} > {stage['rest_speed_max_mps']}")
    stop_s = float(last["t"]) - float(row["t"])
    stop_displacement = float(last["y"]) - float(row["y"])
    model_distance = (float(speed) * float(criteria["control_delay_s"])
                      + float(speed) ** 2 / (2.0 * float(criteria["comfort_decel_mps2"])))
    allowed = model_distance + float(stage["stop_distance_allowance_m"])
    if stop_displacement < 0.0:
        failures.append("the reference point moved backwards during the stop")
    if stop_displacement > allowed:
        failures.append(f"stop displacement {stop_displacement:.3f} m > "
                        f"model {model_distance:.3f} + {stage['stop_distance_allowance_m']} m")
    front_extent = float(criteria.get("front_extent_m", FRONT_EXTENT_DEFAULT_M))
    path_end = row.get("model_path_end")
    front_remaining_to_path_end = None
    if isinstance(path_end, (list, tuple)) and len(path_end) >= 2:
        front_remaining_to_path_end = float(path_end[1]) - (float(last["y"]) + front_extent)
        if front_remaining_to_path_end < 0.0:
            failures.append("the vehicle front passed the last valid path end")
    threshold = float(stage["rest_speed_max_mps"])
    moved = [index for index in range(1, len(rows))
             if _finite(rows[index].get("speed_mps"))
             and float(rows[index]["speed_mps"]) > threshold]
    hold_start = (moved[-1] + 1) if moved else 0
    hold_s = float(rows[-1]["t"]) - float(rows[hold_start]["t"])
    if hold_s < float(stage["hold_min_s"]):
        failures.append(f"hold {hold_s:.2f} s < {stage['hold_min_s']} s")
    return {
        "status": FAIL if failures else PASS,
        "failures": failures,
        "measured": {
            "trigger_row": trigger,
            "trigger_t": row.get("t"),
            "trigger_y": row.get("y"),
            "trigger_speed_mps": speed,
            "trigger_front_remaining_m": front,
            "trigger_perception_age_s": age,
            "trigger_final_target_mps": row.get("final_target_mps"),
            "trigger_planner_target_mps": row.get("planner_target_mps"),
            "trigger_boundary_cap_mps": row.get("boundary_cap_mps"),
            "trigger_throttle": row.get("throttle"),
            "trigger_brake": row.get("brake"),
            "trigger_emergency_stop": row.get("emergency_stop"),
            "usable_forward_m": row.get("path_forward_m"),
            "vision_target_mps": row.get("vision_target_mps"),
            "model_path_end": path_end,
            "rest_t": last.get("t"),
            "rest_y": last.get("y"),
            "stop_duration_s": round(stop_s, 3),
            "stop_displacement_m": round(stop_displacement, 4),
            "model_stop_distance_m": round(model_distance, 4),
            "allowed_stop_distance_m": round(allowed, 4),
            "front_remaining_to_path_end_m": (None if front_remaining_to_path_end is None
                                              else round(front_remaining_to_path_end, 4)),
            "max_perception_age_s": max_age,
            "hold_duration_s": round(hold_s, 3),
        },
    }


def analyze_rows(rows, *, kind, criteria, record=None, criteria_path=None):
    criteria = normalize_criteria(criteria)
    checks = {}
    checks["provenance"] = check_provenance(
        record, rows, criteria_path, criteria, expected_kind=kind) if criteria_path else {
        "status": UNVERIFIED, "failures": ["no criteria path"], "measured": {}}
    checks["continuity"] = check_continuity(
        rows, float(criteria["control_period_s"]), float(criteria["max_gap_s"]))
    checks["control_target"] = check_control_target(
        rows, float(criteria["control_target_tolerance_mps"]))
    checks["cruise"] = check_cruise(rows, criteria)

    cruise = cruise_indices(rows, float(criteria["cruise"]["cruise_speed_min_mps"]),
                            float(criteria["speed_cap_mps"]) - 1e-3)
    if kind == "vision_loss":
        checks["boundary_entry"] = {
            "status": NOT_APPLICABLE,
            "failures": [],
            "measured": {"reason": "the boundary must not be the limiting factor"},
        }
        checks["target_zero"] = {
            "status": NOT_APPLICABLE,
            "failures": [],
            "measured": {"reason": "the vision-loss policy owns this stop"},
        }
    else:
        checks["boundary_entry"] = check_boundary_entry(rows, criteria, cruise=cruise)
        checks["target_zero"] = check_target_zero(rows, criteria, cruise=cruise)

    checks["rest_hold"] = check_rest_hold(
        rows, criteria,
        hold_min_s=(float(criteria["visual_loss_stop"]["hold_min_s"])
                    if kind == "vision_loss" else None))
    checks["heading_log_consistency"] = check_logged_heading_consistency(rows)

    if kind in ("offset_left", "offset_right"):
        expected = (float(criteria["offset_convergence"]["initial_offset_m"])
                    if kind == "offset_left"
                    else -float(criteria["offset_convergence"]["initial_offset_m"]))
        checks["offset_convergence"] = check_offset_convergence(rows, criteria, expected)
        window = None
        conv = checks["offset_convergence"]["measured"]
        if conv.get("entry_t") is not None and conv.get("sustained_window_s"):
            entry_t = conv["entry_t"]
            end_t = entry_t + conv["sustained_window_s"]
            window = [index for index, row in enumerate(rows)
                      if entry_t <= float(row["t"]) <= end_t + 1e-9]
            checks["offset_persistence"] = check_offset_persistence(rows, criteria, end_t)
        else:
            checks["offset_persistence"] = {
                "status": UNVERIFIED,
                "failures": ["no sustained convergence window to extend"],
                "measured": {},
            }
        checks["heading"] = check_heading(rows, criteria, window=window)
        checks["lateral"] = check_lateral(rows, criteria, window=cruise or None)
    elif kind == "vision_loss":
        checks["vision_loss"] = check_vision_loss(rows, criteria)
        checks["heading"] = check_heading(rows, criteria, window=cruise or None)
        checks["lateral"] = check_lateral(rows, criteria, window=cruise or None)
    else:
        checks["heading"] = check_heading(rows, criteria, window=cruise or None)
        checks["lateral"] = check_lateral(rows, criteria, window=cruise or None)

    causes = {}
    for row in rows:
        cause = row.get("stop_cause")
        causes[str(cause)] = causes.get(str(cause), 0) + 1

    statuses = [check["status"] for check in checks.values()]
    if FAIL in statuses:
        overall = FAIL
    elif UNVERIFIED in statuses:
        overall = UNVERIFIED
    else:
        overall = PASS
    return {
        "schema": SCHEMA,
        "run_id": rows[0].get("run_id") if rows else None,
        "kind": kind,
        "checks": checks,
        "stop_cause_counts": causes,
        "operator_stop_input": "not implemented in this controller",
        "overall": overall,
    }


def analyze_run(run_dir, criteria_path, kind=None):
    run_dir = Path(run_dir)
    criteria_path = Path(criteria_path)
    criteria = load_json(criteria_path)
    rows = load_frames(run_dir)
    record_path = run_dir / "run_record.json"
    record = load_json(record_path) if record_path.is_file() else None
    if kind is None:
        kind = (record or {}).get("kind")
    if kind is None:
        raise ValueError("run kind is not in run_record.json; pass --kind")
    result = analyze_rows(rows, kind=kind, criteria=criteria, record=record,
                          criteria_path=criteria_path)
    result["run_dir"] = str(run_dir)
    result["criteria"] = {
        "path": str(criteria_path),
        "sha256": sha256_file(criteria_path),
        "schema": criteria.get("schema"),
    }
    return result


def render_markdown(result) -> str:
    lines = [f"# Road-only run analysis: {result.get('run_id')}", ""]
    lines.append(f"- kind: {result.get('kind')}")
    lines.append(f"- overall: **{result.get('overall')}**")
    lines.append(f"- run dir: {result.get('run_dir')}")
    lines.append(f"- criteria sha256: {result.get('criteria', {}).get('sha256')}")
    lines.append("")
    lines.append("| check | status | measured |")
    lines.append("| --- | --- | --- |")
    for name, check in result.get("checks", {}).items():
        measured = json.dumps(check.get("measured", {}), sort_keys=True)
        lines.append(f"| {name} | {check.get('status')} | {measured} |")
        for failure in check.get("failures", [])[:3]:
            lines.append(f"|  |  | {failure} |")
    lines.append("")
    lines.append(f"stop_cause counts: {json.dumps(result.get('stop_cause_counts', {}))}")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", required=True, type=Path)
    parser.add_argument("--criteria", required=True, type=Path)
    parser.add_argument("--kind", default=None,
                        choices=["centred", "offset_left", "offset_right", "vision_loss"])
    parser.add_argument("--json-out", type=Path, default=None)
    parser.add_argument("--markdown-out", type=Path, default=None)
    args = parser.parse_args(argv)
    result = analyze_run(args.run, args.criteria, args.kind)
    text = json.dumps(result, indent=2, sort_keys=True)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(text + "\n", encoding="utf-8")
    if args.markdown_out:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(render_markdown(result), encoding="utf-8")
    print(text)
    return 0 if result["overall"] in (PASS, NOT_APPLICABLE) else 1


if __name__ == "__main__":
    raise SystemExit(main())
