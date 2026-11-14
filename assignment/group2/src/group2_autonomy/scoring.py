"""Evidence-based, observer-only scoring for the Webots autonomy pipeline.

This module never changes a path or a control command. Missing measurements remain
unscored; a final score is available only when the complete rubric is measured.
"""

from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path
from typing import Any

RUBRIC_VERSION = "group2-waypoint-v1"


@dataclass(frozen=True)
class Metric:
    key: str
    group: str
    label: str
    weight: float
    zero_at: float
    full_at: float
    unit: str = "ratio"


# The weights retain the agreed 60 module / 40 closed-loop split.
RUBRIC: tuple[Metric, ...] = (
    Metric("pedestrian_f1", "perception", "行人检测 F1", 5, .50, .85),
    Metric("vehicle_f1", "perception", "车辆检测 F1", 3, .50, .85),
    Metric("near_object_recall", "perception", "30 m 内目标召回率", 2, .60, .95),
    Metric("lane_error_p95_m", "perception", "车道中心横向误差 P95", 4, 1.5, .4, "m"),
    Metric("drivable_iou", "perception", "可行驶区域 IoU", 2, .40, .75),
    Metric("lane_availability", "perception", "车道有效输出率", 2, .50, .90),
    Metric("hazard_recall", "perception", "危险目标召回率", 3, .60, .95),
    Metric("hazard_precision", "perception", "危险目标精确率", 1, .50, .85),
    Metric("distance_median_error_m", "perception", "目标距离绝对误差中位数", 2, 6, 2, "m"),
    Metric("light_state_f1", "perception", "红绿灯状态平均 F1", 3, .50, .90),
    Metric("sign_f1", "perception", "交通标志平均 F1", 2, .50, .85),
    Metric("stop_line_f1", "perception", "停止线检测 F1", 2, .50, .85),
    Metric("tracking_continuity", "perception", "目标 ID 连续率", 2, .70, .98),
    Metric("route_validity_rate", "navigation", "合法路线与可达性判断", 2, .50, .95),
    Metric("current_pose_start_rate", "navigation", "从当前车位起算路线", 1, .50, .95),
    Metric("waypoint_geometry_rate", "navigation", "waypoint 顺序与方向", 1, .50, .95),
    Metric("navigation_bridge_rate", "navigation", "GO/STOP 与局部路径交接", 2, .50, .95),
    Metric("curve_speed_compliance", "planning", "弯道安全速度符合率", 3, .60, .95),
    Metric("hazard_signal_response", "planning", "危险目标与信号响应率", 3, .60, .95),
    Metric("lane_change_decision", "planning", "换道安全决策率", 3, .50, .90),
    Metric("lateral_error_p95_m", "control", "路径横向误差 P95", 5, 1.5, .5, "m"),
    Metric("speed_error_p95_mps", "control", "稳定阶段速度误差 P95", 3, 4, 1, "m/s"),
    Metric("steering_rate_p95_per_s", "control", "转向变化率 P95", 2, 2, .5, "1/s"),
    Metric("cycle_time_ratio_p95", "runtime", "计算耗时相对仿真步长 P95", 2, 2, 1, "ratio"),
    Metric("collision_free_rate", "closed_loop", "无碰撞场景率", 10, .50, 1),
    Metric("onroad_distance_rate", "closed_loop", "道路内行驶距离比例", 4, .90, .995),
    Metric("near_miss_free_rate", "closed_loop", "无近失碰撞场景率", 4, .50, 1),
    Metric("checkpoint_pass_rate", "closed_loop", "按序通过关键 waypoint", 4, .50, .95),
    Metric("correct_turn_rate", "closed_loop", "路口正确出口率", 2, .50, .95),
    Metric("arrival_rate", "closed_loop", "终点到达率", 2, .50, .95),
    Metric("red_light_compliance", "closed_loop", "红灯遵守率", 3, .50, 1),
    Metric("stop_sign_compliance", "closed_loop", "停车标志遵守率", 2, .50, 1),
    Metric("speed_limit_compliance", "closed_loop", "限速遵守率", 1, .50, 1),
    Metric("lateral_accel_p95_mps2", "closed_loop", "横向加速度 P95", 2, 6.4, 3.2, "m/s^2"),
    Metric("longitudinal_jerk_p95_mps3", "closed_loop", "纵向冲击 P95", 1, 8, 3, "m/s^3"),
    Metric("duration_ratio", "closed_loop", "实际用时相对参考用时", 3, 2, 1.3, "ratio"),
    Metric("reliable_run_rate", "closed_loop", "无崩溃超时完成率", 2, .80, 1),
)

assert sum(item.weight for item in RUBRIC) == 100
assert sum(item.weight for item in RUBRIC if item.group == "closed_loop") == 40


def _number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def score_measurements(
    measurements: Mapping[str, Any],
    *,
    safety_events: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Score measured metrics; never treat absent evidence as a successful test."""
    known = {item.key for item in RUBRIC}
    unknown = set(measurements) - known
    if unknown:
        raise ValueError(f"Unknown metrics: {', '.join(sorted(unknown))}")
    entries: list[dict[str, Any]] = []
    verified_score = 0.0
    verified_weight = 0.0
    for metric in RUBRIC:
        observation = measurements.get(metric.key)
        if observation is None:
            entries.append({"key": metric.key, "group": metric.group,
                            "label": metric.label, "weight": metric.weight,
                            "zero_at": metric.zero_at, "full_at": metric.full_at,
                            "unit": metric.unit, "status": "pending", "score": None})
            continue
        if not isinstance(observation, Mapping):
            raise TypeError(f"{metric.key} requires value and evidence_source")
        value = _number(observation.get("value"), metric.key)
        source = observation.get("evidence_source")
        if not isinstance(source, str) or not source.strip():
            raise ValueError(f"{metric.key} requires a non-empty evidence_source")
        if metric.unit == "ratio":
            if value < 0:
                raise ValueError(f"{metric.key} must be non-negative")
            if metric.key not in {"cycle_time_ratio_p95", "duration_ratio"} and value > 1:
                raise ValueError(f"{metric.key} must be in [0, 1]")
        if metric.unit != "ratio" and value < 0:
            raise ValueError(f"{metric.key} must be non-negative")
        fraction = (value - metric.zero_at) / (metric.full_at - metric.zero_at)
        points = metric.weight * max(0.0, min(1.0, fraction))
        verified_score += points
        verified_weight += metric.weight
        entries.append({"key": metric.key, "group": metric.group,
                        "label": metric.label, "weight": metric.weight,
                        "status": "measured", "value": value,
                        "zero_at": metric.zero_at, "full_at": metric.full_at,
                        "unit": metric.unit, "evidence_source": source,
                        "score": round(points, 4)})

    gate: str = "pending"
    if safety_events is not None:
        required = ("pedestrian_collisions", "serious_collisions", "red_light_violations")
        if all(key in safety_events for key in required):
            counts = [_number(safety_events[key], key) for key in required]
            if any(value < 0 or not value.is_integer() for value in counts):
                raise ValueError("Safety event counts must be non-negative integers")
            gate = "failed" if any(counts) else "passed"

    complete = verified_weight == 100 and gate != "pending"
    final_score = round(verified_score, 2) if complete else None
    return {
        "rubric_version": RUBRIC_VERSION,
        "verified_score": round(verified_score, 2),
        "verified_weight": verified_weight,
        "pending_weight": 100 - verified_weight,
        "final_score": final_score,
        "safety_gate": gate,
        "passed": (final_score >= 80 and gate == "passed") if complete else None,
        "metrics": entries,
    }


def _f1(counts: Mapping[str, Any]) -> float | None:
    tp = counts.get("tp", 0)
    fp = counts.get("fp", 0)
    fn = counts.get("fn", 0)
    if tp + fp + fn == 0:
        return None
    return 2 * tp / (2 * tp + fp + fn)


def measurements_from_perception(report: Mapping[str, Any], source: str) -> dict[str, dict]:
    """Reuse labelled-frame counts; do not infer unmeasured geometry or traffic accuracy."""
    if not report.get("labelled_frames"):
        return {}
    result = {}
    for cls, key in (("pedestrian", "pedestrian_f1"), ("vehicle", "vehicle_f1")):
        counts = report.get("per_class", {}).get(cls)
        if counts is not None:
            value = _f1(counts)
            if value is not None:
                result[key] = {"value": value, "evidence_source": source}
    if report.get("hazard_labelled_frames"):
        counts = report["hazards"]
        for metric, field in (("hazard_recall", "recall"),
                              ("hazard_precision", "precision")):
            value = counts.get(field)
            if value is None and counts.get("fn", 0):
                # No predictions against labelled hazards is a failure, not
                # missing evidence.
                value = 0.0
            if value is not None:
                result[metric] = {"value": value, "evidence_source": source}
    return result


def _mean(values: Sequence[float]) -> float:
    return sum(values) / len(values)


def _p95(values: Sequence[float]) -> float:
    ordered = sorted(values)
    at = .95 * (len(ordered) - 1)
    low = math.floor(at)
    high = math.ceil(at)
    return ordered[low] + (at - low) * (ordered[high] - ordered[low])


def measurements_from_runs(runs: Sequence[Mapping[str, Any]], source: str) -> dict[str, dict]:
    """Derive closed-loop metrics from independent, scenario-level ground truth.

    A field missing from any run makes that metric pending. Event opportunities
    (such as red-light approaches) may be zero in a run; at least one is required
    over the test set to claim a compliance score.
    """
    if not runs:
        return {}
    output: dict[str, dict] = {}

    def put(key: str, values: list[float]) -> None:
        if len(values) == len(runs):
            output[key] = {"value": _mean(values), "evidence_source": source}

    simple = {
        "collision_free_rate": ("collision_count", lambda x: float(x == 0)),
        "near_miss_free_rate": ("near_miss_count", lambda x: float(x == 0)),
        "arrival_rate": ("arrived", lambda x: float(x)),
        "reliable_run_rate": ("program_completed", lambda x: float(x)),
    }
    for key, (field, transform) in simple.items():
        if all(field in run for run in runs):
            values = []
            for run in runs:
                value = run[field]
                if isinstance(value, bool) and field.endswith("_count"):
                    raise ValueError(f"{field} must be a non-negative count")
                if field.endswith("_count"):
                    count = _number(value, field)
                    if count < 0 or not count.is_integer():
                        raise ValueError(f"{field} must be a non-negative integer")
                if field in {"arrived", "program_completed"} and not isinstance(value, bool):
                    raise ValueError(f"{field} must be boolean")
                values.append(transform(value))
            put(key, values)

    if all("distance_m" in run and "onroad_distance_m" in run for run in runs):
        rates = []
        for run in runs:
            total = _number(run["distance_m"], "distance_m")
            onroad = _number(run["onroad_distance_m"], "onroad_distance_m")
            if total <= 0 or not 0 <= onroad <= total:
                raise ValueError("Require 0 <= onroad_distance_m <= positive distance_m")
            rates.append(onroad / total)
        put("onroad_distance_rate", rates)

    for key, passed, total in (
        ("checkpoint_pass_rate", "checkpoints_passed", "checkpoints_total"),
        ("correct_turn_rate", "turns_correct", "turns_total"),
    ):
        if all(passed in run and total in run for run in runs):
            rates = []
            for run in runs:
                n = _number(run[total], total)
                k = _number(run[passed], passed)
                if n < 0 or k < 0 or k > n or not n.is_integer() or not k.is_integer():
                    raise ValueError(f"Invalid {passed}/{total}")
                if n:
                    rates.append(k / n)
            if rates:
                output[key] = {"value": _mean(rates), "evidence_source": source}

    for key, name in (
        ("red_light_compliance", "red_light"),
        ("stop_sign_compliance", "stop_sign"),
        ("speed_limit_compliance", "speed_limit"),
    ):
        total, violations = f"{name}_events", f"{name}_violations"
        if all(total in run and violations in run for run in runs):
            rates = []
            for run in runs:
                n = _number(run[total], total)
                k = _number(run[violations], violations)
                if n < 0 or k < 0 or k > n or not n.is_integer() or not k.is_integer():
                    raise ValueError(f"Invalid {violations}/{total}")
                if n:
                    rates.append(1 - k / n)
            if rates:
                output[key] = {"value": _mean(rates), "evidence_source": source}

    for key, field in (
        ("lateral_accel_p95_mps2", "lateral_accel_mps2"),
        ("longitudinal_jerk_p95_mps3", "longitudinal_jerk_mps3"),
        ("cycle_time_ratio_p95", "cycle_time_ratios"),
    ):
        if all(field in run and run[field] for run in runs):
            values = []
            for run in runs:
                samples = [_number(value, field) for value in run[field]]
                if any(value < 0 for value in samples):
                    raise ValueError(f"{field} requires non-negative magnitudes")
                values.append(_p95(samples))
            put(key, values)

    if all("duration_s" in run and "reference_duration_s" in run
           and "arrived" in run for run in runs):
        rates = []
        for run in runs:
            actual = _number(run["duration_s"], "duration_s")
            reference = _number(run["reference_duration_s"], "reference_duration_s")
            if actual <= 0 or reference <= 0:
                raise ValueError("Durations must be positive")
            if not isinstance(run["arrived"], bool):
                raise TypeError("arrived must be boolean")
            rates.append(actual / reference if run["arrived"] else max(2.0, actual / reference))
        put("duration_ratio", rates)
    return output


def measurements_from_traces(
    traces: Sequence[Sequence[Mapping[str, Any]]], source: str, *, step_ms: float
) -> dict[str, dict]:
    """Score control/runtime signals from passive traces, one trace per episode."""
    step = _number(step_ms, "step_ms")
    if step <= 0:
        raise ValueError("step_ms must be positive")
    if not traces or any(not trace for trace in traces):
        return {}
    episode_values: dict[str, list[float]] = {}
    keys = (
        "speed_error_p95_mps", "steering_rate_p95_per_s",
        "cycle_time_ratio_p95", "lateral_accel_p95_mps2",
        "longitudinal_jerk_p95_mps3",
    )
    for trace in traces:
        speed_errors: list[float] = []
        steering_rates: list[float] = []
        cycle_ratios: list[float] = []
        lateral_accels: list[float] = []
        jerks: list[float] = []
        previous: Mapping[str, Any] | None = None
        previous_accel: float | None = None
        previous_dt: float | None = None
        stable_target: float | None = None
        stable_since: float | None = None
        for row in trace:
            timestamp = _number(row["timestamp"], "timestamp")
            speed = _number(row["speed_mps"], "speed_mps")
            target = _number(row["target_speed_mps"], "target_speed_mps")
            steering = _number(row["steering"], "steering")
            yaw_rate = _number(row["yaw_rate_rad_s"], "yaw_rate_rad_s")
            cycle = _number(row["cycle_ms"], "cycle_ms")
            if speed < 0 or target < 0 or cycle < 0:
                raise ValueError("Speed, target speed and cycle time must be non-negative")
            if not -1 <= steering <= 1:
                raise ValueError("steering must be normalized to [-1, 1]")
            cycle_ratios.append(cycle / step)
            lateral_accels.append(abs(speed * yaw_rate))
            if stable_target is None or abs(target - stable_target) > .5:
                stable_target = target
                stable_since = timestamp
            if previous is not None:
                dt = timestamp - _number(previous["timestamp"], "timestamp")
                if dt <= 0:
                    raise ValueError("Trace timestamps must increase strictly")
                previous_speed = _number(previous["speed_mps"], "speed_mps")
                previous_steering = _number(previous["steering"], "steering")
                steering_rates.append(abs(steering - previous_steering) / dt)
                accel = (speed - previous_speed) / dt
                if previous_accel is not None and previous_dt is not None:
                    jerks.append(abs(accel - previous_accel) / ((dt + previous_dt) / 2))
                previous_accel, previous_dt = accel, dt
            if stable_since is not None and timestamp - stable_since >= 1.0:
                speed_errors.append(abs(speed - target))
            previous = row
        samples = {
            "speed_error_p95_mps": speed_errors,
            "steering_rate_p95_per_s": steering_rates,
            "cycle_time_ratio_p95": cycle_ratios,
            "lateral_accel_p95_mps2": lateral_accels,
            "longitudinal_jerk_p95_mps3": jerks,
        }
        for key in keys:
            if samples[key]:
                episode_values.setdefault(key, []).append(_p95(samples[key]))
    return {
        key: {"value": _mean(episode_values[key]), "evidence_source": source}
        for key in keys
        if len(episode_values.get(key, ())) == len(traces)
    }


def _xy(value: Any, name: str) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f"{name} must be an [x, y] pair")
    return _number(value[0], f"{name}[0]"), _number(value[1], f"{name}[1]")


def _point_matches(row: Mapping[str, Any], point: Mapping[str, Any], name: str) -> bool:
    x, y = _xy(row.get("position_m"), "trace position_m")
    px, py = _xy(point.get("position_m"), f"{name} position_m")
    radius = _number(point.get("radius_m", 3.0), f"{name} radius_m")
    if radius <= 0:
        raise ValueError(f"{name} radius_m must be positive")
    if math.hypot(x - px, y - py) > radius:
        return False
    if "heading_rad" in point:
        expected = _number(point["heading_rad"], f"{name} heading_rad")
        tolerance = _number(point.get("heading_tolerance_rad", .5),
                            f"{name} heading_tolerance_rad")
        if not 0 < tolerance <= math.pi:
            raise ValueError(f"{name} heading_tolerance_rad must be in (0, pi]")
        heading = _number(row.get("heading_rad"), "trace heading_rad")
        difference = math.atan2(math.sin(heading - expected),
                                math.cos(heading - expected))
        if abs(difference) > tolerance:
            return False
    if "max_speed_mps" in point:
        limit = _number(point["max_speed_mps"], f"{name} max_speed_mps")
        speed = _number(row.get("speed_mps"), "trace speed_mps")
        if limit < 0 or speed < 0:
            raise ValueError(f"{name} speed limit and trace speed must be non-negative")
        if speed > limit:
            return False
    return True


def _distance_to_polyline(x: float, y: float,
                          points: Sequence[tuple[float, float]]) -> float:
    distances = []
    for (ax, ay), (bx, by) in pairwise(points):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        fraction = max(0.0, min(1.0,
                                ((x - ax) * dx + (y - ay) * dy) / length_sq)) if length_sq else 0.0
        distances.append(math.hypot(x - (ax + fraction * dx),
                                    y - (ay + fraction * dy)))
    return min(distances)


def measurements_from_waypoint_cases(
    traces: Sequence[Sequence[Mapping[str, Any]]],
    cases: Sequence[Mapping[str, Any]],
    source: str,
) -> tuple[dict[str, dict], list[dict[str, Any]]]:
    """Judge fixed Webots checkpoints from ego traces, independent of the planned route.

    A case must be frozen before a run. Trace waypoints are deliberately not used
    as ground truth; cases describe map positions and permitted approach headings.
    """
    if not cases or len(cases) != len(traces):
        raise ValueError("Provide one waypoint case for each nonempty trace")
    runs: list[dict[str, Any]] = []
    details: list[dict[str, Any]] = []
    lateral_errors: list[float] = []
    have_all_references = True
    for trace, case in zip(traces, cases):
        if not isinstance(case, Mapping):
            raise TypeError("Each waypoint case must be a JSON object")
        scenario_id = case.get("scenario_id")
        if not isinstance(scenario_id, str) or not scenario_id.strip():
            raise ValueError("Each waypoint case needs a scenario_id")
        checkpoints = case.get("checkpoints")
        goal = case.get("goal")
        if not isinstance(checkpoints, list) or not checkpoints:
            raise ValueError(f"{scenario_id} needs a nonempty checkpoints list")
        if any(not isinstance(point, Mapping) for point in checkpoints):
            raise ValueError(f"{scenario_id} checkpoints must be objects")
        if not isinstance(goal, Mapping):
            raise TypeError(f"{scenario_id} needs a goal object")
        # Validate every geometry item, including items that the car never reaches.
        for index, point in enumerate([*checkpoints, goal]):
            name = f"{scenario_id} point {index}"
            _xy(point.get("position_m"), f"{name} position_m")
            radius = _number(point.get("radius_m", 3.0), f"{name} radius_m")
            if radius <= 0:
                raise ValueError(f"{name} radius_m must be positive")
            if "heading_rad" in point:
                _number(point["heading_rad"], f"{name} heading_rad")
                tolerance = _number(point.get("heading_tolerance_rad", .5),
                                    f"{name} heading_tolerance_rad")
                if not 0 < tolerance <= math.pi:
                    raise ValueError(f"{name} heading_tolerance_rad must be in (0, pi]")
            if "max_speed_mps" in point and _number(
                    point["max_speed_mps"], f"{name} max_speed_mps") < 0:
                raise ValueError(f"{name} max_speed_mps must be non-negative")
        turns = case.get("turn_exit_checkpoint_indices", [])
        if not isinstance(turns, list) or any(
            isinstance(index, bool) or not isinstance(index, int)
            or not 0 <= index < len(checkpoints) for index in turns
        ) or len(set(turns)) != len(turns):
            raise ValueError(f"{scenario_id} has invalid turn exit checkpoint indices")
        start = _number(case.get("start_time_s", 0), f"{scenario_id} start_time_s")
        deadline = _number(case.get("deadline_s", 1e12),
                           f"{scenario_id} deadline_s")
        if start < 0 or deadline <= start:
            raise ValueError(f"{scenario_id} requires 0 <= start_time_s < deadline_s")
        if not trace:
            raise ValueError(f"{scenario_id} has an empty trace")
        if "initial_pose_m" in case:
            initial_x, initial_y = _xy(case["initial_pose_m"],
                                       f"{scenario_id} initial_pose_m")
            initial_radius = _number(case.get("initial_pose_radius_m", 5.0),
                                     f"{scenario_id} initial_pose_radius_m")
            if initial_radius <= 0:
                raise ValueError(f"{scenario_id} initial_pose_radius_m must be positive")
            trace_x, trace_y = _xy(trace[0].get("position_m"), "trace position_m")
            if math.hypot(trace_x - initial_x, trace_y - initial_y) > initial_radius:
                raise ValueError(f"{scenario_id} trace starts outside the expected world pose")
        rows: list[Mapping[str, Any]] = []
        previous_time = -math.inf
        for row in trace:
            timestamp = _number(row.get("timestamp"), "trace timestamp")
            if timestamp <= previous_time:
                raise ValueError("Trace timestamps must increase strictly")
            previous_time = timestamp
            _xy(row.get("position_m"), "trace position_m")
            if start <= timestamp <= deadline:
                rows.append(row)
        if not rows:
            raise ValueError(f"{scenario_id} has no trace samples in its test window")
        passed = 0
        pass_times: list[float] = []
        arrived = False
        arrival_time: float | None = None
        for row in rows:
            if passed < len(checkpoints) and _point_matches(
                    row, checkpoints[passed], f"{scenario_id} checkpoint {passed}"):
                passed += 1
                pass_times.append(_number(row["timestamp"], "trace timestamp"))
            if passed == len(checkpoints) and _point_matches(row, goal, f"{scenario_id} goal"):
                arrived = True
                arrival_time = _number(row["timestamp"], "trace timestamp")
                break
        run = {
            "scenario_id": scenario_id,
            "checkpoints_passed": passed,
            "checkpoints_total": len(checkpoints),
            "turns_correct": sum(index < passed for index in turns),
            "turns_total": len(turns),
            "arrived": arrived,
        }
        runs.append(run)
        details.append({**run, "checkpoint_pass_times_s": pass_times,
                        "arrival_time_s": arrival_time})
        reference = case.get("reference_path_m")
        if reference is None:
            have_all_references = False
        else:
            if not isinstance(reference, list) or len(reference) < 2:
                raise ValueError(f"{scenario_id} reference_path_m needs two or more points")
            points = [_xy(point, f"{scenario_id} reference_path_m")
                      for point in reference]
            lateral_errors.append(_p95([
                _distance_to_polyline(*_xy(row["position_m"], "trace position_m"), points)
                for row in rows
            ]))
    derived = measurements_from_runs(runs, source)
    result = {key: derived[key] for key in (
        "checkpoint_pass_rate", "correct_turn_rate", "arrival_rate"
    ) if key in derived}
    if have_all_references:
        result["lateral_error_p95_m"] = {
            "value": _mean(lateral_errors), "evidence_source": source,
        }
    return result, details


class ScoringTraceRecorder:
    """Append passive pipeline telemetry. Truth labels come from a separate source."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.path.open("x", encoding="utf-8")
        self.rows_since_flush = 0

    def record(
        self, state: Any, path: Any, command: Any, *, cycle_ms: float,
        extra: dict | None = None,
    ) -> None:
        item = {
            "timestamp": float(state.timestamp),
            "position_m": [float(value) for value in state.position],
            "heading_rad": float(state.heading_rad),
            "speed_mps": float(state.speed_mps),
            "yaw_rate_rad_s": float(state.yaw_rate_rad_s),
            "planned_waypoints_local_m": [
                [float(value) for value in point] for point in path.waypoints
            ],
            "target_speed_mps": float(path.target_speed_mps),
            "steering": float(command.steering),
            "throttle": float(command.throttle),
            "brake": float(command.brake),
            "cycle_ms": _number(cycle_ms, "cycle_ms"),
        }
        if extra:
            # Optional pipeline evidence (for example traffic-latch state and
            # matched signal heads). Required keys above always win.
            item.update({key: value for key, value in extra.items()
                         if key not in item})
        self.file.write(json.dumps(item, ensure_ascii=False, allow_nan=False) + "\n")
        self.rows_since_flush += 1
        if self.rows_since_flush >= 25:
            self.file.flush()
            self.rows_since_flush = 0

    def close(self) -> None:
        self.file.close()
