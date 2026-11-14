"""Tests for the issue-#49 verification instruments (no Webots, no model weights).

Covered here:

* the heading / lateral sign conventions and the corrected 5.0 m/s boundary crossing;
* the default-off vision-loss injector (authorisation, preconditions, timestamp preservation,
  and the fact that it does not write a speed target);
* the offset-world derivation (only the ego translation changes);
* the run analyzer, including regression cases that must fail: the old 11.55 m boundary
  threshold, the double-deduction target-zero margin, a target above min(planner, boundary),
  a vision loss that the boundary actually stopped, and missing heading data.
"""
from __future__ import annotations

import ast
import json
import math
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import analyze_road_only_run as analyzer
import road_only_calibration as calibration
import road_only_config as cfg
import road_only_faults as faults
import road_only_reference as reference
from analyze_road_only_run import analyze_rows
from derive_road_only_world import derive_world

from group2_autonomy.core import LaneResult, PerceptionResult, VehicleState
from group2_autonomy.planning import BasicPlanner

CRITERIA_PATH = WEBOTS / "scenarios" / "road_only_closed_loop_tolerances.json"


def _criteria():
    data = json.loads(CRITERIA_PATH.read_text(encoding="utf-8"))
    flat = dict(data)
    flat.update(data["criteria"])
    return flat


# ---------------------------------------------------------------------------
# Sign conventions and the corrected crossing
# ---------------------------------------------------------------------------


def test_boundary_entry_crossing_is_the_5_mps_crossing_not_the_4_92_crossing():
    assert cfg.boundary_entry_crossing_m(5.0) == pytest.approx(11.8333333333, abs=1e-9)
    assert cfg.boundary_entry_crossing_m(4.92) == pytest.approx(11.5448, abs=1e-4)
    assert cfg.boundary_entry_crossing_m() == pytest.approx(11.8333333333, abs=1e-9)


def test_heading_error_is_normalised_and_signed_to_the_left():
    assert cfg.heading_error_rad(math.pi / 2.0) == pytest.approx(0.0, abs=1e-12)
    assert cfg.heading_error_rad(math.pi / 2.0 + 0.1) == pytest.approx(0.1, abs=1e-12)
    # A full turn plus the same offset must wrap to the same small error.
    assert cfg.heading_error_rad(math.pi / 2.0 + 0.1 + 2.0 * math.pi) == pytest.approx(0.1, abs=1e-12)


def test_lateral_error_is_positive_to_the_vehicle_left():
    # Lane heading +90 deg: vehicle left is world -x.
    assert cfg.lateral_error_m(-2.25) == pytest.approx(0.5)
    assert cfg.lateral_error_m(-1.25) == pytest.approx(-0.5)
    points = ((-2.25, -300.0), (-2.25, -200.0))
    assert cfg.path_lateral_offset_m((-2.25, -250.0), points) == pytest.approx(0.0, abs=1e-9)
    assert cfg.path_lateral_offset_m((-2.75, -250.0), points) == pytest.approx(0.5, abs=1e-9)


# ---------------------------------------------------------------------------
# Fault injector
# ---------------------------------------------------------------------------


def _state(t, *, x=-1.75, y=-260.0, speed=4.92, heading=math.pi / 2.0):
    return VehicleState(speed_mps=speed, position=(x, y), heading_rad=heading,
                        yaw_rate_rad_s=0.0, timestamp=t)


def _perception(t, *, confidence=0.9):
    lane = LaneResult(centreline=((0.0, 0.0), (10.0, 0.0), (20.0, 0.0)),
                      confidence=confidence, lateral_offset_m=0.0, heading_error_rad=0.0)
    return PerceptionResult(timestamp=t, lane_result=lane, is_fresh=True, detections=())


def test_injector_is_disabled_by_default_and_returns_the_same_object():
    injector = faults.VisionLossInjector()
    result = _perception(9.95)
    assert injector.enabled is False
    assert injector.apply(_state(10.0), result) is result


def test_injector_requires_the_road_only_mode():
    with pytest.raises(RuntimeError):
        faults.VisionLossInjector.from_environment(
            {faults.ENABLE_ENV: "1"}, road_only=False, max_age_s=0.2)
    injector = faults.VisionLossInjector.from_environment(
        {faults.ENABLE_ENV: "1"}, road_only=True, max_age_s=0.2)
    assert injector.enabled is True


def test_injector_waits_for_arm_time_and_far_boundary():
    injector = faults.VisionLossInjector(enabled=True)
    result = _perception(7.95)
    assert injector.apply(_state(8.0), result) is result
    assert injector.held_reason == "before_arm_time"
    assert injector.active is False
    # Near the test end, even after the arm time, the fault must not fire.
    near_end = _state(10.0, y=-221.0)  # front_remaining about 20.7 m
    assert injector.apply(near_end, _perception(9.95)) is not None
    assert injector.active is False
    assert injector.held_reason == "inside_test_end_braking_zone"


def test_injector_marks_only_the_lane_unavailable_and_preserves_freshness():
    injector = faults.VisionLossInjector(enabled=True)
    result = _perception(9.95)
    injected = injector.apply(_state(10.0), result)
    assert injector.active is True
    assert injected is not result
    assert injected.timestamp == result.timestamp
    assert injected.is_fresh is True
    assert injected.lane_result is not None
    assert injected.lane_result.centreline == ()
    assert injected.lane_result.confidence == 0.0
    assert injector.trigger_snapshot["speed_mps"] == pytest.approx(4.92)
    assert injector.trigger_snapshot["front_remaining_m"] > 40.0
    # The fault latches: a later valid frame is still presented as unavailable.
    later = injector.apply(_state(10.5), _perception(10.45))
    assert later.lane_result.centreline == ()
    assert later.timestamp == pytest.approx(10.45)


def test_injected_result_makes_the_real_planner_stop_without_an_emergency_stop():
    planner = BasicPlanner(road_only_vision=True)
    # Warm the planner with valid frames so an anchored world path exists.
    for index in range(10):
        t = round(0.1 * index, 6)
        planner.plan(_state(t, y=-260.0), _perception(t))
    injector = faults.VisionLossInjector(enabled=True, arm_after_s=0.0)
    state = _state(0.95, y=-260.0, speed=4.92)
    injected = injector.apply(state, _perception(0.9))
    path = planner.plan(state, injected)
    assert planner.last_road_only_stop["vision_valid"] is False
    assert planner.last_path_source == "none"
    assert path.emergency_stop is False
    # The policy, not the instrument, produced the target; it is not a hard zero.
    assert 0.0 < path.target_speed_mps < 4.92


# ---------------------------------------------------------------------------
# Static corridor calibration
# ---------------------------------------------------------------------------


def test_calibration_shifts_the_centre_and_both_boundaries_by_the_measured_bias():
    lane = LaneResult(centreline=((7.0, 0.099206), (8.0, 0.099206)),
                      left_boundary=((7.0, 1.849206), (8.0, 1.849206)),
                      right_boundary=((7.0, -1.650794), (8.0, -1.650794)),
                      lateral_offset_m=0.099206, heading_error_rad=0.0, confidence=0.9)
    corrected = calibration.calibrate_lane_result(lane)
    assert corrected.lateral_offset_m == pytest.approx(0.0, abs=1e-9)
    assert corrected.centreline[0][1] == pytest.approx(0.0, abs=1e-9)
    assert corrected.left_boundary[0][1] == pytest.approx(1.75, abs=1e-9)
    assert corrected.right_boundary[0][1] == pytest.approx(-1.75, abs=1e-9)
    assert corrected.heading_error_rad == pytest.approx(0.0, abs=1e-9)


def test_calibration_is_on_by_default_and_can_be_disabled_explicitly():
    assert calibration.enabled({}) is True
    assert calibration.enabled({calibration.ENV_DISABLE: "0"}) is False
    assert calibration.enabled({calibration.ENV_DISABLE: "1"}) is True


def test_calibration_does_not_touch_an_unavailable_lane():
    empty = LaneResult(centreline=(), confidence=0.0)
    result = PerceptionResult(timestamp=1.0, lane_result=empty, detections=())
    assert calibration.apply(result).lane_result is empty


def test_demo_passes_the_calibration_adapter_to_the_pipeline():
    """Regression: constructing the calibration is not enough; the adapter must be wired.

    The first post-fix attempt logged calibration as enabled but passed no adapter because the
    condition only named the two injectors. The trajectory was byte-identical to the pre-fix run.
    """
    source = (CONTROLLER_DIR / "group2_demo.py").read_text(encoding="utf-8")
    tree = ast.parse(source)
    calls = [node for node in ast.walk(tree)
             if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "run_autonomy_step"]
    assert len(calls) == 1
    keyword = next(item for item in calls[0].keywords
                   if item.arg == "perception_result_adapter")
    segment = ast.get_source_segment(source, keyword.value)
    assert "road_only_calibration_enabled" in segment
    assert "vision_loss_injector.enabled" in segment
    assert "map_reference_injector.enabled" in segment


# ---------------------------------------------------------------------------
# Exact map reference (controller isolation)
# ---------------------------------------------------------------------------


def test_map_reference_is_disabled_by_default_and_needs_road_only():
    injector = reference.MapReferenceInjector()
    result = _perception(1.0)
    assert injector.enabled is False
    assert injector.apply(_state(1.0), result) is result
    with pytest.raises(RuntimeError):
        reference.MapReferenceInjector.from_environment(
            {reference.ENV_MODE: reference.MODE_MAP_STRAIGHT}, road_only=False)
    enabled = reference.MapReferenceInjector.from_environment(
        {reference.ENV_MODE: reference.MODE_MAP_STRAIGHT}, road_only=True)
    assert enabled.enabled is True


@pytest.mark.parametrize("x, expected_lateral", [(-1.75, 0.0), (-2.25, -0.5), (-1.25, 0.5)])
def test_map_reference_builds_the_exact_lane_in_the_current_vehicle_frame(x, expected_lateral):
    injector = reference.MapReferenceInjector(enabled=True)
    state = _state(2.0, x=x, y=-260.0, speed=4.92)
    injected = injector.apply(state, _perception(1.9))
    assert injected.timestamp == pytest.approx(2.0)
    assert injected.lane_result.lateral_offset_m == pytest.approx(expected_lateral, abs=1e-9)
    assert injected.lane_result.heading_error_rad == pytest.approx(0.0, abs=1e-9)
    assert all(point[1] == pytest.approx(expected_lateral, abs=1e-9)
               for point in injected.lane_result.centreline)


def test_the_controller_isolation_reference_drives_the_real_planner_to_the_map_lane():
    planner = BasicPlanner(road_only_vision=True)
    injector = reference.MapReferenceInjector(enabled=True)
    fake = _perception(1.0, confidence=0.0)  # the incoming model result is irrelevant
    path = None
    for index in range(10):
        t = round(0.1 * index, 6)
        state = _state(t, x=-2.25, y=-260.0 + 0.5 * index, speed=4.92)
        injected = injector.apply(state, fake)
        path = planner.plan(state, injected)
    assert planner.last_path_source == "ego_corridor"
    # The synthetic lane is 0.5 m to the RIGHT of a vehicle at x=-2.25 (lane centre x=-1.75).
    assert path.waypoints[0][1] == pytest.approx(-0.5, abs=0.05)
    assert path.target_speed_mps > 0.0


# ---------------------------------------------------------------------------
# Offset world derivation
# ---------------------------------------------------------------------------


BASE_WORLD = """# header
DEF EGO_GROUP2_RED_CAR BmwX5 {
  hidden translation_26 0 0 0
  translation -1.75 -300.0 0.33092150050271635
  rotation 0 0 1 1.5707963267948966
  controller "group2_demo"
  controllerArgs [
    "road_only_test"
  ]
}
"""


def test_offset_world_changes_only_the_ego_translation(tmp_path):
    base = tmp_path / "base.wbt"
    base.write_text(BASE_WORLD, encoding="utf-8")
    text, meta = derive_world(base, offset_m=0.5)
    assert "translation -2.25 -300.0 0.33092150050271635" in text
    assert "translation -1.75 -300.0" not in text
    assert meta["offset_sign"] == "positive = vehicle left"
    assert meta["direction_mapping"].startswith("lane heading +90 deg")
    assert meta["ego_yaw_deg"] == pytest.approx(90.0)
    text_right, meta_right = derive_world(base, offset_m=-0.5)
    assert "translation -1.25 -300.0" in text_right
    assert meta_right["derived_world_sha256"] != meta["derived_world_sha256"]


def test_offset_world_refuses_a_yaw_that_is_not_the_test_lane(tmp_path):
    bad = BASE_WORLD.replace("1.5707963267948966", "0.0")
    path = tmp_path / "bad.wbt"
    path.write_text(bad, encoding="utf-8")
    with pytest.raises(ValueError):
        derive_world(path, offset_m=0.5)


# ---------------------------------------------------------------------------
# Synthetic runs for the analyzer
# ---------------------------------------------------------------------------


def _row(**values):
    base = {
        "run_id": "synthetic",
        "mode": "road_only",
        "t": 0.0,
        "x": -1.75,
        "y": -300.0,
        "speed_mps": 0.0,
        "steering": 0.0,
        "throttle": 0.0,
        "brake": 0.0,
        "emergency_stop": False,
        "final_target_mps": 0.0,
        "planner_target_mps": 0.0,
        "boundary_cap_mps": 5.0,
        "reason": "planner_target_within_boundary",
        "front_remaining_m": 98.3225,
        "perception_age_s": 0.01,
        "vision_valid": False,
        "path_source": "none",
        "heading_rad": round(math.pi / 2.0, 5),
        "lane_heading_rad": round(math.pi / 2.0, 5),
        "heading_error_rad": 0.0,
        "lateral_error_m": 0.0,
        "model_lateral_offset_m": 0.0,
        "vision_fault_active": False,
        "vision_fault_trigger_t_s": None,
        "vision_fault_held_reason": None,
        "stop_cause": "no_vision_geometry",
        "model_path_end": [-1.75, -200.0],
        "path_forward_m": 60.0,
        "vision_target_mps": 0.0,
    }
    base.update(values)
    return base


def _centred_rows():
    rows = []
    index = 0
    # 0-2.99 s: standstill / start-up.
    for _ in range(300):
        rows.append(_row(t=round(index * 0.01, 2), y=-300.0 + index * 0.001,
                         speed_mps=0.0, final_target_mps=0.0,
                         planner_target_mps=0.0, boundary_cap_mps=5.0,
                         reason="planner_target_within_boundary",
                         front_remaining_m=98.3225 - index * 0.001,
                         stop_cause="no_vision_geometry"))
        index += 1
    # 3.00-11.99 s: clear cruise.
    for _ in range(900):
        rows.append(_row(t=round(index * 0.01, 2), y=-300.0 + index * 0.049,
                         speed_mps=4.95, final_target_mps=5.0,
                         planner_target_mps=5.8775, boundary_cap_mps=5.0,
                         reason="test_end_clear",
                         front_remaining_m=50.0,
                         vision_valid=True, path_source="ego_corridor",
                         stop_cause="none", lateral_error_m=0.02,
                         model_lateral_offset_m=0.02))
        index += 1
    # 12.00 s: the boundary first lowers the target.
    rows.append(_row(t=round(index * 0.01, 2), y=-200.0, speed_mps=4.92,
                     final_target_mps=4.9937, planner_target_mps=5.8775,
                     boundary_cap_mps=4.9937, reason="test_end_curve",
                     front_remaining_m=11.8104, throttle=0.0367, brake=0.0,
                     vision_valid=True, path_source="ego_corridor",
                     stop_cause="test_end_boundary", lateral_error_m=0.02,
                     model_lateral_offset_m=0.02))
    index += 1
    # 12.01-13.99 s: braking, 0.0492 m of travel per control period at the entry speed.
    for step in range(1, 200):
        fraction = step / 200.0
        rows.append(_row(t=round(index * 0.01, 2), y=-200.0 + step * 0.0492,
                         speed_mps=max(4.92 - step * 0.0246, 0.234),
                         final_target_mps=max(4.9937 - step * 0.0249, 0.0),
                         planner_target_mps=5.8775,
                         boundary_cap_mps=max(4.9937 - step * 0.0249, 0.0),
                         reason="test_end_curve",
                         front_remaining_m=11.8104 - step * 0.0492,
                         brake=0.0024 + fraction * 0.1,
                         vision_valid=True, path_source="ego_corridor",
                         stop_cause="test_end_boundary", lateral_error_m=0.02,
                         model_lateral_offset_m=0.02))
        index += 1
    # 14.00 s: the target first reaches zero at the declared margin.
    rows.append(_row(t=round(index * 0.01, 2), y=-190.2092, speed_mps=0.234,
                     final_target_mps=0.0, planner_target_mps=5.8775,
                     boundary_cap_mps=0.0, reason="test_end_stop",
                     front_remaining_m=1.9993, brake=0.1169,
                     vision_valid=True, path_source="ego_corridor",
                     stop_cause="test_end_boundary", lateral_error_m=0.02,
                     model_lateral_offset_m=0.02))
    index += 1
    # 14.01-15.00 s: low-speed creep to rest.
    for step in range(1, 101):
        rows.append(_row(t=round(index * 0.01, 2), y=-190.2092 + step * 0.0005,
                         speed_mps=max(0.234 * (1.0 - step / 100.0), 0.0),
                         final_target_mps=0.0, planner_target_mps=5.8775,
                         boundary_cap_mps=0.0, reason="test_end_stop",
                         front_remaining_m=1.9993 - step * 0.0005,
                         vision_valid=True, path_source="ego_corridor",
                         stop_cause="test_end_boundary", lateral_error_m=0.02,
                         model_lateral_offset_m=0.02))
        index += 1
    # 15.01-21.00 s: hold at rest.
    for _ in range(600):
        rows.append(_row(t=round(index * 0.01, 2), y=-190.1542,
                         speed_mps=0.0, final_target_mps=0.0,
                         planner_target_mps=5.8775, boundary_cap_mps=0.0,
                         reason="test_end_stop",
                         front_remaining_m=1.9468,
                         vision_valid=True, path_source="ego_corridor",
                         stop_cause="test_end_boundary", lateral_error_m=0.02,
                         model_lateral_offset_m=0.02))
        index += 1
    return rows


def test_analyzer_passes_a_correct_centred_run(tmp_path):
    rows = _centred_rows()
    criteria = _criteria()
    criteria_file = tmp_path / "criteria.json"
    criteria_file.write_text(json.dumps(criteria), encoding="utf-8")
    record = {
        "schema": "road_only_run_record/v1",
        "run_id": "synthetic",
        "kind": "centred",
        "candidate_commit": "deadbeef",
        "branch": "feat/issue49-vision-road-foundation",
        "source_clean": True,
        "criteria": {"sha256": analyzer.sha256_file(criteria_file)},
    }
    result = analyze_rows(rows, kind="centred", criteria=criteria, record=record,
                          criteria_path=criteria_file)
    assert result["checks"]["boundary_entry"]["status"] == analyzer.PASS
    assert result["checks"]["boundary_entry"]["measured"]["entry_front_remaining_m"] == pytest.approx(
        11.8104)
    assert result["checks"]["target_zero"]["status"] == analyzer.PASS
    assert result["checks"]["rest_hold"]["status"] == analyzer.PASS
    assert result["checks"]["heading"]["status"] == analyzer.PASS
    assert result["overall"] == analyzer.PASS


def test_the_old_11_55_threshold_must_fail_the_same_record():
    """Regression: 11.8104 <= 11.55 is false; an analyzer using 11.55 must reject it."""
    rows = _centred_rows()
    criteria = _criteria()
    correct = analyzer.check_boundary_entry(rows, criteria)
    wrong = analyzer.check_boundary_entry(rows, criteria, crossing_m=11.5448,
                                          sample_tolerance_m=0.05)
    assert correct["status"] == analyzer.PASS
    assert wrong["status"] == analyzer.FAIL
    assert "started early" in wrong["failures"][0]


def test_double_deduction_margin_must_fail():
    rows = _centred_rows()
    criteria = _criteria()
    index = next(index for index, row in enumerate(rows)
                 if row["reason"] == "test_end_stop")
    rows[index]["front_remaining_m"] = 5.6775
    result = analyzer.check_target_zero(rows, criteria)
    assert result["status"] == analyzer.FAIL


def test_a_target_above_min_planner_boundary_must_fail():
    rows = _centred_rows()
    criteria = _criteria()
    rows[500]["final_target_mps"] = 5.2
    result = analyzer.check_control_target(rows, float(criteria["control_target_tolerance_mps"]))
    assert result["status"] == analyzer.FAIL


def test_missing_heading_is_unverified_not_pass():
    rows = _centred_rows()
    for row in rows:
        row.pop("heading_error_rad", None)
    result = analyzer.check_heading(rows, _criteria())
    assert result["status"] == analyzer.UNVERIFIED


def test_offset_convergence_requires_the_sustained_window():
    criteria = _criteria()
    # Left offset 0.5 m, converging at 4 s, then held for 3 s.
    rows = []
    for index in range(1200):
        t = round(index * 0.01, 2)
        if t < 4.0:
            lateral = 0.5 * (1.0 - t / 4.0)
        else:
            lateral = 0.03
        rows.append(_row(t=t, x=-1.75, y=-300.0 + index * 0.049,
                         speed_mps=4.95, final_target_mps=5.0,
                         planner_target_mps=5.8775, boundary_cap_mps=5.0,
                         reason="test_end_clear", front_remaining_m=50.0,
                         vision_valid=True, path_source="ego_corridor",
                         stop_cause="none", lateral_error_m=lateral,
                         model_lateral_offset_m=lateral))
    rows[0]["lateral_error_m"] = 0.5
    result = analyzer.check_offset_convergence(rows, criteria, 0.5)
    assert result["status"] == analyzer.PASS
    assert result["measured"]["entry_t"] is not None
    assert result["measured"]["sustained_window_s"] >= 3.0


def test_offset_persistence_rejects_a_transient_crossing():
    criteria = _criteria()
    rows = []
    for index in range(1500):
        t = round(index * 0.01, 2)
        lateral = 0.03 if t < 7.0 else 0.125
        rows.append(_row(t=t, x=-1.75, y=-300.0 + index * 0.049,
                         speed_mps=4.95, final_target_mps=5.0,
                         planner_target_mps=5.8775, boundary_cap_mps=5.0,
                         reason="test_end_clear", front_remaining_m=50.0,
                         vision_valid=True, path_source="ego_corridor",
                         stop_cause="none", lateral_error_m=lateral,
                         model_lateral_offset_m=lateral))
    result = analyzer.check_offset_persistence(rows, criteria, window_end_t=7.0)
    assert result["status"] == analyzer.FAIL
    assert result["measured"]["max_abs_lateral_error_m"] == pytest.approx(0.125)


def test_offset_persistence_passes_when_the_window_covers_the_remaining_drive():
    criteria = _criteria()
    rows = []
    for index in range(1200):
        t = round(index * 0.01, 2)
        reason = "test_end_curve" if t >= 10.0 else "test_end_clear"
        rows.append(_row(t=t, x=-1.75, y=-300.0 + index * 0.049,
                         speed_mps=4.95, final_target_mps=5.0,
                         planner_target_mps=5.8775, boundary_cap_mps=5.0,
                         reason=reason, front_remaining_m=50.0,
                         vision_valid=True, path_source="ego_corridor",
                         stop_cause="none", lateral_error_m=0.05,
                         model_lateral_offset_m=0.05))
    result = analyzer.check_offset_persistence(rows, criteria, window_end_t=10.0)
    assert result["status"] == analyzer.PASS
    assert "covers the remaining" in result["measured"]["note"]


def _vision_rows():
    rows = []
    index = 0
    for _ in range(300):
        rows.append(_row(t=round(index * 0.01, 2), y=-300.0, speed_mps=0.0,
                         final_target_mps=0.0, planner_target_mps=0.0,
                         boundary_cap_mps=5.0, front_remaining_m=98.3225,
                         stop_cause="no_vision_geometry"))
        index += 1
    for _ in range(700):
        rows.append(_row(t=round(index * 0.01, 2), y=-254.0, speed_mps=4.95,
                         final_target_mps=5.0, planner_target_mps=5.8775,
                         boundary_cap_mps=5.0, reason="test_end_clear",
                         front_remaining_m=49.0, vision_valid=True,
                         path_source="ego_corridor", stop_cause="none"))
        index += 1
    # Trigger.
    rows.append(_row(t=round(index * 0.01, 2), y=-254.0, speed_mps=4.92,
                     final_target_mps=4.9, planner_target_mps=4.9,
                     boundary_cap_mps=5.0, reason="planner_target_within_boundary",
                     front_remaining_m=49.0, perception_age_s=0.05,
                     vision_valid=False, path_source="none",
                     vision_fault_active=True, vision_fault_trigger_t_s=10.0,
                     stop_cause="vision_unavailable",
                     model_path_end=[-1.75, -205.0], path_forward_m=49.0,
                     vision_target_mps=4.9))
    index += 1
    for step in range(1, 900):
        fraction = step / 900.0
        rows.append(_row(t=round(index * 0.01, 2), y=-254.0 + fraction * 9.0,
                         speed_mps=max(4.92 * (1.0 - fraction), 0.0),
                         final_target_mps=max(4.9 * (1.0 - fraction), 0.0),
                         planner_target_mps=max(4.9 * (1.0 - fraction), 0.0),
                         boundary_cap_mps=5.0,
                         reason="planner_target_within_boundary",
                         front_remaining_m=49.0 - fraction * 9.0,
                         perception_age_s=0.05,
                         vision_valid=False, path_source="none",
                         vision_fault_active=True, vision_fault_trigger_t_s=10.0,
                         stop_cause="vision_unavailable" if fraction > 0.95 else "none",
                         model_path_end=[-1.75, -205.0], path_forward_m=40.0,
                         vision_target_mps=4.9 * (1.0 - fraction)))
        index += 1
    for _ in range(600):
        rows.append(_row(t=round(index * 0.01, 2), y=-245.0, speed_mps=0.0,
                         final_target_mps=0.0, planner_target_mps=0.0,
                         boundary_cap_mps=5.0, reason="planner_target_within_boundary",
                         front_remaining_m=40.0, perception_age_s=0.05,
                         vision_valid=False, path_source="none",
                         vision_fault_active=True, vision_fault_trigger_t_s=10.0,
                         stop_cause="vision_unavailable",
                         model_path_end=[-1.75, -205.0], path_forward_m=40.0,
                         vision_target_mps=0.0))
        index += 1
    return rows


def test_vision_loss_run_passes_and_reports_reference_displacement():
    criteria = _criteria()
    rows = _vision_rows()
    result = analyzer.check_vision_loss(rows, criteria)
    assert result["status"] == analyzer.PASS
    measured = result["measured"]
    assert measured["stop_displacement_m"] == pytest.approx(9.0, abs=1e-6)
    assert measured["model_stop_distance_m"] == pytest.approx(9.5448, abs=1e-3)
    assert measured["front_remaining_to_path_end_m"] > 0.0


def test_vision_loss_stopped_by_the_boundary_must_fail():
    criteria = _criteria()
    rows = _vision_rows()
    trigger = next(index for index, row in enumerate(rows)
                   if row["vision_fault_active"] is True)
    for row in rows[trigger:]:
        row["reason"] = "test_end_curve"
        row["boundary_cap_mps"] = 0.0
    result = analyzer.check_vision_loss(rows, criteria)
    assert result["status"] == analyzer.FAIL
    assert any("boundary" in failure for failure in result["failures"])


def test_cross_run_rows_cannot_be_stitched(tmp_path):
    rows = _centred_rows()
    rows[-1]["run_id"] = "another-run"
    criteria = _criteria()
    criteria_file = tmp_path / "criteria.json"
    criteria_file.write_text(json.dumps(criteria), encoding="utf-8")
    record = {
        "schema": "road_only_run_record/v1",
        "run_id": "synthetic",
        "kind": "centred",
        "candidate_commit": "deadbeef",
        "branch": "feat/issue49-vision-road-foundation",
        "source_clean": True,
        "criteria": {"sha256": analyzer.sha256_file(criteria_file)},
    }
    result = analyze_rows(rows, kind="centred", criteria=criteria, record=record,
                          criteria_path=criteria_file)
    assert result["checks"]["provenance"]["status"] == analyzer.FAIL
    assert result["overall"] == analyzer.FAIL
