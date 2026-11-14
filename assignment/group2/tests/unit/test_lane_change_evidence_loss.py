"""Lane-change evidence-loss lifecycle: hold, recovery, abort and wait."""

from __future__ import annotations

import math
from dataclasses import replace

from group2_autonomy.core import PerceptionResult, VehicleState
from group2_autonomy.planning.basic_planner import BasicPlanner
from group2_autonomy.planning.lane_change import TargetLaneObservation

LANE_SPACING_M = 3.5
TRAJECTORY_M = 25.0
EDGE_KEY = "1:0:a->b:change_left"


def _smooth(u: float) -> float:
    return 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5


def _pose(planner: BasicPlanner, progress_m: float) -> tuple[float, float]:
    """Return the ego position on the planner frozen quintic at a progress."""
    start = planner._lane_change_start_position
    offset = planner._lane_change_offset_m or LANE_SPACING_M
    assert start is not None
    u = max(0.0, min(1.0, progress_m / TRAJECTORY_M))
    return (start[0] + progress_m, start[1] + offset * _smooth(u))


def _state(planner: BasicPlanner, progress_m: float, timestamp: float,
           speed_mps: float = 3.0) -> VehicleState:
    x, y = _pose(planner, progress_m)
    return VehicleState(speed_mps=speed_mps, position=(x, y), heading_rad=0.0,
                        yaw_rate_rad_s=0.0, timestamp=timestamp)


def _offset_at(planner: BasicPlanner, progress_m: float) -> float:
    x, y = _pose(planner, progress_m)
    del x
    return LANE_SPACING_M - y


def _observation(*, stamp: float, frame_id: int = 1, lateral_offset: float = LANE_SPACING_M,
                 edge_key: str = EDGE_KEY, lane_geometry_valid: bool = True,
                 evidence_status: str | None = None,
                 geometry_internally_valid: bool = False,
                 visual_conflict: bool = False,
                 source_gap: float = 30.0, source_coverage: bool = True,
                 target_gap: float = 30.0, target_coverage: bool = True,
                ) -> TargetLaneObservation:
    return TargetLaneObservation(
        lateral_offset_m=lateral_offset,
        boundary_crossing_allowed=True,
        nearest_front_gap_m=target_gap,
        nearest_rear_gap_m=target_gap,
        lane_geometry_valid=lane_geometry_valid,
        observation_timestamp_s=stamp,
        from_lane_id="F0",
        to_lane_id="F1",
        change_side="left",
        front_coverage_valid=target_coverage,
        rear_coverage_valid=target_coverage,
        front_clear=not target_coverage,
        rear_clear=not target_coverage,
        front_closing_speed_mps=0.0,
        rear_closing_speed_mps=0.0,
        route_epoch=1,
        edge_key=edge_key,
        from_waypoint_id="a",
        to_waypoint_id="b",
        boundary_permission_key="permission",
        observed_source_road_s_m=10.0,
        observed_direction="F",
        evidence_status=evidence_status,
        geometry_internally_valid=geometry_internally_valid,
        visual_conflict_source=visual_conflict,
        visual_is_fresh=True,
        visual_frame_id=frame_id,
        source_front_gap_m=source_gap,
        source_rear_gap_m=source_gap,
        source_front_clear=not source_coverage,
        source_rear_clear=not source_coverage,
        source_front_coverage_valid=source_coverage,
        source_rear_coverage_valid=source_coverage,
        source_front_closing_speed_mps=0.0,
        source_rear_closing_speed_mps=0.0,
    )


def _started_planner(**kwargs) -> BasicPlanner:
    planner = BasicPlanner(prefer_navigation_route=False, smoothing_window=1, **kwargs)
    started = planner.plan(
        VehicleState(speed_mps=3.0, position=(0.0, 0.0), heading_rad=0.0,
                     yaw_rate_rad_s=0.0, timestamp=1.0),
        PerceptionResult(timestamp=1.0),
        lane_change_observation=_observation(stamp=1.0, frame_id=1),
    )
    assert planner.lane_change_state == "EXECUTING"
    assert not started.emergency_stop
    return planner


def test_observation_loss_holds_then_resumes_the_same_frozen_path():
    planner = _started_planner()
    frozen = planner._lane_change_world_path
    assert frozen is not None

    held = planner.plan(_state(planner, 4.0, 2.0), PerceptionResult(timestamp=2.0))
    assert held.emergency_stop and held.target_speed_mps == 0.0
    assert planner.lane_change_phase == "HOLD"
    assert planner.lane_change_hold_reason == "observation_missing"
    assert planner._lane_change_world_path == frozen

    for index in range(2):
        still_held = planner.plan(
            _state(planner, 4.0, 2.05 + 0.05 * index),
            PerceptionResult(timestamp=2.05 + 0.05 * index),
            lane_change_observation=_observation(
                stamp=2.05 + 0.05 * index, frame_id=10 + index,
                lateral_offset=_offset_at(planner, 4.0),
            ),
        )
        assert still_held.emergency_stop
        assert planner.lane_change_recovery_count == index + 1
        assert planner._lane_change_world_path == frozen

    resumed = planner.plan(
        _state(planner, 4.0, 2.20),
        PerceptionResult(timestamp=2.20),
        lane_change_observation=_observation(
            stamp=2.20, frame_id=12, lateral_offset=_offset_at(planner, 4.0),
        ),
    )
    assert planner.lane_change_phase == "ACTIVE"
    assert planner.lane_change_hold_elapsed_s is None
    assert not resumed.emergency_stop
    assert planner._lane_change_world_path == frozen

    # Drive the frozen path to its end: completion keeps the same identity and
    # the path is never replaced.
    timestamp = 2.25
    completed = None
    for step in range(1, 40):
        progress = 4.0 + 0.7 * step
        timestamp += 0.05
        observation = _observation(
            stamp=timestamp, frame_id=20 + step,
            lateral_offset=_offset_at(planner, progress),
        )
        planner.plan(_state(planner, progress, timestamp),
                     PerceptionResult(timestamp=timestamp),
                     lane_change_observation=observation)
        if planner.completed_lane_change_identity is not None:
            completed = planner.completed_lane_change_identity
            break
    assert completed == (1, EDGE_KEY)
    assert planner.lane_change_state == "IDLE"
    assert completed is not None


def test_recovery_with_a_different_identity_never_resumes():
    planner = _started_planner()
    planner.plan(_state(planner, 4.0, 2.0), PerceptionResult(timestamp=2.0))
    assert planner.lane_change_phase == "HOLD"

    for index in range(4):
        timestamp = 2.05 + 0.05 * index
        path = planner.plan(
            _state(planner, 4.0, timestamp),
            PerceptionResult(timestamp=timestamp),
            lane_change_observation=_observation(
                stamp=timestamp, frame_id=30 + index,
                lateral_offset=_offset_at(planner, 4.0),
                edge_key="1:0:a->c:change_left",
            ),
        )
        assert path.emergency_stop
        assert planner.lane_change_phase == "HOLD"
        # The hold keeps the reason it opened with, and a foreign identity
        # never accumulates recovery samples, so it can never resume.
        assert planner.lane_change_hold_reason == "observation_missing"
        assert planner.lane_change_recovery_count == 0
        assert planner.lane_change_exit_decision is None


def test_deadline_before_the_divider_returns_to_the_source_lane():
    planner = _started_planner(lane_change_hold_max_s=0.20)
    frozen = planner._lane_change_world_path
    assert planner.plan(_state(planner, 0.2, 2.0),
                        PerceptionResult(timestamp=2.0)).emergency_stop
    blocked = _observation(
        stamp=2.10, frame_id=40, lateral_offset=_offset_at(planner, 0.2),
        lane_geometry_valid=False, evidence_status="visual_map_conflict",
        geometry_internally_valid=True, visual_conflict=True,
    )
    planner.plan(_state(planner, 0.2, 2.10), PerceptionResult(timestamp=2.10),
                 lane_change_observation=blocked)
    assert planner.lane_change_hold_elapsed_s is not None

    returned = planner.plan(
        _state(planner, 0.2, 2.25), PerceptionResult(timestamp=2.25),
        lane_change_observation=_observation(
            stamp=2.25, frame_id=41, lateral_offset=_offset_at(planner, 0.2),
            lane_geometry_valid=False, evidence_status="visual_map_conflict",
            geometry_internally_valid=True, visual_conflict=True,
        ),
    )
    assert planner.lane_change_state == "RETURNING"
    assert planner.lane_change_exit_decision == "return_to_source"
    assert planner.aborted_lane_change_identity is None
    assert planner._lane_change_world_path != frozen
    assert returned.target_speed_mps <= planner.lane_change_exit_speed_mps
    assert not returned.emergency_stop
    return_path = planner._lane_change_world_path

    # The return path is short and slows to a stop instead of completing the
    # abandoned lane change; no completion feedback is produced.
    timestamp = 2.30
    for step in range(1, 200):
        timestamp += 0.05
        progress = 0.25 * step
        state = _state(planner, progress, timestamp)
        state = replace(state, position=_return_pose(planner, progress))
        path = planner.plan(state, PerceptionResult(timestamp=timestamp))
        if planner.lane_change_state == "IDLE":
            break
    assert planner.lane_change_state == "IDLE"
    assert planner.completed_lane_change_identity is None
    assert planner.aborted_lane_change_identity == (1, EDGE_KEY)
    assert planner._lane_change_world_path != return_path or return_path is None
    assert path.emergency_stop or path.target_speed_mps == 0.0


def _return_pose(planner: BasicPlanner, progress_m: float) -> tuple[float, float]:
    """Position on the frozen return path at a forward progress."""
    points = planner._lane_change_world_path
    assert points is not None
    if not points:
        return (0.0, 0.0)
    best = min(points, key=lambda point: abs(point[0] - (points[0][0] + progress_m)))
    return best


def test_deadline_beyond_the_divider_completes_on_truth_evidence():
    planner = _started_planner(lane_change_hold_max_s=0.10)
    frozen = planner._lane_change_world_path
    progress = 12.5  # quintic midpoint: exactly on the divider
    planner.plan(_state(planner, progress, 2.0), PerceptionResult(timestamp=2.0))
    blocked = lambda stamp, frame_id: _observation(
        stamp=stamp, frame_id=frame_id,
        lateral_offset=_offset_at(planner, progress),
        lane_geometry_valid=False, evidence_status="visual_map_conflict",
        geometry_internally_valid=True, visual_conflict=True,
    )
    planner.plan(_state(planner, progress, 2.10), PerceptionResult(timestamp=2.10),
                 lane_change_observation=blocked(2.10, 50))
    resumed = planner.plan(
        _state(planner, progress, 2.25), PerceptionResult(timestamp=2.25),
        lane_change_observation=blocked(2.25, 51),
    )
    assert planner.lane_change_state == "EXECUTING"
    assert planner.lane_change_exit_decision == "complete_under_truth_after_visual_timeout"
    assert planner._lane_change_world_path == frozen
    assert not resumed.emergency_stop
    assert resumed.target_speed_mps <= planner.lane_change_exit_speed_mps

    # Once the truth evidence disappears the completion is withdrawn.
    withdrawn = planner.plan(
        _state(planner, progress, 2.30), PerceptionResult(timestamp=2.30),
        lane_change_observation=_observation(
            stamp=2.30, frame_id=52, lateral_offset=_offset_at(planner, progress),
            lane_geometry_valid=False, evidence_status="visual_map_conflict",
            geometry_internally_valid=True, visual_conflict=True,
            target_coverage=False,
        ),
    )
    assert withdrawn.emergency_stop
    assert planner.lane_change_exit_decision == "wait_in_place"
    assert planner._lane_change_world_path == frozen


def test_deadline_with_neither_side_safe_waits_in_place():
    planner = _started_planner(lane_change_hold_max_s=0.10)
    frozen = planner._lane_change_world_path
    progress = 0.5
    planner.plan(_state(planner, progress, 2.0), PerceptionResult(timestamp=2.0))

    def unsafe(stamp, frame_id):
        return _observation(
            stamp=stamp, frame_id=frame_id,
            lateral_offset=_offset_at(planner, progress),
            lane_geometry_valid=False, evidence_status="visual_map_conflict",
            geometry_internally_valid=True, visual_conflict=True,
            target_coverage=False, source_coverage=False,
        )

    planner.plan(_state(planner, progress, 2.10), PerceptionResult(timestamp=2.10),
                 lane_change_observation=unsafe(2.10, 60))
    waiting = planner.plan(_state(planner, progress, 2.25),
                           PerceptionResult(timestamp=2.25),
                           lane_change_observation=unsafe(2.25, 61))
    assert planner.lane_change_state == "EXECUTING"
    assert planner.lane_change_phase == "WAIT_IN_PLACE"
    assert planner.lane_change_exit_decision == "wait_in_place"
    assert waiting.emergency_stop and waiting.target_speed_mps == 0.0
    assert planner._lane_change_world_path == frozen

    # It must not recover on its own even if evidence later looks usable.
    still_waiting = planner.plan(
        _state(planner, progress, 2.30), PerceptionResult(timestamp=2.30),
        lane_change_observation=_observation(
            stamp=2.30, frame_id=62, lateral_offset=_offset_at(planner, progress),
            lane_geometry_valid=False, evidence_status="visual_map_conflict",
            geometry_internally_valid=True, visual_conflict=True,
            target_coverage=False, source_coverage=False,
        ),
    )
    assert still_waiting.emergency_stop
    assert planner.lane_change_phase == "WAIT_IN_PLACE"
    assert planner.lane_change_hold_elapsed_s is not None


def test_hold_never_replans_or_moves_the_frozen_path():
    planner = _started_planner()
    frozen = planner._lane_change_world_path
    target_world = planner._lane_change_target_world
    start_position = planner._lane_change_start_position
    for index in range(6):
        timestamp = 2.0 + 0.05 * index
        planner.plan(_state(planner, 3.0, timestamp), PerceptionResult(timestamp=timestamp))
        assert planner._lane_change_world_path == frozen
        assert planner._lane_change_target_world == target_world
        assert planner._lane_change_start_position == start_position
        assert planner.lane_change_state == "EXECUTING"


def test_invalid_truth_coverage_never_drives_in_any_branch():
    planner = _started_planner(lane_change_hold_max_s=0.05)
    frozen = planner._lane_change_world_path
    progress = 0.2
    covered = _observation(
        stamp=2.0, frame_id=70, lateral_offset=_offset_at(planner, progress),
        lane_geometry_valid=False, evidence_status="visual_map_conflict",
        geometry_internally_valid=True, visual_conflict=True,
        target_coverage=False, source_coverage=False,
    )
    for index in range(6):
        timestamp = 2.0 + 0.05 * index
        path = planner.plan(
            _state(planner, progress, timestamp), PerceptionResult(timestamp=timestamp),
            lane_change_observation=replace(covered, observation_timestamp_s=timestamp,
                                            visual_frame_id=70 + index),
        )
        assert path.emergency_stop
        assert path.target_speed_mps == 0.0
        assert planner.lane_change_state == "EXECUTING"
        assert planner.lane_change_phase in ("HOLD", "WAIT_IN_PLACE")
        assert planner._lane_change_world_path == frozen
        assert not math.isnan(path.target_speed_mps)
