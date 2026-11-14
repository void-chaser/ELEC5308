"""Merge gate occupancy: a related cluster is a conflict, one echo is not clear.

The D8 failure held the gate for 8 s on one in-lane LiDAR point.  The physical
source of that point was not determined, and a single echo's width is unknown
(partial occlusion can hide a real vehicle), so a single point is never called
clear on its own: it stays unknown until a NEW scan proves it absent, and a
point that persists over several new scans becomes a conflict.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
CONTROLLER = ROOT / "examples/webots_demo/controllers/group2_demo"
for _path in (CONTROLLER, ROOT / "src"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import junction_policy

from group2_autonomy.core import RangeScan

WIDTH = 180
ANGLE_MIN = math.radians(45.0)
ANGLE_STEP = math.radians(-1.0)
MAX_RANGE = 80.0


def _scan(points, *, beams=WIDTH, angle_min=ANGLE_MIN, step=ANGLE_STEP,
          timestamp=1.0):
    """A planar scan whose returns are exactly the requested vehicle-frame points."""
    ranges = [math.inf] * beams
    for forward, lateral in points:
        rel_forward = forward - 3.91
        rel_lateral = lateral - 0.0
        angle = math.atan2(rel_lateral, rel_forward)
        index = round((angle - angle_min) / step)
        index = min(max(index, 0), beams - 1)
        ranges[index] = math.hypot(rel_forward, rel_lateral)
    return RangeScan(
        timestamp=timestamp, angle_min_rad=angle_min, angle_increment_rad=step,
        ranges_m=tuple(ranges), max_range_m=MAX_RANGE,
        mount_forward_m=3.91, mount_left_m=0.0, mount_up_m=0.45,
        mount_yaw_rad=0.0)


def _policy():
    segment = SimpleNamespace(
        junction_id="G_C2", connector_id="G_C2:X08763026", action="straight",
        entry_lane_id="A:F0", exit_lane_id="B:F0",
        entry_station_m=127.0, exit_station_m=173.7, route_epoch=1,
        speed_cap_mps=5.0,
        conditions={"merge_yield": True, "yield_connectors": ["C00078"],
                    "same_approach_merge_connectors": ["C00078"]})
    plan = SimpleNamespace(segments=[segment], goal_station_m=500.0,
                           route_epoch=1, route_id="test")
    lane = ((0.0, 0.0), (10.0, 0.0))
    merge_lane = ((0.0, 3.47), (45.0, 3.47))
    return junction_policy.JunctionDrivePolicy(
        plan, {"A:F0": lane, "B:F0": lane, "merge:C00078": merge_lane}), segment


def _state(timestamp=1.0):
    return SimpleNamespace(position=(0.0, 0.0), heading_rad=0.0,
                           timestamp=timestamp)


def _gate(scan, *, detections=(), policy=None, segment=None, timestamp=1.0,
          stamp=None):
    policy = policy or _policy()[0]
    segment = segment or _policy()[1]
    policy.set_drive_context(
        detections=detections, range_scan=scan,
        stamp=timestamp if stamp is None else stamp, is_fresh=True)
    return policy._merge_state(_state(timestamp), segment)


def test_one_echo_is_unknown_not_clear_and_is_reported() -> None:
    state = _gate(_scan([(10.0, 3.30)]))
    assert state["state"] == "unknown"
    assert state["reason"] == "isolated_return_unconfirmed"
    assert len(state["isolated_returns"]) == 1
    assert 9.5 <= state["isolated_returns"][0]["forward_m"] <= 10.5
    assert state["coverage"][0]["covered"] is True
    assert state["new_scans"] == 1


def test_a_new_scan_without_the_echo_clears_the_sector() -> None:
    policy, segment = _policy()
    assert _gate(_scan([(10.0, 3.30)], timestamp=1.0), policy=policy,
                 segment=segment, timestamp=1.0)["state"] == "unknown"
    state = _gate(_scan([], timestamp=1.1), policy=policy, segment=segment,
                  timestamp=1.1)
    assert state["state"] == "clear"


def test_a_persistent_single_echo_becomes_a_conflict_after_three_new_scans() -> None:
    policy, segment = _policy()
    first = _gate(_scan([(10.0, 3.30)], timestamp=1.0), policy=policy,
                  segment=segment, timestamp=1.0)
    second = _gate(_scan([(10.05, 3.33)], timestamp=1.1), policy=policy,
                   segment=segment, timestamp=1.1)
    third = _gate(_scan([(10.02, 3.30)], timestamp=1.2), policy=policy,
                  segment=segment, timestamp=1.2)
    assert (first["state"], second["state"]) == ("unknown", "unknown")
    assert second["new_scans"] == 2
    assert third["state"] == "conflict"
    assert third["reason"] == "isolated_return_persistent"
    assert third["new_scans"] == 3


def test_a_reused_scan_adds_no_evidence_and_does_not_reset_the_count() -> None:
    policy, segment = _policy()
    _gate(_scan([(10.0, 3.30)], timestamp=1.0), policy=policy,
          segment=segment, timestamp=1.0)
    reused = _gate(_scan([(10.0, 3.30)], timestamp=1.0), policy=policy,
                   segment=segment, timestamp=1.05)
    assert reused["state"] == "unknown"
    assert reused["new_scans"] == 1
    # The next NEW scan is the second piece of evidence, not the third.
    second = _gate(_scan([(10.0, 3.30)], timestamp=1.1), policy=policy,
                   segment=segment, timestamp=1.1)
    assert second["state"] == "unknown"
    assert second["new_scans"] == 2


def test_two_spatially_unrelated_echoes_are_not_a_cluster() -> None:
    state = _gate(_scan([(10.0, 3.30), (20.0, 3.30)]))
    assert state["state"] == "unknown"
    assert state["reason"] == "isolated_return_unconfirmed"


def test_two_related_echoes_are_a_conflict() -> None:
    state = _gate(_scan([(10.0, 3.30), (10.0, 3.60)]))
    assert state["state"] == "conflict"
    assert state["reason"] == "range_return_in_lane"
    assert len(state["range_returns"]) >= 2


def test_no_return_in_the_lane_is_clear() -> None:
    state = _gate(_scan([]))
    assert state["state"] == "clear"
    assert state["isolated_returns"] == []


def test_a_narrow_scan_that_does_not_cover_the_sector_is_unknown() -> None:
    narrow = _scan([], beams=6, angle_min=math.radians(2.0),
                   step=math.radians(-1.0))
    state = _gate(narrow)
    assert state["state"] == "unknown"
    assert "uncovered" in state["reason"] or "too_short" in state["reason"]


def test_a_stale_scan_is_unknown() -> None:
    scan = _scan([])
    scan = RangeScan(timestamp=0.1, angle_min_rad=scan.angle_min_rad,
                     angle_increment_rad=scan.angle_increment_rad,
                     ranges_m=scan.ranges_m, max_range_m=scan.max_range_m,
                     mount_forward_m=scan.mount_forward_m,
                     mount_left_m=scan.mount_left_m, mount_up_m=scan.mount_up_m,
                     mount_yaw_rad=scan.mount_yaw_rad)
    state = _gate(scan, timestamp=1.0, stamp=1.0)
    assert state["state"] == "unknown"
    assert state["reason"] == "range_scan_stale"


def test_a_metric_vehicle_detection_still_conflicts_with_one_lidar_echo() -> None:
    detection = SimpleNamespace(distance_m=10.0, lateral_bounds_m=(2.6, 4.4),
                                class_name="vehicle", observed_at=1.0)
    state = _gate(_scan([(10.0, 3.30)]), detections=(detection,))
    assert state["state"] == "conflict"
    assert state["class_name"] == "vehicle"


def test_a_metric_detection_conflicts_even_with_no_lidar_return() -> None:
    detection = SimpleNamespace(distance_m=10.0, lateral_bounds_m=(2.6, 4.4),
                                class_name="vehicle", observed_at=1.0)
    state = _gate(_scan([]), detections=(detection,))
    assert state["state"] == "conflict"


def test_the_conflict_clears_when_the_cluster_goes_away() -> None:
    policy, segment = _policy()
    assert _gate(_scan([(10.0, 3.30), (10.0, 3.60)]), policy=policy,
                 segment=segment)["state"] == "conflict"
    assert _gate(_scan([]), policy=policy, segment=segment)["state"] == "clear"
