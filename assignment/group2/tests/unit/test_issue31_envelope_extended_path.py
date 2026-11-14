"""Issue 31 item A: the obstacle envelope only acts on the extended path.

The range channel already extends the planned path by
`slow_distance_m + front_overhang_m` along the last tangent before it decides
whether a cluster is in the corridor. The camera channel used to fail closed for
any detection past the path end, which made the envelope act on objects that are
not on the road ahead. These tests pin the two channels to the same geometry, and
pin the in-path behaviour to the pre-change implementation loaded from git.
"""

from __future__ import annotations

import functools
import pathlib
import subprocess
import types

import pytest

from group2_autonomy.core import Detection, PerceptionResult
from group2_autonomy.planning.basic_planner import (
    OVERLAP_REASON_BEYOND_PATH_END,
    OVERLAP_REASON_NO_BOUNDS,
    OVERLAP_REASON_PATH_PROJECTION,
    OVERLAP_REASON_PATH_PROJECTION_EXTENDED,
    BasicPlanner,
)

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
PLANNER_SOURCE = "src/group2_autonomy/planning/basic_planner.py"

#: main just before PR #38 (the PR #37 merge commit). Pinned by SHA: a branch
#: name such as main moves past the change and silently compares new with new.
PRE_CHANGE_REVISION = "7163ab4180c73076bb58ce2cde283799f953a868"

CRUISE_MPS = 8.0
MINIMUM_MPS = 1.5
STOP_DISTANCE_M = 5.0
SLOW_DISTANCE_M = 10.0
FRONT_OVERHANG_M = 3.6775
MARGIN_M = 0.35
HALF_WIDTH_M = 1.75
ENVELOPE_DECEL_MPS2 = 2.5

EXTENSION_M = SLOW_DISTANCE_M + FRONT_OVERHANG_M

#: 10 m straight along the ego axis: the path end is at x = 10.
STRAIGHT_PATH = ((0.0, 0.0), (5.0, 0.0), (10.0, 0.0))
#: The last segment turns 45 degrees, so an extension along +x would be wrong.
CURVED_PATH = ((0.0, 0.0), (6.0, 0.0), (10.0, 4.0))


def planner(**kwargs) -> BasicPlanner:
    return BasicPlanner(
        cruise_speed_mps=CRUISE_MPS,
        minimum_speed_mps=MINIMUM_MPS,
        stop_distance_m=STOP_DISTANCE_M,
        slow_distance_m=SLOW_DISTANCE_M,
        obstacle_lane_margin_m=MARGIN_M,
        front_overhang_m=FRONT_OVERHANG_M,
        **kwargs,
    )


def detection(distance_m, lateral_bounds_m=(-0.5, 0.5)) -> Detection:
    return Detection(
        bounding_box=(0.0, 0.0, 40.0, 40.0),
        class_name="vehicle",
        confidence=0.9,
        distance_m=distance_m,
        lateral_bounds_m=lateral_bounds_m,
    )


def rule_speed(clearance_m: float) -> float:
    """The slow-band rule of _speed_from_obstacles, before the envelope."""
    if clearance_m >= SLOW_DISTANCE_M:
        return CRUISE_MPS
    ratio = (clearance_m - STOP_DISTANCE_M) / (SLOW_DISTANCE_M - STOP_DISTANCE_M)
    return max(MINIMUM_MPS, CRUISE_MPS * ratio)


def envelope_speed(clearance_m: float) -> float:
    return (2.0 * ENVELOPE_DECEL_MPS2 * max(0.0, clearance_m - STOP_DISTANCE_M)) ** 0.5


def speed_for(item: Detection, path=STRAIGHT_PATH, **kwargs) -> float:
    instance = planner(**kwargs)
    perception = PerceptionResult(timestamp=1.0, detections=(item,))
    return float(instance._speed_from_obstacles(perception, path, corridor_path=path))


def test_a_detection_outside_the_extended_corridor_does_not_limit_the_speed() -> None:
    """Beyond the path end but off the road ahead: no overlap, cruise speed."""
    item = detection(15.0, lateral_bounds_m=(4.0, 5.0))
    instance = planner()
    overlaps, reason = instance._obstacle_overlaps_path_detail(item, STRAIGHT_PATH)
    assert overlaps is False
    assert reason == OVERLAP_REASON_PATH_PROJECTION_EXTENDED
    assert speed_for(item) == CRUISE_MPS
    assert instance.last_fail_closed_overlap_count == 0


def test_a_detection_on_the_extended_path_keeps_the_envelope() -> None:
    """Beyond the path end and on the road ahead: overlap, envelope unchanged."""
    distance_m = 12.0
    item = detection(distance_m, lateral_bounds_m=(-0.5, 0.5))
    instance = planner(obstacle_envelope_decel_mps2=ENVELOPE_DECEL_MPS2)
    overlaps, reason = instance._obstacle_overlaps_path_detail(item, STRAIGHT_PATH)
    assert overlaps is True
    assert reason == OVERLAP_REASON_PATH_PROJECTION_EXTENDED
    clearance = distance_m - FRONT_OVERHANG_M
    expected = min(rule_speed(clearance), envelope_speed(clearance))
    assert speed_for(
        item, obstacle_envelope_decel_mps2=ENVELOPE_DECEL_MPS2
    ) == expected
    assert instance.last_fail_closed_overlap_count == 0


def test_a_detection_past_the_extension_end_still_fails_closed() -> None:
    item = detection(STRAIGHT_PATH[-1][0] + EXTENSION_M + 1.0, lateral_bounds_m=(0.0, 1.0))
    instance = planner()
    overlaps, reason = instance._obstacle_overlaps_path_detail(item, STRAIGHT_PATH)
    assert overlaps is True
    assert reason == OVERLAP_REASON_BEYOND_PATH_END
    # Still counted as an undecidable overlap, i.e. the envelope may act on it.
    perception = PerceptionResult(timestamp=1.0, detections=(item,))
    instance._speed_from_obstacles(perception, STRAIGHT_PATH, corridor_path=STRAIGHT_PATH)
    assert instance.last_fail_closed_overlap_count == 1


def test_a_detection_without_lateral_bounds_still_fails_closed_beyond_the_end() -> None:
    item = detection(15.0, lateral_bounds_m=None)
    instance = planner()
    overlaps, reason = instance._obstacle_overlaps_path_detail(item, STRAIGHT_PATH)
    assert overlaps is True
    assert reason == OVERLAP_REASON_NO_BOUNDS


def test_a_detection_behind_the_path_start_still_fails_closed() -> None:
    instance = planner()
    overlaps, reason = instance._obstacle_overlaps_path_detail(
        detection(2.0), ((5.0, 0.0), (10.0, 0.0))
    )
    assert overlaps is True
    assert reason == OVERLAP_REASON_BEYOND_PATH_END


def test_the_extension_follows_the_last_tangent_not_the_x_axis() -> None:
    """A 45 degree final segment moves the corridor off the +x line."""
    # On the tangent: the extension passes through (15, 9), so a detection
    # centred on 9 m lateral is inside it.
    on_tangent = detection(15.0, lateral_bounds_m=(8.5, 9.5))
    instance = planner()
    overlaps, reason = instance._obstacle_overlaps_path_detail(on_tangent, CURVED_PATH)
    assert overlaps is True
    assert reason == OVERLAP_REASON_PATH_PROJECTION_EXTENDED

    # At the same forward distance but on the +x line (lateral 4), which is
    # where a naive +x extension would put the corridor: outside the tangent.
    on_x_axis = detection(15.0, lateral_bounds_m=(3.5, 4.5))
    overlaps, reason = instance._obstacle_overlaps_path_detail(on_x_axis, CURVED_PATH)
    assert overlaps is False
    assert reason == OVERLAP_REASON_PATH_PROJECTION_EXTENDED


# --------------------------------------------------------------------------
# In-path detections: the new projection must be the old one, bit for bit.
# --------------------------------------------------------------------------


@functools.lru_cache(maxsize=1)
def _pre_change_module() -> types.ModuleType:
    """Load the pinned pre-change basic_planner.py, without hand-copying."""
    completed = subprocess.run(
        ["git", "show", f"{PRE_CHANGE_REVISION}:{PLANNER_SOURCE}"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    if completed.returncode != 0:
        pytest.skip(
            "pinned pre-change revision unavailable: " + completed.stderr.strip()
        )
    module = types.ModuleType("group2_autonomy.planning._basic_planner_pre_change")
    module.__package__ = "group2_autonomy.planning"
    module.__file__ = f"<git show {PRE_CHANGE_REVISION}:{PLANNER_SOURCE}>"
    exec(compile(completed.stdout, module.__file__, "exec"), module.__dict__)  # noqa: S102
    return module


@pytest.mark.parametrize("distance_m", [2.0, 4.0, 6.0, 8.0, 10.0])
@pytest.mark.parametrize(
    "lateral_bounds_m",
    [(-0.5, 0.5), (1.0, 2.0), (4.5, 5.5), (-4.0, -3.5)],
)
def test_in_path_detections_return_the_pre_change_answer(
    distance_m, lateral_bounds_m
) -> None:
    item = detection(distance_m, lateral_bounds_m)
    perception = PerceptionResult(timestamp=1.0, detections=(item,))
    old_module = _pre_change_module()
    old = old_module.BasicPlanner(
        cruise_speed_mps=CRUISE_MPS,
        minimum_speed_mps=MINIMUM_MPS,
        stop_distance_m=STOP_DISTANCE_M,
        slow_distance_m=SLOW_DISTANCE_M,
        obstacle_lane_margin_m=MARGIN_M,
        front_overhang_m=FRONT_OVERHANG_M,
    )
    new = planner()
    assert new._obstacle_overlaps_path_detail(item, STRAIGHT_PATH)[0] is (
        old._obstacle_overlaps_path_detail(item, STRAIGHT_PATH)[0]
    )
    assert new._speed_from_obstacles(
        perception, STRAIGHT_PATH, corridor_path=STRAIGHT_PATH
    ) == old._speed_from_obstacles(
        perception, STRAIGHT_PATH, corridor_path=STRAIGHT_PATH
    )


def test_an_in_path_detection_still_reports_the_plain_projection() -> None:
    instance = planner()
    _overlaps, reason = instance._obstacle_overlaps_path_detail(
        detection(8.0), STRAIGHT_PATH
    )
    assert reason == OVERLAP_REASON_PATH_PROJECTION


def test_a_detection_exactly_at_the_path_end_is_still_a_plain_projection() -> None:
    """The boundary: x == max(path x) is covered by the last segment."""
    instance = planner()
    _overlaps, reason = instance._obstacle_overlaps_path_detail(
        detection(STRAIGHT_PATH[-1][0], lateral_bounds_m=(2.0, 3.0)), STRAIGHT_PATH
    )
    assert reason == OVERLAP_REASON_PATH_PROJECTION
