"""The local path must not start behind the ego (issue 31 round 2, R2).

navigation_guidance builds the local path from the nearest route waypoint and
only then inserts (0, 0). When that waypoint is already behind the car, the
source path runs origin -> behind -> ahead, a 180 degree reversal that
BasicPlanner._speed_from_path_curvature reads as a severe bend. These tests pin
the fix: the leading behind-ego points are dropped, except when the point is the
source waypoint of a pending lane change or when dropping would empty the path.

The pre-fix implementation is loaded from git, not copied.
"""

from __future__ import annotations

import functools
import itertools
import math
import pathlib
import subprocess
import sys
import types

import pytest

CONTROLLERS = pathlib.Path(__file__).resolve().parents[1] / "controllers" / "group2_demo"
sys.path.insert(0, str(CONTROLLERS))

from navigation_guidance import make_instruction

from group2_autonomy.planning.basic_planner import BasicPlanner

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
SOURCE_PATH = "examples/webots_demo/controllers/group2_demo/navigation_guidance.py"

#: main just before PR #38 (the PR #37 merge commit). Pinned by SHA: a branch
#: name such as main moves past the change and silently compares new with new.
PRE_CHANGE_REVISION = "7163ab4180c73076bb58ce2cde283799f953a868"

NORTH = math.pi / 2.0


def waypoint(identifier: str, x: float, y: float, lane: str) -> dict:
    return {"id": identifier, "x": x, "y": y, "heading_rad": NORTH, "lane_id": lane}


def follow_route(points: list[dict]) -> dict:
    return {
        "destination_id": "TEST",
        "waypoints": points,
        "edges": [
            {"from": first["id"], "to": second["id"], "type": "follow"}
            for first, second in itertools.pairwise(points)
        ],
    }


def change_route() -> dict:
    points = [
        waypoint("A", 0.0, 0.0, "L0"),
        waypoint("B", 0.0, 3.0, "L0"),
        waypoint("C", 3.5, 3.0, "L1"),
        waypoint("D", 3.5, 6.0, "L1"),
        waypoint("E", 3.5, 9.0, "L1"),
    ]
    return {
        "destination_id": "TEST",
        "waypoints": points,
        "edges": [
            {"from": "A", "to": "B", "type": "follow"},
            {"from": "B", "to": "C", "type": "change_right",
             "from_lane_id": "L0", "to_lane_id": "L1", "crossing_side": "right"},
            {"from": "C", "to": "D", "type": "follow"},
            {"from": "D", "to": "E", "type": "follow"},
        ],
    }


def state(x: float, y: float):
    return types.SimpleNamespace(position=(x, y), heading_rad=NORTH, speed_mps=5.0)


@functools.lru_cache(maxsize=1)
def _pre_fix_module() -> types.ModuleType:
    completed = subprocess.run(
        ["git", "show", f"{PRE_CHANGE_REVISION}:{SOURCE_PATH}"],
        cwd=REPO_ROOT, capture_output=True, text=True, check=False,
    )
    if completed.returncode != 0:
        pytest.skip(
            "pinned pre-change revision unavailable: " + completed.stderr.strip()
        )
    module = types.ModuleType("navigation_guidance_pre_fix")
    module.__file__ = f"<git show {PRE_CHANGE_REVISION}:{SOURCE_PATH}>"
    sys.modules[module.__name__] = module
    exec(compile(completed.stdout, module.__file__, "exec"), module.__dict__)  # noqa: S102
    return module


def old_instruction(route: dict, position):
    return _pre_fix_module().make_instruction(route, state(*position))[0]


def new_instruction(route: dict, position):
    return make_instruction(route, state(*position))[0]


def straight_run_route() -> dict:
    return follow_route([
        waypoint("A", 0.0, 0.0, "L0"),
        waypoint("B", 0.0, 3.0, "L0"),
        waypoint("C", 0.0, 6.0, "L0"),
        waypoint("D", 0.0, 9.0, "L0"),
        waypoint("E", 0.0, 12.0, "L0"),
    ])


def test_a_waypoint_just_passed_is_dropped_and_the_path_is_straight() -> None:
    """No pre-change baseline needed: the fixed path starts ahead of the ego."""
    instruction = new_instruction(straight_run_route(), (0.0, 3.15))
    local = instruction.local_path_m
    assert local[0] == (0.0, 0.0)
    assert local[1][0] > 0.0
    assert local[1][0] == pytest.approx(2.85)
    planner = BasicPlanner(cruise_speed_mps=25.0)
    assert planner._speed_from_path_curvature(local) == 25.0


def test_the_pre_change_path_started_behind_the_ego() -> None:
    """Needs the pinned pre-change revision; skips when git cannot provide it."""
    old_local = old_instruction(straight_run_route(), (0.0, 3.15)).local_path_m
    assert old_local[1][0] == pytest.approx(-0.15)
    old_angles = _turn_angles(old_local)
    assert max(old_angles) > 170.0
    planner = BasicPlanner(cruise_speed_mps=25.0)
    assert planner._speed_from_path_curvature(old_local) < 8.0


def _turn_angles(points) -> list[float]:
    angles = []
    for first, second, third in zip(points, points[1:], points[2:]):
        v1 = (second[0] - first[0], second[1] - first[1])
        v2 = (third[0] - second[0], third[1] - second[1])
        if math.hypot(*v1) < 1e-9 or math.hypot(*v2) < 1e-9:
            continue
        cross = v1[0] * v2[1] - v1[1] * v2[0]
        dot = v1[0] * v2[0] + v1[1] * v2[1]
        angles.append(abs(math.degrees(math.atan2(cross, dot))))
    return angles


@pytest.mark.parametrize("position", [(0.0, 3.0), (0.0, 2.7), (0.0, 2.999999999)])
def test_on_or_before_the_waypoint_is_unchanged(position) -> None:
    route = follow_route([
        waypoint("A", 0.0, 0.0, "L0"),
        waypoint("B", 0.0, 3.0, "L0"),
        waypoint("C", 0.0, 6.0, "L0"),
        waypoint("D", 0.0, 9.0, "L0"),
    ])
    assert new_instruction(route, position).local_path_m == (
        old_instruction(route, position).local_path_m
    )


def test_a_pending_change_source_behind_the_ego_is_kept() -> None:
    route = change_route()
    new = new_instruction(route, (0.0, 3.15))
    old = old_instruction(route, (0.0, 3.15))
    assert new.local_path_m == old.local_path_m
    assert new.local_path_m[1][0] < 0.0
    assert [edge.edge_key for edge in new.local_edges] == [
        edge.edge_key for edge in old.local_edges
    ]


def test_a_single_behind_point_falls_back_to_the_old_behaviour() -> None:
    route = follow_route([
        waypoint("A", 0.0, 0.0, "L0"),
        waypoint("B", 0.0, 3.0, "L0"),
    ])
    new = new_instruction(route, (0.0, 3.15))
    old = old_instruction(route, (0.0, 3.15))
    assert new.local_path_m == old.local_path_m
    assert len(new.local_path_m) == 2


def test_edges_stay_aligned_with_the_kept_points() -> None:
    route = follow_route([
        waypoint("A", 0.0, 0.0, "L0"),
        waypoint("B", 0.0, 3.0, "L0"),
        waypoint("C", 0.0, 6.0, "L0"),
        waypoint("D", 0.0, 9.0, "L0"),
        waypoint("E", 0.0, 12.0, "L0"),
    ])
    instruction = new_instruction(route, (0.0, 6.15))
    local = instruction.local_path_m
    edges = instruction.local_edges
    assert len(edges) == len(local) - 2
    for offset, edge in enumerate(edges):
        assert edge.source_path_index == offset + 1
        assert edge.from_waypoint_id is not None and edge.to_waypoint_id is not None
        if offset:
            assert edge.from_waypoint_id == edges[offset - 1].to_waypoint_id
        # On this straight route the ego sits on the centreline, so the
        # remaining distance to an edge source equals that point's forward
        # coordinate in the vehicle frame.
        assert edge.distance_to_m == pytest.approx(local[offset + 1][0], abs=1e-6)
    assert local[1][0] == pytest.approx(2.85)
