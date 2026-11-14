"""Fixed-map waypoint outcomes must be judged from ego motion, not route output."""

import math

import pytest

from group2_autonomy.scoring import measurements_from_waypoint_cases


def _case():
    return {
        "scenario_id": "right_turn",
        "initial_pose_m": [0, 0],
        "checkpoints": [
            {"position_m": [1, 0], "radius_m": .2, "heading_rad": 0},
            {"position_m": [1, -1], "radius_m": .2,
             "heading_rad": -math.pi / 2},
        ],
        "turn_exit_checkpoint_indices": [1],
        "goal": {"position_m": [1, -2], "radius_m": .2,
                 "heading_rad": -math.pi / 2, "max_speed_mps": .5},
        "reference_path_m": [[0, 0], [1, 0], [1, -2]],
    }


def _row(time, x, y, heading=0, speed=1):
    return {"timestamp": time, "position_m": [x, y],
            "heading_rad": heading, "speed_mps": speed}


def test_waypoint_case_scores_completed_right_turn():
    trace = [
        _row(0, 0, 0), _row(1, 1, 0),
        _row(2, 1, -1, -math.pi / 2),
        _row(3, 1, -2, -math.pi / 2, 0),
    ]

    metrics, details = measurements_from_waypoint_cases([trace], [_case()], "fixed case")

    assert metrics["checkpoint_pass_rate"]["value"] == 1
    assert metrics["correct_turn_rate"]["value"] == 1
    assert metrics["arrival_rate"]["value"] == 1
    assert metrics["lateral_error_p95_m"]["value"] == 0
    assert details[0]["arrival_time_s"] == 3


def test_waypoint_case_marks_straight_past_turn_as_failure():
    trace = [_row(0, 0, 0), _row(1, 1, 0),
             _row(2, 2, 0), _row(3, 3, 0)]

    metrics, details = measurements_from_waypoint_cases([trace], [_case()], "fixed case")

    assert metrics["checkpoint_pass_rate"]["value"] == .5
    assert metrics["correct_turn_rate"]["value"] == 0
    assert metrics["arrival_rate"]["value"] == 0
    assert details[0]["checkpoints_passed"] == 1
    assert details[0]["arrived"] is False


def test_waypoint_case_rejects_wrong_world_start():
    trace = [_row(0, 50, 50), _row(1, 51, 50)]

    with pytest.raises(ValueError, match="outside the expected world pose"):
        measurements_from_waypoint_cases([trace], [_case()], "fixed case")


def test_waypoint_case_rejects_wrong_exit_heading_and_rolling_goal():
    wrong_heading = [_row(0, 0, 0), _row(1, 1, 0),
                     _row(2, 1, -1, 0), _row(3, 1, -2, -math.pi / 2, 0)]
    metrics, _ = measurements_from_waypoint_cases([wrong_heading], [_case()], "fixed case")
    assert metrics["correct_turn_rate"]["value"] == 0
    assert metrics["arrival_rate"]["value"] == 0

    rolling_goal = [_row(0, 0, 0), _row(1, 1, 0),
                    _row(2, 1, -1, -math.pi / 2),
                    _row(3, 1, -2, -math.pi / 2, 1)]
    metrics, _ = measurements_from_waypoint_cases([rolling_goal], [_case()], "fixed case")
    assert metrics["correct_turn_rate"]["value"] == 1
    assert metrics["arrival_rate"]["value"] == 0
