"""Normal truth publisher cadence and fault-test invariants."""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

CONTROLLER = Path(__file__).resolve().parents[1] / 'controllers' / 'lane_change_truth'
if str(CONTROLLER) not in sys.path:
    sys.path.insert(0, str(CONTROLLER))

from lane_change_truth import truth_publish_stride, truth_step_ms


@pytest.mark.parametrize(('timestep_ms', 'expected_stride'), [
    (10, 5), (16, 4), (20, 3), (25, 2), (50, 1), (100, 1),
])
def test_normal_demo_cadence(timestep_ms, expected_stride):
    actual = truth_publish_stride(timestep_ms)
    assert actual == expected_stride
    assert actual * timestep_ms < 150


@pytest.mark.parametrize('timestep_ms', [10, 16, 20, 25, 50, 100])
def test_issue22_scenario_does_not_skip_any_physics_steps(timestep_ms):
    assert truth_publish_stride(timestep_ms, test_mode=True) == 1


@pytest.mark.parametrize('bad', [0, -10, 2.5, True, None])
def test_bad_timesteps_rejected(bad):
    with pytest.raises(ValueError, match='positive integer'):
        truth_publish_stride(bad)


@pytest.mark.parametrize(('timestep_ms', 'expected_step_ms'), [
    (10, 50), (16, 64), (20, 60), (25, 50), (50, 50), (100, 100),
])
def test_normal_supervisor_step_is_one_publish_period(timestep_ms, expected_step_ms):
    """Normal mode must block the simulator once per published packet."""
    stride = truth_publish_stride(timestep_ms)
    assert truth_step_ms(timestep_ms) == expected_step_ms
    assert truth_step_ms(timestep_ms) == timestep_ms * stride
    # The receiver rejects packets older than 0.15 s, so one wake-up must not
    # exceed the publish period that was already accepted at 20 Hz.
    assert truth_step_ms(timestep_ms) < 150


@pytest.mark.parametrize('timestep_ms', [10, 16, 20, 25, 50, 100])
def test_test_mode_keeps_the_physics_step(timestep_ms):
    """The issue-21/22 matrices need one packet per physics step."""
    assert truth_step_ms(timestep_ms, test_mode=True) == timestep_ms
    assert truth_publish_stride(timestep_ms, test_mode=True) == 1


@pytest.mark.parametrize('bad', [0, -10, 2.5, True, None])
def test_step_selection_rejects_bad_timesteps(bad):
    with pytest.raises(ValueError, match='positive integer'):
        truth_step_ms(bad)
