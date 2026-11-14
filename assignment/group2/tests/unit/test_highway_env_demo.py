"""Tests for highway-env demo episode termination handling."""

from examples.highway_env_demo.highway_env_demo import _episode_finished


class FakeAdapter:
    """Minimal adapter exposing the latest highway-env step result."""

    def __init__(self, last_step_result=None) -> None:
        self.last_step_result = last_step_result


def test_episode_finished_is_false_before_first_step() -> None:
    """No simulator step should mean the episode is still active."""
    adapter = FakeAdapter()

    assert _episode_finished(adapter) is False


def test_episode_finished_detects_terminated_episode() -> None:
    """A terminated highway-env episode should be detected."""
    adapter = FakeAdapter(
        (None, 0.0, True, False, {}),
    )

    assert _episode_finished(adapter) is True


def test_episode_finished_detects_truncated_episode() -> None:
    """A truncated highway-env episode should be detected."""
    adapter = FakeAdapter(
        (None, 0.0, False, True, {}),
    )

    assert _episode_finished(adapter) is True