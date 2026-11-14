"""Tests for lane detection backend construction."""

from pathlib import Path

import pytest

from group2_autonomy.perception import lane_backend
from group2_autonomy.perception.lane import LaneDetector
from group2_autonomy.perception.lane_backend import create_lane_detector


def test_create_lane_detector_defaults_to_classical() -> None:
    """Classical detection should remain the default backend."""

    detector = create_lane_detector()

    assert isinstance(detector, LaneDetector)


def test_create_lane_detector_rejects_unknown_backend() -> None:
    """Unknown backend names should fail clearly."""

    with pytest.raises(
        ValueError,
        match="lane backend must be",
    ):
        create_lane_detector(backend="unknown")


def test_deep_backend_requires_checkpoint() -> None:
    """Deep-learning construction requires an explicit checkpoint."""

    with pytest.raises(
        ValueError,
        match="checkpoint_path is required",
    ):
        create_lane_detector(
            backend="deep_learning",
        )


def test_deep_backend_forwards_configuration(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Deep backend settings should be forwarded to its builder."""

    calls: dict[str, object] = {}
    expected_detector = object()

    def fake_builder(
        *,
        checkpoint_path: Path,
        device: str | None,
        fallback_lane_width_m: float,
    ) -> object:
        calls["checkpoint_path"] = checkpoint_path
        calls["device"] = device
        calls["fallback_lane_width_m"] = fallback_lane_width_m
        return expected_detector

    monkeypatch.setattr(
        lane_backend,
        "_build_deep_learning_lane_detector",
        fake_builder,
    )

    detector = create_lane_detector(
        backend="deep_learning",
        checkpoint_path="checkpoints/test.pt",
        device="cuda",
        fallback_lane_width_m=4.0,
    )

    assert detector is expected_detector
    assert calls == {
        "checkpoint_path": Path("checkpoints/test.pt"),
        "device": "cuda",
        "fallback_lane_width_m": 4.0,
    }


def test_multitask_corridor_backend_forwards_configuration(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Multi-task checkpoint and device should reach the corridor builder."""

    calls: dict[str, object] = {}
    expected_detector = object()

    def fake_builder(
        *,
        checkpoint_path: Path,
        device: str | None,
        use_cuda_amp: bool = False,
    ) -> object:
        calls["use_cuda_amp"] = use_cuda_amp
        calls["checkpoint_path"] = checkpoint_path
        calls["device"] = device
        return expected_detector

    monkeypatch.setattr(
        lane_backend,
        "_build_multitask_corridor_lane_detector",
        fake_builder,
    )

    detector = create_lane_detector(
        backend="multitask_corridor",
        checkpoint_path="checkpoints/road_perception/test.pt",
        device="cuda",
    )

    assert detector is expected_detector
    assert calls == {
        "checkpoint_path": Path("checkpoints/road_perception/test.pt"),
        "device": "cuda",
        "use_cuda_amp": False,
    }


def test_multitask_corridor_backend_requires_checkpoint() -> None:
    """Corridor inference cannot start without its exported checkpoint."""

    with pytest.raises(ValueError, match="multitask_corridor"):
        create_lane_detector(backend="multitask_corridor")
