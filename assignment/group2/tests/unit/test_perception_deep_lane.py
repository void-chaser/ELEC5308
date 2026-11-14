"""Unit tests for deep-learning lane geometry integration."""

from __future__ import annotations

from collections.abc import Iterator

import numpy as np
import pytest

from group2_autonomy.core.types import ImageFrame
from group2_autonomy.perception.deep_lane import DeepLearningLaneDetector
from group2_autonomy.perception.lane_postprocessing import PixelLaneBoundaries


class FakeLaneModel:
    """Return a deterministic probability map without loading a checkpoint."""

    def __init__(self) -> None:
        self.calls = 0

    def predict_probability(self, frame: ImageFrame) -> np.ndarray:
        self.calls += 1
        return np.zeros(frame.image.shape[:2], dtype=np.float32)


class FakeLanePostProcessor:
    """Return a configured sequence of pixel-space lane boundaries."""

    def __init__(self, results: tuple[PixelLaneBoundaries, ...]) -> None:
        self._results: Iterator[PixelLaneBoundaries] = iter(results)
        self.calls = 0

    def extract(self, probability_map: np.ndarray) -> PixelLaneBoundaries:
        self.calls += 1
        return next(self._results)


def _make_frame(*, timestamp: float = 0.0, camera_info: bool = True) -> ImageFrame:
    metadata = None

    if camera_info:
        metadata = {
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        }

    return ImageFrame(
        image=np.zeros((480, 640, 3), dtype=np.uint8),
        timestamp=timestamp,
        frame_id=max(0, round(timestamp * 10.0)),
        camera_info=metadata,
    )


def _pixel_boundaries(*, left: bool, right: bool, confidence: float = 1.0) -> PixelLaneBoundaries:
    left_boundary = ((200.0, 470.0), (220.0, 400.0)) if left else ()
    right_boundary = ((440.0, 470.0), (420.0, 400.0)) if right else ()

    return PixelLaneBoundaries(
        left_boundary=left_boundary,
        right_boundary=right_boundary,
        confidence=confidence,
    )


def _set_projected_results(
    monkeypatch: pytest.MonkeyPatch,
    detector: DeepLearningLaneDetector,
    results: tuple[tuple[tuple[float, float], ...], ...],
) -> None:
    projected_results = iter(results)
    monkeypatch.setattr(
        detector,
        "_project_boundary",
        lambda *args, **kwargs: next(projected_results),
    )


def _assert_points_close(
    actual: tuple[tuple[float, float], ...],
    expected: tuple[tuple[float, float], ...],
) -> None:
    np.testing.assert_allclose(
        np.asarray(actual, dtype=float),
        np.asarray(expected, dtype=float),
    )


def test_dual_boundaries_measure_width_and_history_handles_left_only(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A later single boundary should reuse the last measured lane width."""
    model = FakeLaneModel()
    postprocessor = FakeLanePostProcessor(
        (
            _pixel_boundaries(left=True, right=True),
            _pixel_boundaries(left=True, right=False, confidence=0.5),
        )
    )
    detector = DeepLearningLaneDetector(
        model=model,
        postprocessor=postprocessor,
        fallback_lane_width_m=4.0,
    )

    left = ((4.0, 2.0), (6.0, 2.1), (8.0, 2.2))
    right = ((4.0, -1.0), (6.0, -0.9), (8.0, -0.8))
    later_left = ((4.0, 2.3), (6.0, 2.4), (8.0, 2.5))

    _set_projected_results(
        monkeypatch,
        detector,
        (left, right, later_left, ()),
    )

    dual_result = detector.detect(_make_frame(timestamp=0.0))
    single_result = detector.detect(_make_frame(timestamp=0.5))

    _assert_points_close(dual_result.centreline, ((4.0, 0.5), (6.0, 0.6), (8.0, 0.7)))
    assert dual_result.confidence == pytest.approx(1.0)
    assert dual_result.lateral_offset_m == pytest.approx(0.5)
    assert single_result.lateral_offset_m == pytest.approx(0.8)
    _assert_points_close(single_result.centreline, ((4.0, 0.8), (6.0, 0.9), (8.0, 1.0)))
    assert single_result.confidence == pytest.approx(0.5)
    assert model.calls == 2
    assert postprocessor.calls == 2


def test_right_only_uses_recent_measured_width(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A right boundary should shift left by half the recent measured width."""
    detector = DeepLearningLaneDetector(
        model=FakeLaneModel(),
        postprocessor=FakeLanePostProcessor(
            (
                _pixel_boundaries(left=True, right=True),
                _pixel_boundaries(left=False, right=True, confidence=0.5),
            )
        ),
        fallback_lane_width_m=4.0,
    )

    left = ((4.0, 2.0), (6.0, 2.0), (8.0, 2.0))
    right = ((4.0, -1.0), (6.0, -1.0), (8.0, -1.0))
    later_right = ((4.0, -1.2), (6.0, -1.1), (8.0, -1.0))

    _set_projected_results(
        monkeypatch,
        detector,
        (left, right, (), later_right),
    )

    detector.detect(_make_frame(timestamp=0.0))
    result = detector.detect(_make_frame(timestamp=0.5))

    _assert_points_close(result.centreline, ((4.0, 0.3), (6.0, 0.4), (8.0, 0.5)))
    assert result.confidence == pytest.approx(0.5)


def test_single_boundary_uses_configured_fallback_without_history(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The configurable fallback must replace any hard-coded lane width."""
    detector = DeepLearningLaneDetector(
        model=FakeLaneModel(),
        postprocessor=FakeLanePostProcessor(
            (_pixel_boundaries(left=True, right=False, confidence=0.5),)
        ),
        fallback_lane_width_m=4.0,
    )
    left = ((4.0, 2.5), (6.0, 2.6), (8.0, 2.7))
    _set_projected_results(monkeypatch, detector, (left, ()))

    result = detector.detect(_make_frame())

    _assert_points_close(result.centreline, ((4.0, 0.5), (6.0, 0.6), (8.0, 0.7)))


def test_expired_history_uses_fallback_width(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Stale width history must not survive indefinitely."""
    detector = DeepLearningLaneDetector(
        model=FakeLaneModel(),
        postprocessor=FakeLanePostProcessor(
            (
                _pixel_boundaries(left=True, right=True),
                _pixel_boundaries(left=True, right=False, confidence=0.5),
            )
        ),
        fallback_lane_width_m=4.0,
        max_width_history_age_s=2.0,
    )
    left = ((4.0, 2.0), (6.0, 2.0), (8.0, 2.0))
    right = ((4.0, -1.0), (6.0, -1.0), (8.0, -1.0))
    later_left = ((4.0, 2.5), (6.0, 2.5), (8.0, 2.5))
    _set_projected_results(monkeypatch, detector, (left, right, later_left, ()))

    detector.detect(_make_frame(timestamp=0.0))
    result = detector.detect(_make_frame(timestamp=2.1))

    _assert_points_close(result.centreline, ((4.0, 0.5), (6.0, 0.5), (8.0, 0.5)))


def test_timestamp_reset_clears_width_history(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A simulator timestamp reset should discard geometry from the old run."""
    detector = DeepLearningLaneDetector(
        model=FakeLaneModel(),
        postprocessor=FakeLanePostProcessor(
            (
                _pixel_boundaries(left=True, right=True),
                _pixel_boundaries(left=True, right=False, confidence=0.5),
            )
        ),
        fallback_lane_width_m=4.0,
    )
    left = ((4.0, 2.0), (6.0, 2.0), (8.0, 2.0))
    right = ((4.0, -1.0), (6.0, -1.0), (8.0, -1.0))
    later_left = ((4.0, 2.5), (6.0, 2.5), (8.0, 2.5))
    _set_projected_results(monkeypatch, detector, (left, right, later_left, ()))

    detector.detect(_make_frame(timestamp=10.0))
    result = detector.detect(_make_frame(timestamp=1.0))

    _assert_points_close(result.centreline, ((4.0, 0.5), (6.0, 0.5), (8.0, 0.5)))


def test_dual_boundaries_interpolate_over_common_forward_range(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Differently sampled boundaries must not be paired with zip()."""
    detector = DeepLearningLaneDetector(
        model=FakeLaneModel(),
        postprocessor=FakeLanePostProcessor((_pixel_boundaries(left=True, right=True),)),
    )
    left = ((4.0, 2.0), (6.0, 2.0), (8.0, 2.0), (10.0, 2.0))
    right = ((6.0, -1.0), (8.0, -1.0), (10.0, -1.0), (12.0, -1.0))
    _set_projected_results(monkeypatch, detector, (left, right))

    result = detector.detect(_make_frame())

    _assert_points_close(result.centreline, ((6.0, 0.5), (8.0, 0.5), (10.0, 0.5)))


def test_low_valid_width_ratio_rejects_dual_geometry_and_history(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A small valid-width minority must not establish paired geometry."""
    detector = DeepLearningLaneDetector(
        model=FakeLaneModel(),
        postprocessor=FakeLanePostProcessor(
            (
                _pixel_boundaries(left=True, right=True),
                _pixel_boundaries(left=True, right=False, confidence=0.5),
            )
        ),
        fallback_lane_width_m=4.0,
    )

    left = tuple((float(forward_m), 2.0) for forward_m in range(1, 9))
    right = tuple(
        (
            float(forward_m),
            -1.0 if forward_m <= 2 else -8.0,
        )
        for forward_m in range(1, 9)
    )
    later_left = ((10.0, 2.0), (12.0, 2.0))

    _set_projected_results(
        monkeypatch,
        detector,
        (left, right, later_left, ()),
    )

    invalid_result = detector.detect(_make_frame(timestamp=0.0))
    single_result = detector.detect(_make_frame(timestamp=0.5))

    assert invalid_result.centreline == ()
    assert invalid_result.confidence == pytest.approx(0.0)
    assert invalid_result.lateral_offset_m is None
    _assert_points_close(
        single_result.centreline,
        ((10.0, 0.0), (12.0, 0.0)),
    )


def test_valid_width_ratio_caps_dual_geometry_confidence(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Accepted paired geometry should retain its valid-width ratio."""
    detector = DeepLearningLaneDetector(
        model=FakeLaneModel(),
        postprocessor=FakeLanePostProcessor((_pixel_boundaries(left=True, right=True),)),
    )

    left = tuple((float(forward_m), 2.0) for forward_m in range(1, 9))
    right = tuple(
        (
            float(forward_m),
            -1.0 if forward_m <= 4 else -8.0,
        )
        for forward_m in range(1, 9)
    )

    _set_projected_results(
        monkeypatch,
        detector,
        (left, right),
    )

    result = detector.detect(_make_frame())

    _assert_points_close(
        result.centreline,
        (
            (1.0, 0.5),
            (2.0, 0.5),
            (3.0, 0.5),
            (4.0, 0.5),
        ),
    )
    assert result.confidence == pytest.approx(0.5)


def test_custom_valid_width_ratio_threshold_rejects_geometry(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The configured valid-width ratio must control pair acceptance."""
    detector = DeepLearningLaneDetector(
        model=FakeLaneModel(),
        postprocessor=FakeLanePostProcessor((_pixel_boundaries(left=True, right=True),)),
        minimum_valid_width_ratio=0.75,
    )

    left = tuple((float(forward_m), 2.0) for forward_m in range(1, 5))
    right = tuple(
        (
            float(forward_m),
            -1.0 if forward_m <= 2 else -8.0,
        )
        for forward_m in range(1, 5)
    )

    _set_projected_results(
        monkeypatch,
        detector,
        (left, right),
    )

    result = detector.detect(_make_frame())

    assert result.centreline == ()
    assert result.confidence == pytest.approx(0.0)


def test_invalid_dual_geometry_does_not_replace_width_history(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """An implausible dual detection must not poison recent width history."""
    detector = DeepLearningLaneDetector(
        model=FakeLaneModel(),
        postprocessor=FakeLanePostProcessor(
            (
                _pixel_boundaries(left=True, right=True),
                _pixel_boundaries(left=True, right=True),
                _pixel_boundaries(left=True, right=False, confidence=0.5),
            )
        ),
        fallback_lane_width_m=4.0,
    )
    good_left = ((4.0, 2.0), (6.0, 2.0), (8.0, 2.0))
    good_right = ((4.0, -1.0), (6.0, -1.0), (8.0, -1.0))
    bad_left = ((4.0, 5.0), (6.0, 5.0), (8.0, 5.0))
    bad_right = ((4.0, -5.0), (6.0, -5.0), (8.0, -5.0))
    later_left = ((4.0, 2.0), (6.0, 2.0), (8.0, 2.0))
    _set_projected_results(
        monkeypatch,
        detector,
        (good_left, good_right, bad_left, bad_right, later_left, ()),
    )

    detector.detect(_make_frame(timestamp=0.0))
    invalid_result = detector.detect(_make_frame(timestamp=0.5))
    single_result = detector.detect(_make_frame(timestamp=1.0))

    assert invalid_result.centreline == ()
    assert invalid_result.confidence == pytest.approx(0.0)
    assert invalid_result.lateral_offset_m is None
    _assert_points_close(single_result.centreline, ((4.0, 0.5), (6.0, 0.5), (8.0, 0.5)))


def test_projection_downgrade_caps_confidence_at_single_boundary(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Confidence should reflect boundaries remaining after projection."""
    detector = DeepLearningLaneDetector(
        model=FakeLaneModel(),
        postprocessor=FakeLanePostProcessor(
            (_pixel_boundaries(left=True, right=True, confidence=0.9),)
        ),
    )
    left = ((4.0, 2.0), (6.0, 2.0), (8.0, 2.0))
    _set_projected_results(monkeypatch, detector, (left, ((4.0, -1.0),)))

    result = detector.detect(_make_frame())

    assert result.right_boundary == ()
    assert result.centreline
    assert result.confidence == pytest.approx(0.5)


def test_invalid_metadata_skips_inference() -> None:
    """The expensive model should not run without usable projection metadata."""
    model = FakeLaneModel()
    postprocessor = FakeLanePostProcessor((_pixel_boundaries(left=True, right=True),))
    detector = DeepLearningLaneDetector(model=model, postprocessor=postprocessor)

    result = detector.detect(_make_frame(camera_info=False))

    assert result.left_boundary == ()
    assert result.right_boundary == ()
    assert result.centreline == ()
    assert result.confidence == pytest.approx(0.0)
    assert model.calls == 0
    assert postprocessor.calls == 0


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("fallback_lane_width_m", 0.0),
        ("fallback_lane_width_m", float("nan")),
        ("max_width_history_age_s", -1.0),
        ("maximum_lane_width_m", float("inf")),
        ("minimum_valid_width_ratio", 0.0),
        ("minimum_valid_width_ratio", 1.01),
        ("minimum_valid_width_ratio", float("nan")),
    ],
)
def test_deep_lane_detector_rejects_invalid_configuration(
    field: str,
    value: float,
) -> None:
    """Geometry configuration values must be finite and internally consistent."""
    kwargs = {field: value}

    with pytest.raises(ValueError):
        DeepLearningLaneDetector(
            model=FakeLaneModel(),
            postprocessor=FakeLanePostProcessor(()),
            **kwargs,
        )
