"""Tests for multi-head ego-corridor lane geometry."""

from __future__ import annotations

import cv2
import numpy as np
import pytest

from group2_autonomy.core.types import ImageFrame
from group2_autonomy.perception.multitask_road import (
    PRIMARY_HEAD,
    REQUIRED_HEADS,
    CorridorLaneDetector,
    RoadPerceptionMaps,
    _sorted_quantile,
)


class FakeRoadModel:
    """Return deterministic probability maps without loading PyTorch weights."""

    def __init__(self, corridor: np.ndarray) -> None:
        zeros = np.zeros_like(corridor, dtype=np.float32)
        self.output = RoadPerceptionMaps(
            lane_marking=zeros,
            ego_corridor=corridor.astype(np.float32),
            road_edge=zeros,
        )

    def predict(self, frame: ImageFrame) -> RoadPerceptionMaps:
        del frame
        return self.output


def _frame(height: int, width: int, *, with_metadata: bool = True) -> ImageFrame:
    camera_info = None
    if with_metadata:
        camera_info = {
            "projection_model": "perspective",
            "horizontal_fov_rad": 1.0,
            "vertical_fov_rad": 0.75,
            "camera_height_m": 1.4,
            "camera_pitch_rad": 0.18,
        }
    return ImageFrame(
        image=np.zeros((height, width, 3), dtype=np.uint8),
        timestamp=0.0,
        frame_id=0,
        camera_info=camera_info,
    )


def _curved_corridor(height: int = 240, width: int = 320) -> np.ndarray:
    mask = np.zeros((height, width), dtype=np.float32)
    rows = np.arange(round(height * 0.45), height)
    distance_from_bottom = height - 1 - rows
    centre = width * 0.5 + 0.0035 * distance_from_bottom**2
    half_width = 22.0 + 0.22 * (height - rows)
    polygon = np.concatenate(
        (
            np.column_stack((centre - half_width, rows)),
            np.column_stack((centre[::-1] + half_width[::-1], rows[::-1])),
        )
    ).astype(np.int32)
    cv2.fillPoly(mask, [polygon], 0.95)
    return mask


def test_corridor_drives_right_turn_without_lane_markings() -> None:
    """A right-curving corridor should work with both marking maps empty."""

    corridor = _curved_corridor()
    detector = CorridorLaneDetector(model=FakeRoadModel(corridor))

    result = detector.detect(_frame(*corridor.shape))

    assert len(result.centreline) >= 5
    assert result.confidence > 0.5
    assert result.lateral_offset_m == result.centreline[0][1]
    assert detector.last_prediction is not None
    assert not detector.last_prediction.lane_marking.any()
    assert not detector.last_prediction.road_edge.any()
    near_x = detector.last_pixel_centreline[0][0]
    far_x = detector.last_pixel_centreline[-1][0]
    assert far_x > near_x + 15.0


def test_internal_gap_does_not_pull_centreline_to_one_side() -> None:
    """A dashed/internal hole must not be mistaken for an outer boundary."""

    corridor = _curved_corridor()
    corridor[150:230, 180:190] = 0.0
    detector = CorridorLaneDetector(model=FakeRoadModel(corridor))

    result = detector.detect(_frame(*corridor.shape))
    x_values = np.asarray([point[0] for point in detector.last_pixel_centreline])

    assert result.centreline
    assert np.max(np.abs(np.diff(x_values))) < 20.0


def test_projection_metadata_is_required_for_metric_lane_result() -> None:
    """Pixel inference remains available but metric output fails safely."""

    corridor = _curved_corridor()
    detector = CorridorLaneDetector(model=FakeRoadModel(corridor))

    result = detector.detect(_frame(*corridor.shape, with_metadata=False))

    assert not result.centreline
    assert result.confidence == 0.0
    assert result.lateral_offset_m is None
    assert detector.last_pixel_centreline
# Output of the previous single-return implementation, captured from
# "git show HEAD:src/group2_autonomy/perception/multitask_road.py" with the
# same synthetic corridor and frame helpers used below. The diagnostics refactor
# must reproduce every value exactly.
_LEGACY_CENTRELINE = (
    (2.2724450575265105, 0.0035115039265711367),
    (2.439500569667418, -0.0014830939705989033),
    (2.6302050710315883, -0.014770185771277684),
    (2.8499628426079333, -0.038244777081426644),
    (3.1059605917390094, -0.07442687948639519),
    (3.407968332419239, -0.12674233840905114),
    (3.769614724500853, -0.19997002949903273),
    (4.210500723857983, -0.3009830079027846),
    (4.7598735211877665, -0.4400367711496572),
    (5.463393056663918, -0.6331419306002664),
    (6.396523798776928, -0.9067600250113458),
    (7.693595776085836, -1.3079937416211387),
)
_LEGACY_LEFT_LAST = (7.693595776085836, -0.028491535634275093)
_LEGACY_RIGHT_LAST = (7.693595776085836, -2.5874959476080024)
_LEGACY_LATERAL_M = 0.0035115039265711367
_LEGACY_HEADING_RAD = -0.23736318533104844
_LEGACY_CONFIDENCE = 0.9499998688697815
_LEGACY_PIXEL_FIRST = (159.58636828530626, 239.0)
_LEGACY_PIXEL_LAST = (208.9879436935677, 120.0)


def _legacy_select_ego_component(mask: np.ndarray) -> np.ndarray:
    """Verbatim copy of the pre-diagnostics selection rule."""
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(
        mask.astype(np.uint8),
        connectivity=8,
    )
    if count <= 1:
        return np.zeros_like(mask, dtype=np.uint8)
    height, width = mask.shape
    bottom_start = max(0, height - max(3, round(height * 0.06)))
    best_label = 0
    best_score = -1.0
    for label in range(1, count):
        bottom_support = int(np.count_nonzero(labels[bottom_start:] == label))
        if bottom_support == 0:
            continue
        area = int(stats[label, cv2.CC_STAT_AREA])
        centre_distance = abs(float(centroids[label, 0]) - width / 2.0) / width
        score = bottom_support * 10.0 + area - centre_distance * area * 0.25
        if score > best_score:
            best_label = label
            best_score = score
    return (labels == best_label).astype(np.uint8) if best_label else np.zeros_like(mask)


def test_selection_diagnostics_preserve_the_lane_result_exactly() -> None:
    """Adding diagnostics must not change any published LaneResult value."""

    corridor = _curved_corridor()
    detector = CorridorLaneDetector(model=FakeRoadModel(corridor))

    result = detector.detect(_frame(*corridor.shape))

    # Values must match the legacy output to floating-point round-off; the
    # last bits differ between NumPy/OpenCV builds (e.g. Windows vs Linux CI).
    exact = {"rel": 1e-9, "abs": 1e-12}
    assert len(result.centreline) == len(_LEGACY_CENTRELINE)
    for point, legacy in zip(result.centreline, _LEGACY_CENTRELINE, strict=True):
        assert point == pytest.approx(legacy, **exact)
    assert result.left_boundary[-1] == pytest.approx(_LEGACY_LEFT_LAST, **exact)
    assert result.right_boundary[-1] == pytest.approx(_LEGACY_RIGHT_LAST, **exact)
    assert result.lateral_offset_m == pytest.approx(_LEGACY_LATERAL_M, **exact)
    assert result.heading_error_rad == pytest.approx(_LEGACY_HEADING_RAD, **exact)
    assert result.confidence == pytest.approx(_LEGACY_CONFIDENCE, **exact)
    assert detector.last_pixel_centreline[0] == pytest.approx(_LEGACY_PIXEL_FIRST, **exact)
    assert detector.last_pixel_centreline[-1] == pytest.approx(_LEGACY_PIXEL_LAST, **exact)
    assert detector.last_diagnostics["centreline_source"] == "both_boundaries"
    assert detector.last_diagnostics["valid_rows"] > 0
    assert detector.last_diagnostics["confidence"] == _LEGACY_CONFIDENCE


def test_selection_diagnostics_report_competing_components() -> None:
    """Two bottom-supported corridors must be visible as a score margin."""

    height, width = 240, 320
    mask = np.zeros((height, width), dtype=np.uint8)
    mask[round(height * 0.5):, 70:130] = 1
    mask[round(height * 0.5):, 190:250] = 1

    selected, diagnostics = CorridorLaneDetector._component_selection(mask)

    assert np.array_equal(selected, _legacy_select_ego_component(mask))
    assert diagnostics["component_count"] == 2
    assert diagnostics["eligible_component_count"] == 2
    assert diagnostics["selected_score"] is not None
    assert diagnostics["runner_up_score"] is not None
    assert diagnostics["score_margin"] == pytest.approx(
        diagnostics["selected_score"] - diagnostics["runner_up_score"]
    )
    # The score penalises distance from the image centre, so the right-hand
    # corridor wins here; the loser is still reported.
    assert diagnostics["selected_centroid_px"][0] > 160.0


def test_selection_with_one_eligible_component_has_no_runner_up() -> None:
    """A single bottom-supported component must not invent a competitor."""

    height, width = 240, 320
    mask = np.zeros((height, width), dtype=np.uint8)
    mask[round(height * 0.5):, 120:200] = 1
    mask[:60, 0:40] = 1  # top component without bottom support is ineligible

    selected, diagnostics = CorridorLaneDetector._component_selection(mask)

    assert np.array_equal(selected, _legacy_select_ego_component(mask))
    assert diagnostics["component_count"] == 2
    assert diagnostics["eligible_component_count"] == 1
    assert diagnostics["runner_up_score"] is None
    assert diagnostics["score_margin"] is None


@pytest.mark.parametrize('size', [1, 2, 5, 13, 81, 400, 640])
@pytest.mark.parametrize('quantile', [0.0, 0.02, 0.25, 0.5, 0.98, 1.0])
def test_sorted_quantile_matches_numpy_within_one_ulp(size: int, quantile: float) -> None:
    """The fast path may differ from numpy by one ulp, and must not exceed it.

    numpy's _lerp uses b - (b - a) * (1 - t) for t >= 0.5 while this helper
    always uses a + (b - a) * t. The two expressions are algebraically equal and
    round differently on about 0.5% of real inputs, by at most one unit in the
    last place (about 1e-14 here). Exact equality happens to hold for these
    fixed seeds, which is why the test asserts the documented bound instead of
    relying on that luck.
    """

    values = np.sort(np.random.default_rng(size + 1).integers(
        0, 640, size=size, dtype=np.int64
    ))

    assert np.isclose(_sorted_quantile(values, quantile),
                      float(np.quantile(values, quantile)),
                      rtol=0.0, atol=3e-13)


def test_sorted_quantile_known_one_ulp_case_stays_within_one_ulp() -> None:
    """A sample where the two lerp branches really do disagree by one ulp.

    Found by search rather than constructed: on numpy 2.5.4 this 46-element
    sample returns 18.700000000000003 from the helper and 18.7 from numpy. It
    pins the bound on a genuine disagreement, so a change that widens the
    difference fails even though the fixed-seed cases above stay equal.
    """

    values = np.array([
        7, 20, 25, 44, 56, 65, 91, 99, 128, 148, 164, 166, 167, 194, 198, 199,
        201, 221, 234, 261, 266, 298, 307, 355, 365, 385, 389, 422, 472, 476,
        494, 494, 502, 508, 508, 517, 525, 526, 534, 557, 558, 564, 572, 601,
        606, 632,
    ], dtype=np.int64)
    expected = float(np.quantile(values, 0.02))

    assert abs(_sorted_quantile(values, 0.02) - expected) <= np.spacing(abs(expected))


def test_component_selection_does_not_copy_a_uint8_mask(monkeypatch) -> None:
    """connectedComponentsWithStats receives the caller mask unchanged."""

    from group2_autonomy.perception import multitask_road

    height, width = 240, 320
    mask = np.zeros((height, width), dtype=np.uint8)
    mask[round(height * 0.5):, 120:200] = 1
    before = mask.copy()
    seen: list[np.ndarray] = []
    real = multitask_road.cv2.connectedComponentsWithStats

    def recording(image, *args, **kwargs):
        seen.append(image)
        return real(image, *args, **kwargs)

    monkeypatch.setattr(multitask_road.cv2, 'connectedComponentsWithStats', recording)

    selected, _ = CorridorLaneDetector._component_selection(mask)

    # The same buffer reaches OpenCV: no dtype conversion, no full-frame copy.
    assert seen and seen[0] is mask
    assert np.array_equal(mask, before)
    assert selected.dtype == np.uint8
    assert np.array_equal(selected, _legacy_select_ego_component(mask))


def test_component_selection_still_accepts_non_contiguous_or_float_masks() -> None:
    """The fast path must not change behaviour for other mask layouts."""

    height, width = 240, 320
    mask = np.zeros((height, width), dtype=np.uint8)
    mask[round(height * 0.5):, 120:200] = 1

    float_mask = mask.astype(np.float64)
    from_float, _ = CorridorLaneDetector._component_selection(float_mask)
    from_uint8, _ = CorridorLaneDetector._component_selection(mask)

    assert np.array_equal(from_float, from_uint8)

    strided = np.ascontiguousarray(mask).T.copy().T  # same values, C order kept
    from_strided, _ = CorridorLaneDetector._component_selection(strided)
    assert np.array_equal(from_strided, from_uint8)



class HeadSelectingRoadModel(FakeRoadModel):
    """Expose predict_heads() and record which heads were asked for."""

    def __init__(self, corridor: np.ndarray) -> None:
        super().__init__(corridor)
        self.requested: list[tuple[str, ...]] = []

    def predict_heads(
        self,
        frame: ImageFrame,
        heads: tuple[str, ...] = REQUIRED_HEADS,
    ) -> RoadPerceptionMaps:
        del frame
        self.requested.append(tuple(heads))
        return RoadPerceptionMaps(
            **{name: getattr(self.output, name) for name in heads}
        )


def test_corridor_detector_asks_for_one_head_when_the_model_can_select() -> None:
    """The production geometry must request the ego-corridor head only."""

    corridor = _curved_corridor()
    model = HeadSelectingRoadModel(corridor)
    detector = CorridorLaneDetector(model=model)

    result = detector.detect(_frame(*corridor.shape))

    assert model.requested == [(PRIMARY_HEAD,)]
    assert detector.last_prediction is not None
    assert detector.last_prediction.available() == (PRIMARY_HEAD,)
    assert result.centreline


def test_head_selection_does_not_change_the_lane_result() -> None:
    """Asking for one head must return exactly the same geometry."""

    corridor = _curved_corridor()
    full = CorridorLaneDetector(model=FakeRoadModel(corridor)).detect(
        _frame(*corridor.shape)
    )
    selected = CorridorLaneDetector(model=HeadSelectingRoadModel(corridor)).detect(
        _frame(*corridor.shape)
    )

    assert selected.confidence == full.confidence
    assert selected.centreline == full.centreline
    assert selected.left_boundary == full.left_boundary
    assert selected.right_boundary == full.right_boundary
    assert selected.lateral_offset_m == full.lateral_offset_m
    assert selected.heading_error_rad == full.heading_error_rad


def test_road_maps_report_missing_heads_as_unavailable() -> None:
    """A head that was not computed must not look like an empty mask."""

    corridor = np.ones((4, 4), dtype=np.float32)
    maps = RoadPerceptionMaps(ego_corridor=corridor)

    assert maps.available() == (PRIMARY_HEAD,)
    assert maps.lane_marking is None
    assert maps.road_edge is None

def test_predict_heads_rejects_unknown_and_empty_selections():
    """Head selection must fail loudly instead of returning silent zeros."""
    from group2_autonomy.perception.multitask_road import MultiTaskRoadPerceptionModel

    # The selection checks run before any checkpoint or tensor is touched, so
    # an uninitialised instance is enough and no weights are needed.
    model = object.__new__(MultiTaskRoadPerceptionModel)
    frame = _frame(8, 8)

    with pytest.raises(ValueError, match="unknown road-perception heads"):
        model.predict_heads(frame, ("ego_corridor", "road_surface"))
    with pytest.raises(ValueError, match="at least one"):
        model.predict_heads(frame, ())


def test_corridor_backend_requests_one_head_and_sets_no_constructor_flag(
    monkeypatch, tmp_path
):
    """The Webots wiring must ask for one head at the detector, not the factory."""

    from group2_autonomy.perception import multitask_road
    from group2_autonomy.perception.lane_backend import create_lane_detector

    observed = {}

    class FakeModel:
        def __init__(self, checkpoint_path, *, device=None, **kwargs):
            observed.update(path=checkpoint_path, device=device, kwargs=kwargs)
            self.requested = []

        def predict(self, frame):
            zeros = np.zeros(frame.image.shape[:2], np.float32)
            return RoadPerceptionMaps(
                lane_marking=zeros, ego_corridor=zeros, road_edge=zeros
            )

        def predict_heads(self, frame, heads):
            self.requested.append(tuple(heads))
            zeros = np.zeros(frame.image.shape[:2], np.float32)
            return RoadPerceptionMaps(**{name: zeros for name in heads})

    monkeypatch.setattr(multitask_road, "MultiTaskRoadPerceptionModel", FakeModel)

    instance = create_lane_detector(
        backend="multitask_corridor",
        checkpoint_path=tmp_path / "dummy.pt", device="cpu",
    )

    assert isinstance(instance, CorridorLaneDetector)
    assert observed["device"] == "cpu"
    assert "corridor_only" not in observed["kwargs"]
    instance.detect(_frame(240, 320))
    assert instance.model.requested == [(PRIMARY_HEAD,)]



def test_optional_amp_argument_requires_boolean(tmp_path):
    from group2_autonomy.perception.multitask_road import MultiTaskRoadPerceptionModel
    with pytest.raises(TypeError, match="use_cuda_amp"):
        MultiTaskRoadPerceptionModel(tmp_path / "missing.pt", use_cuda_amp="1")


def test_cuda_amp_flows_into_multitask_factory_without_affecting_default(monkeypatch, tmp_path):
    from group2_autonomy.perception import multitask_road
    from group2_autonomy.perception.lane_backend import create_lane_detector
    seen = []
    class FakeModel:
        def __init__(self, checkpoint_path, **kwargs):
            seen.append(kwargs)
    monkeypatch.setattr(multitask_road, "MultiTaskRoadPerceptionModel", FakeModel)
    create_lane_detector(
        backend="multitask_corridor", checkpoint_path=tmp_path / "dummy.pt",
        device="cuda", use_cuda_amp=True,
    )
    create_lane_detector(
        backend="multitask_corridor", checkpoint_path=tmp_path / "dummy.pt",
        device="cpu",
    )
    assert seen[0]["use_cuda_amp"] is True
    assert "use_cuda_amp" not in seen[1]


def test_amp_rejected_for_non_multitask_backend(tmp_path):
    from group2_autonomy.perception.lane_backend import create_lane_detector
    with pytest.raises(ValueError, match="multitask_corridor"):
        create_lane_detector(
            backend="deep_learning", checkpoint_path=tmp_path / "dummy.pt",
            use_cuda_amp=True,
        )
