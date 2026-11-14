"""Construct simulator-independent lane detection backends."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING, Literal

from .lane import LaneDetector

if TYPE_CHECKING:
    from .pipeline import LaneDetectorBackend

LaneBackendName = Literal[
    "classical",
    "deep_learning",
    "multitask_corridor",
]


def _build_deep_learning_lane_detector(
    *,
    checkpoint_path: Path,
    device: str | None,
    fallback_lane_width_m: float,
) -> LaneDetectorBackend:
    """Construct the deep backend while keeping its imports lazy."""

    from .deep_lane import DeepLearningLaneDetector
    from .lane_postprocessing import LaneMaskPostProcessor
    from .lane_segmentation import LaneSegmentationModel

    model = LaneSegmentationModel(
        checkpoint_path,
        device=device,
    )
    postprocessor = LaneMaskPostProcessor()

    return DeepLearningLaneDetector(
        model=model,
        postprocessor=postprocessor,
        fallback_lane_width_m=fallback_lane_width_m,
    )


def _build_multitask_corridor_lane_detector(
    *,
    checkpoint_path: Path,
    device: str | None,
    use_cuda_amp: bool = False,
) -> LaneDetectorBackend:
    """Construct the multi-head corridor backend with lazy ML imports."""

    from .multitask_road import CorridorLaneDetector, MultiTaskRoadPerceptionModel

    # Head selection is the detector's job (CorridorLaneDetector asks for the
    # ego-corridor head only); the model itself keeps the full-output
    # contract, so no constructor flag is passed here.
    model_kwargs = {"device": device}
    if use_cuda_amp:
        model_kwargs["use_cuda_amp"] = True
    model = MultiTaskRoadPerceptionModel(checkpoint_path, **model_kwargs)
    return CorridorLaneDetector(model=model)


def create_lane_detector(
    *,
    backend: LaneBackendName | str = "classical",
    checkpoint_path: str | Path | None = None,
    device: str | None = None,
    fallback_lane_width_m: float = 3.5,
    use_cuda_amp: bool = False,
) -> LaneDetectorBackend:
    """Create a classical, lane-mask, or ego-corridor lane detector."""

    if backend == "classical":
        return LaneDetector()

    if backend not in {"deep_learning", "multitask_corridor"}:
        raise ValueError(
            "lane backend must be 'classical', 'deep_learning', or 'multitask_corridor'"
        )

    if checkpoint_path is None:
        raise ValueError(f"checkpoint_path is required for the {backend} backend")

    if not isinstance(use_cuda_amp, bool):
        raise TypeError("use_cuda_amp must be bool")
    if use_cuda_amp and backend != "multitask_corridor":
        raise ValueError("use_cuda_amp is only supported for multitask_corridor")
    if backend == "multitask_corridor":
        return _build_multitask_corridor_lane_detector(
            checkpoint_path=Path(checkpoint_path),
            device=device,
            use_cuda_amp=use_cuda_amp,
        )

    return _build_deep_learning_lane_detector(
        checkpoint_path=Path(checkpoint_path),
        device=device,
        fallback_lane_width_m=fallback_lane_width_m,
    )
