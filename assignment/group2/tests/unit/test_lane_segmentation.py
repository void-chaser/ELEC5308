"""Unit tests for deep-learning lane segmentation inference."""

from __future__ import annotations

import numpy as np
import pytest

torch = pytest.importorskip("torch")
pytest.importorskip("torchvision")

from group2_autonomy.core.types import ImageFrame
from group2_autonomy.perception.lane_segmentation import (
    DEFAULT_IMAGE_MEAN,
    DEFAULT_IMAGE_SIZE,
    DEFAULT_IMAGE_STD,
    EXPECTED_ARCHITECTURE,
    EXPECTED_NUM_CLASSES,
    LaneSegmentationModel,
    UNet,
    _resolve_device,
    _validate_checkpoint_metadata,
)


def _metadata() -> dict[str, object]:
    return {
        "architecture": EXPECTED_ARCHITECTURE,
        "num_classes": EXPECTED_NUM_CLASSES,
        "image_size": DEFAULT_IMAGE_SIZE,
        "image_mean": DEFAULT_IMAGE_MEAN,
        "image_std": DEFAULT_IMAGE_STD,
    }


def test_unet_has_checkpoint_compatible_keys() -> None:
    """The copied architecture must preserve Lab 3 state-dictionary names."""
    state_dict = UNet().state_dict()

    assert state_dict["enc0.0.weight"].shape == (64, 3, 7, 7)
    assert state_dict["dec4.upsample.weight"].shape == (512, 256, 2, 2)
    assert state_dict["head.weight"].shape == (2, 32, 1, 1)
    assert len(state_dict) == 180


def test_unet_returns_full_resolution_logits() -> None:
    """The model should return two logits for every input pixel."""
    model = UNet().eval()
    input_tensor = torch.zeros((1, 3, 64, 96), dtype=torch.float32)

    with torch.inference_mode():
        output = model(input_tensor)

    assert output.shape == (1, 2, 64, 96)


def test_checkpoint_metadata_is_normalised() -> None:
    """Valid deployment metadata should be converted to immutable tuples."""
    image_size, image_mean, image_std = _validate_checkpoint_metadata(_metadata())

    assert image_size == DEFAULT_IMAGE_SIZE
    assert image_mean == DEFAULT_IMAGE_MEAN
    assert image_std == DEFAULT_IMAGE_STD


@pytest.mark.parametrize(
    ("field", "value", "message"),
    [
        ("architecture", "SimpleUNet", "architecture"),
        ("num_classes", 3, "num_classes"),
        ("image_size", (360,), "image_size"),
        ("image_mean", (0.5, 0.5), "image_mean"),
        ("image_std", (0.0, 0.2, 0.3), "image_std"),
    ],
)
def test_checkpoint_metadata_rejects_incompatible_values(
    field: str,
    value: object,
    message: str,
) -> None:
    """Incompatible metadata must fail before model inference starts."""
    metadata = _metadata()
    metadata[field] = value

    with pytest.raises(ValueError, match=message):
        _validate_checkpoint_metadata(metadata)


def test_explicit_unavailable_cuda_is_rejected(monkeypatch: pytest.MonkeyPatch) -> None:
    """An explicit CUDA request should not silently fall back to the CPU."""
    monkeypatch.setattr(torch.cuda, "is_available", lambda: False)

    with pytest.raises(RuntimeError, match="CUDA"):
        _resolve_device("cuda")


def test_preprocess_rejects_non_uint8_image() -> None:
    """Inference should reject ambiguous floating-point image ranges."""
    instance = LaneSegmentationModel.__new__(LaneSegmentationModel)
    frame = ImageFrame(
        image=np.zeros((20, 30, 3), dtype=np.float32),
        timestamp=0.0,
        frame_id=0,
    )

    with pytest.raises(ValueError, match="uint8"):
        instance._preprocess(frame.image)


@pytest.mark.parametrize("threshold", [-0.1, 1.1, float("nan")])
def test_predict_mask_rejects_invalid_threshold(threshold: float) -> None:
    """Binary-mask thresholds must stay within the probability range."""
    instance = LaneSegmentationModel.__new__(LaneSegmentationModel)

    with pytest.raises(ValueError, match="threshold"):
        instance.predict_mask(None, threshold=threshold)  # type: ignore[arg-type]
