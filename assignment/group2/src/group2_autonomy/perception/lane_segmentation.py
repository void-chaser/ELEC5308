"""ResNet18 U-Net inference for lane-marking segmentation.

This module intentionally keeps pixel-level neural-network inference separate
from the geometric lane detector.  A later post-processing stage can convert
the returned lane probability map into vehicle-local lane boundaries and a
centreline.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import numpy as np
import torch
from PIL import Image
from torch import nn
from torch.nn import functional as F
from torchvision import models, transforms

from group2_autonomy.core.types import ImageFrame

EXPECTED_ARCHITECTURE = "ResNet18-UNet"
EXPECTED_NUM_CLASSES = 2
DEFAULT_IMAGE_SIZE = (360, 640)
DEFAULT_IMAGE_MEAN = (0.485, 0.456, 0.406)
DEFAULT_IMAGE_STD = (0.229, 0.224, 0.225)


class DoubleConv(nn.Module):
    """Apply two convolution, batch-normalisation, and ReLU blocks."""

    def __init__(self, in_channels: int, out_channels: int) -> None:
        super().__init__()
        self.block = nn.Sequential(
            nn.Conv2d(in_channels, out_channels, kernel_size=3, padding=1, bias=False),
            nn.BatchNorm2d(out_channels),
            nn.ReLU(inplace=True),
            nn.Conv2d(out_channels, out_channels, kernel_size=3, padding=1, bias=False),
            nn.BatchNorm2d(out_channels),
            nn.ReLU(inplace=True),
        )

    def forward(self, tensor: torch.Tensor) -> torch.Tensor:
        """Return the transformed feature map."""
        return self.block(tensor)


class DecoderBlock(nn.Module):
    """Upsample a feature map and fuse it with an encoder skip connection."""

    def __init__(self, in_channels: int, skip_channels: int, out_channels: int) -> None:
        super().__init__()
        self.upsample = nn.ConvTranspose2d(
            in_channels,
            out_channels,
            kernel_size=2,
            stride=2,
        )
        self.conv = DoubleConv(out_channels + skip_channels, out_channels)

    def forward(self, tensor: torch.Tensor, skip: torch.Tensor) -> torch.Tensor:
        """Return the decoded feature map."""
        tensor = self.upsample(tensor)

        if tensor.shape[2:] != skip.shape[2:]:
            tensor = F.interpolate(
                tensor,
                size=skip.shape[2:],
                mode="bilinear",
                align_corners=False,
            )

        return self.conv(torch.cat([tensor, skip], dim=1))


class UNet(nn.Module):
    """U-Net decoder backed by a ResNet18 encoder.

    Attribute names match the Lab 3 model so its state dictionary can be
    loaded with ``strict=True``.  ImageNet weights are never downloaded here;
    the deployment checkpoint provides every model parameter.
    """

    def __init__(self, num_classes: int = EXPECTED_NUM_CLASSES) -> None:
        super().__init__()
        self.num_classes = num_classes

        backbone = models.resnet18(weights=None)
        self.enc0 = nn.Sequential(backbone.conv1, backbone.bn1, backbone.relu)
        self.pool = backbone.maxpool
        self.enc1 = backbone.layer1
        self.enc2 = backbone.layer2
        self.enc3 = backbone.layer3
        self.enc4 = backbone.layer4

        self.dec4 = DecoderBlock(512, 256, 256)
        self.dec3 = DecoderBlock(256, 128, 128)
        self.dec2 = DecoderBlock(128, 64, 64)
        self.dec1 = DecoderBlock(64, 64, 32)

        self.final_up = nn.ConvTranspose2d(32, 32, kernel_size=2, stride=2)
        self.head = nn.Conv2d(32, num_classes, kernel_size=1)

    def forward(self, tensor: torch.Tensor) -> torch.Tensor:
        """Return raw class logits with shape ``(batch, classes, height, width)``."""
        skip0 = self.enc0(tensor)
        skip1 = self.enc1(self.pool(skip0))
        skip2 = self.enc2(skip1)
        skip3 = self.enc3(skip2)
        bottleneck = self.enc4(skip3)

        decoded = self.dec4(bottleneck, skip3)
        decoded = self.dec3(decoded, skip2)
        decoded = self.dec2(decoded, skip1)
        decoded = self.dec1(decoded, skip0)
        decoded = self.final_up(decoded)
        return self.head(decoded)


def _normalise_pair(value: Sequence[int], *, field_name: str) -> tuple[int, int]:
    """Validate and normalise a two-element positive integer sequence."""
    if len(value) != 2:
        raise ValueError(f"checkpoint {field_name} must contain two values")

    pair = (int(value[0]), int(value[1]))
    if pair[0] <= 0 or pair[1] <= 0:
        raise ValueError(f"checkpoint {field_name} values must be positive")
    return pair


def _normalise_triplet(value: Sequence[float], *, field_name: str) -> tuple[float, ...]:
    """Validate and normalise a finite three-element float sequence."""
    if len(value) != 3:
        raise ValueError(f"checkpoint {field_name} must contain three values")

    triplet = tuple(float(item) for item in value)
    if not all(np.isfinite(item) for item in triplet):
        raise ValueError(f"checkpoint {field_name} values must be finite")
    return triplet


def _validate_checkpoint_metadata(
    checkpoint: Mapping[str, Any],
) -> tuple[tuple[int, int], tuple[float, ...], tuple[float, ...]]:
    """Validate deployment metadata and return preprocessing parameters."""
    if checkpoint.get("architecture") != EXPECTED_ARCHITECTURE:
        raise ValueError(f"checkpoint architecture must be {EXPECTED_ARCHITECTURE!r}")
    if checkpoint.get("num_classes") != EXPECTED_NUM_CLASSES:
        raise ValueError(f"checkpoint num_classes must be {EXPECTED_NUM_CLASSES}")

    try:
        image_size = _normalise_pair(checkpoint["image_size"], field_name="image_size")
        image_mean = _normalise_triplet(checkpoint["image_mean"], field_name="image_mean")
        image_std = _normalise_triplet(checkpoint["image_std"], field_name="image_std")
    except KeyError as error:
        raise ValueError(f"checkpoint is missing metadata field {error.args[0]!r}") from error

    if any(value <= 0.0 for value in image_std):
        raise ValueError("checkpoint image_std values must be greater than zero")

    return image_size, image_mean, image_std


def _resolve_device(device: str | torch.device | None) -> torch.device:
    """Select a supported inference device."""
    selected = torch.device(
        device if device is not None else ("cuda" if torch.cuda.is_available() else "cpu")
    )
    if selected.type == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA was requested but is not available")
    return selected


class LaneSegmentationModel:
    """Load a deployment checkpoint and infer lane-pixel probabilities."""

    def __init__(
        self,
        checkpoint_path: str | Path,
        *,
        device: str | torch.device | None = None,
    ) -> None:
        self.checkpoint_path = Path(checkpoint_path)
        if not self.checkpoint_path.is_file():
            raise FileNotFoundError(f"lane checkpoint not found: {self.checkpoint_path}")

        self.device = _resolve_device(device)
        checkpoint = torch.load(
            self.checkpoint_path,
            map_location="cpu",
            weights_only=True,
        )
        if not isinstance(checkpoint, Mapping):
            raise TypeError("lane checkpoint must contain a mapping")

        self.image_size, self.image_mean, self.image_std = _validate_checkpoint_metadata(checkpoint)

        if "model_state_dict" not in checkpoint:
            raise ValueError("lane checkpoint is missing model_state_dict")

        state_dict = checkpoint["model_state_dict"]

        if not isinstance(state_dict, Mapping):
            raise TypeError("lane checkpoint model_state_dict must contain a mapping")

        self.model = UNet(num_classes=EXPECTED_NUM_CLASSES)
        self.model.load_state_dict(state_dict, strict=True)
        self.model.to(self.device)
        self.model.eval()

        self._transform = transforms.Compose(
            [
                transforms.Resize(self.image_size),
                transforms.ToTensor(),
                transforms.Normalize(mean=self.image_mean, std=self.image_std),
            ]
        )

    def _preprocess(self, image: np.ndarray) -> torch.Tensor:
        """Convert one uint8 RGB image into a normalised model batch."""
        if image.ndim != 3 or image.shape[2] != 3:
            raise ValueError("lane input image must have shape (height, width, 3)")
        if image.dtype != np.uint8:
            raise ValueError("lane input image must use uint8 RGB values")

        pil_image = Image.fromarray(image, mode="RGB")
        return self._transform(pil_image).unsqueeze(0).to(self.device)

    def predict_probability(self, frame: ImageFrame) -> np.ndarray:
        """Return lane-class probabilities at the original frame resolution."""
        original_size = frame.image.shape[:2]
        input_tensor = self._preprocess(frame.image)

        with torch.inference_mode():
            logits = self.model(input_tensor)
            probability = torch.softmax(logits, dim=1)[:, 1:2]
            if probability.shape[2:] != original_size:
                probability = F.interpolate(
                    probability,
                    size=original_size,
                    mode="bilinear",
                    align_corners=False,
                )

        output = probability[0, 0].detach().cpu().numpy().astype(np.float32, copy=False)
        if not np.all(np.isfinite(output)):
            raise RuntimeError("lane model produced non-finite probabilities")
        return output

    def predict_mask(self, frame: ImageFrame, *, threshold: float = 0.5) -> np.ndarray:
        """Return a binary uint8 lane mask at the original frame resolution."""
        if not np.isfinite(threshold) or not 0.0 <= threshold <= 1.0:
            raise ValueError("threshold must be finite and between 0 and 1")
        return (self.predict_probability(frame) >= threshold).astype(np.uint8)
