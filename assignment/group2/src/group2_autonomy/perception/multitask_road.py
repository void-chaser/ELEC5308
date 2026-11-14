"""Multi-head road perception and ego-corridor lane geometry."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from contextlib import nullcontext
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import cv2
import numpy as np
import torch
from PIL import Image
from torch import nn
from torch.nn import functional as F
from torchvision import models, transforms

from group2_autonomy.core.types import ImageFrame, LaneResult

from .lane import LaneDetector
from .lane_offset import lateral_offset

EXPECTED_MODEL = "resnet18_unet_multitask"
REQUIRED_HEADS = ("lane_marking", "ego_corridor", "road_edge")
#: The only head the production corridor geometry reads. The other two are
#: diagnostics: nothing in src/, examples/ or scripts/ consumes them, so a
#: production call asks for this one and pays for one device transfer instead
#: of three. Ask for REQUIRED_HEADS explicitly when the masks themselves are
#: wanted.
PRIMARY_HEAD = "ego_corridor"


class DoubleConv(nn.Module):
    """Apply two convolution, batch-normalisation, and ReLU blocks."""

    def __init__(self, in_channels: int, out_channels: int) -> None:
        super().__init__()
        self.block = nn.Sequential(
            nn.Conv2d(in_channels, out_channels, 3, padding=1, bias=False),
            nn.BatchNorm2d(out_channels),
            nn.ReLU(inplace=True),
            nn.Conv2d(out_channels, out_channels, 3, padding=1, bias=False),
            nn.BatchNorm2d(out_channels),
            nn.ReLU(inplace=True),
        )

    def forward(self, tensor: torch.Tensor) -> torch.Tensor:
        """Return the transformed feature map."""
        return self.block(tensor)


class DecoderBlock(nn.Module):
    """Upsample and fuse one encoder skip connection."""

    def __init__(self, in_channels: int, skip_channels: int, out_channels: int) -> None:
        super().__init__()
        self.upsample = nn.ConvTranspose2d(in_channels, out_channels, 2, stride=2)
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
        return self.conv(torch.cat((tensor, skip), dim=1))


class MultiHeadResNet18UNet(nn.Module):
    """Checkpoint-compatible ResNet18 U-Net with independent output heads."""

    def __init__(self, heads: Mapping[str, int]) -> None:
        super().__init__()
        self.head_channels = dict(heads)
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
        self.final_up = nn.ConvTranspose2d(32, 32, 2, stride=2)
        self.heads = nn.ModuleDict(
            {name: nn.Conv2d(32, channels, 1) for name, channels in heads.items()}
        )

    def forward(self, tensor: torch.Tensor) -> dict[str, torch.Tensor]:
        """Return raw logits for every configured head."""
        skip0 = self.enc0(tensor)
        skip1 = self.enc1(self.pool(skip0))
        skip2 = self.enc2(skip1)
        skip3 = self.enc3(skip2)
        encoded = self.enc4(skip3)
        decoded = self.dec4(encoded, skip3)
        decoded = self.dec3(decoded, skip2)
        decoded = self.dec2(decoded, skip1)
        decoded = self.dec1(decoded, skip0)
        features = self.final_up(decoded)
        return {name: head(features) for name, head in self.heads.items()}


def _normalise_pair(value: Sequence[int], *, field_name: str) -> tuple[int, int]:
    if len(value) != 2:
        raise ValueError(f"checkpoint {field_name} must contain two values")
    pair = (int(value[0]), int(value[1]))
    if pair[0] <= 0 or pair[1] <= 0:
        raise ValueError(f"checkpoint {field_name} values must be positive")
    return pair


def _normalise_triplet(value: Sequence[float], *, field_name: str) -> tuple[float, ...]:
    if len(value) != 3:
        raise ValueError(f"checkpoint {field_name} must contain three values")
    triplet = tuple(float(item) for item in value)
    if not all(np.isfinite(item) for item in triplet):
        raise ValueError(f"checkpoint {field_name} values must be finite")
    return triplet


def _resolve_device(device: str | torch.device | None) -> torch.device:
    selected = torch.device(
        device if device is not None else ("cuda" if torch.cuda.is_available() else "cpu")
    )
    if selected.type == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA was requested but is not available")
    return selected


@dataclass(frozen=True, slots=True)
class RoadPerceptionMaps:
    """Original-resolution probabilities returned by the model heads.

    A head the caller did not request is None rather than an empty array, so
    "not computed" cannot be mistaken for "computed and empty". The default
    predict() path still asks for all three heads, which keeps the full-output
    contract; only the corridor geometry, which reads one head, asks for one.
    """

    lane_marking: np.ndarray | None = None
    ego_corridor: np.ndarray | None = None
    road_edge: np.ndarray | None = None

    def available(self) -> tuple[str, ...]:
        """Return the names of the heads this prediction actually carries."""
        return tuple(
            name for name in REQUIRED_HEADS if getattr(self, name) is not None
        )


class RoadProbabilityModel(Protocol):
    """Interface consumed by the corridor geometry detector."""

    def predict(self, frame: ImageFrame) -> RoadPerceptionMaps:
        """Return original-resolution road-perception probabilities."""
        ...


class MultiTaskRoadPerceptionModel:
    """Load an inference-only multi-head road-perception checkpoint."""

    def __init__(
        self,
        checkpoint_path: str | Path,
        *,
        device: str | torch.device | None = None,
        use_cuda_amp: bool = False,
    ) -> None:
        # Head selection lives in predict_heads(); there is no constructor
        # flag. A model built for the Webots corridor detector is identical to
        # the standalone one, so the full-output predict() stays available and
        # an unrequested head is None instead of a zero-filled stand-in.
        if not isinstance(use_cuda_amp, bool):
            raise TypeError("use_cuda_amp must be bool")
        self.use_cuda_amp = use_cuda_amp
        self.checkpoint_path = Path(checkpoint_path)
        if not self.checkpoint_path.is_file():
            raise FileNotFoundError(f"road-perception checkpoint not found: {self.checkpoint_path}")
        self.device = _resolve_device(device)
        if self.use_cuda_amp and self.device.type != "cuda":
            raise ValueError("use_cuda_amp requires a CUDA device")
        checkpoint = torch.load(self.checkpoint_path, map_location="cpu", weights_only=True)
        if not isinstance(checkpoint, Mapping):
            raise TypeError("road-perception checkpoint must contain a mapping")
        if checkpoint.get("model") != EXPECTED_MODEL:
            raise ValueError(f"checkpoint model must be {EXPECTED_MODEL!r}")
        if checkpoint.get("format_version") != 1:
            raise ValueError("checkpoint format_version must be 1")

        heads = checkpoint.get("heads")
        if not isinstance(heads, Mapping):
            raise TypeError("checkpoint heads must contain a mapping")
        normalised_heads = {str(name): int(channels) for name, channels in heads.items()}
        if any(normalised_heads.get(name) != 1 for name in REQUIRED_HEADS):
            raise ValueError(f"checkpoint must contain one-channel heads: {REQUIRED_HEADS}")

        self.image_size = _normalise_pair(checkpoint["image_size"], field_name="image_size")
        normalisation = checkpoint.get("normalisation")
        if not isinstance(normalisation, Mapping):
            raise TypeError("checkpoint normalisation must contain a mapping")
        self.image_mean = _normalise_triplet(normalisation["mean"], field_name="mean")
        self.image_std = _normalise_triplet(normalisation["std"], field_name="std")
        if any(value <= 0.0 for value in self.image_std):
            raise ValueError("checkpoint image_std values must be greater than zero")

        state_dict = checkpoint.get("model_state_dict")
        if not isinstance(state_dict, Mapping):
            raise TypeError("checkpoint is missing model_state_dict")
        self.model = MultiHeadResNet18UNet(normalised_heads)
        self.model.load_state_dict(state_dict, strict=True)
        self.model.to(self.device)
        self.model.eval()
        self._input_dtype = next(self.model.parameters()).dtype
        self._transform = transforms.Compose(
            (
                transforms.Resize(self.image_size),
                transforms.ToTensor(),
                transforms.Normalize(self.image_mean, self.image_std),
            )
        )

    def _prepare_input(self, image: np.ndarray) -> torch.Tensor:
        """Return the normalised NCHW input tensor for one RGB frame.

        The torchvision pipeline is kept deliberately. A numpy fast path was
        measured at only 0.18 ms per frame because an identity-size Resize is
        already a plain copy, and it was not bit-identical: normalising on the
        device instead of on the host moved the probability map by up to
        1.3e-3. That does not pay for the difference, so this stays a
        host-side torchvision transform.
        """
        tensor = self._transform(Image.fromarray(image, mode="RGB")).unsqueeze(0)
        return tensor.to(self.device, dtype=self._input_dtype)

    def predict(self, frame: ImageFrame) -> RoadPerceptionMaps:
        """Return sigmoid probabilities for every head at the camera size."""
        return self.predict_heads(frame, REQUIRED_HEADS)

    def predict_heads(
        self,
        frame: ImageFrame,
        heads: Sequence[str] = REQUIRED_HEADS,
    ) -> RoadPerceptionMaps:
        """Return sigmoid probabilities for the requested heads only.

        Heads that are not requested are not activated, not resized and not
        copied back to the host at all; their field in the result is None. The
        network still computes every head (it is one shared decoder), so this
        saves the per-head sigmoid, interpolation and device-to-host copy, not
        the forward pass.
        """
        image = frame.image
        if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
            raise ValueError("road-perception input must be a uint8 RGB image")
        selected = tuple(heads)
        unknown = [name for name in selected if name not in REQUIRED_HEADS]
        if unknown:
            raise ValueError(f"unknown road-perception heads: {unknown}")
        if not selected:
            raise ValueError("at least one road-perception head must be requested")
        original_size = image.shape[:2]
        tensor = self._prepare_input(image)
        probabilities: dict[str, np.ndarray] = {}
        with torch.inference_mode():
            # Opt-in CUDA autocast preserves FP32 checkpoint weights; outputs
            # are converted to float32 before geometry and safety thresholds.
            # Validate lane-centreline parity and red-light driving in Webots
            # before enabling it in the final demo.
            amp_context = (
                torch.autocast(device_type="cuda", dtype=torch.float16)
                if self.use_cuda_amp else nullcontext()
            )
            with amp_context:
                logits = self.model(tensor)
            for head in selected:
                probability = torch.sigmoid(logits[head])
                if probability.shape[2:] != original_size:
                    probability = F.interpolate(
                        probability,
                        size=original_size,
                        mode="bilinear",
                        align_corners=False,
                    )
                output = probability[0, 0].float().cpu().numpy()
                if not np.all(np.isfinite(output)):
                    raise RuntimeError(f"road-perception head {head!r} produced non-finite values")
                probabilities[head] = output.astype(np.float32, copy=False)
        return RoadPerceptionMaps(**probabilities)


PixelPoint = tuple[float, float]


def _sorted_quantile(sorted_values: np.ndarray, quantile: float) -> float:
    """Return the linear-interpolation quantile of an already sorted sample.

    This is the same linear interpolation np.quantile(values, quantile) uses
    with the default method='linear': position q * (n - 1), then
    a[i] + (a[i + 1] - a[i]) * frac evaluated in float64. numpy's _lerp switches
    to the algebraically equal b - (b - a) * (1 - t) when t >= 0.5, so the two
    can differ by one unit in the last place (about 1e-14 on the production
    inputs, in roughly 0.5% of calls). No lane threshold can see that and the
    geometry is unchanged, so the copy is kept.

    It exists because the per-call overhead of the generic numpy call
    dominated the corridor geometry: two quantiles of a few hundred already
    sorted column indices are taken on each of twenty rows, and the generic
    call cost about 90 us of the 92 us a row took on the reference host.
    """
    count = int(sorted_values.size)
    if count == 0:
        raise ValueError("cannot take a quantile of an empty sample")
    position = float(quantile) * (count - 1)
    lower = int(np.floor(position))
    upper = int(np.ceil(position))
    if lower == upper:
        return float(sorted_values[lower])
    gap = sorted_values[upper] - sorted_values[lower]
    return float(sorted_values[lower] + gap * (position - lower))


class CorridorLaneDetector:
    """Convert the ego-corridor head into metric lane geometry."""

    def __init__(
        self,
        *,
        model: RoadProbabilityModel,
        threshold: float = 0.5,
        roi_top_ratio: float = 0.50,
        sample_count: int = 20,
        output_point_count: int = 12,
        minimum_valid_rows: int = 5,
    ) -> None:
        if not np.isfinite(threshold) or not 0.0 <= threshold <= 1.0:
            raise ValueError("threshold must be finite and between zero and one")
        if not np.isfinite(roi_top_ratio) or not 0.0 <= roi_top_ratio < 1.0:
            raise ValueError("roi_top_ratio must be finite and within [0, 1)")
        if sample_count < 2 or output_point_count < 2:
            raise ValueError("sample counts must be at least two")
        if minimum_valid_rows < 2:
            raise ValueError("minimum_valid_rows must be at least two")
        self.model = model
        self.threshold = float(threshold)
        self.roi_top_ratio = float(roi_top_ratio)
        self.sample_count = int(sample_count)
        self.output_point_count = int(output_point_count)
        self.minimum_valid_rows = int(minimum_valid_rows)
        self.last_prediction: RoadPerceptionMaps | None = None
        self.last_pixel_centreline: tuple[PixelPoint, ...] = ()
        # True when the model can compute a subset of heads. The corridor
        # geometry needs one head, so it asks for one.
        self._head_selection = callable(getattr(model, "predict_heads", None))
        # Read-only diagnostics for the most recent detect() call. Nothing in
        # detect() reads this dictionary back, so it cannot change geometry.
        self.last_diagnostics: dict = {}

    @staticmethod
    def _empty_result() -> LaneResult:
        return LaneResult(confidence=0.0)

    @staticmethod
    def _component_selection(mask: np.ndarray) -> tuple[np.ndarray, dict]:
        """Return the selected ego component plus read-only selection statistics.

        The returned mask is exactly what the single-return implementation
        produced: the scoring loop, its tie-breaking and the fallback are
        unchanged. The dictionary only records how the choice was made so a
        trace can show whether two components were competing.
        """
        diagnostics: dict = {
            "component_count": 0,
            "eligible_component_count": 0,
            "selected_label": None,
            "selected_score": None,
            "runner_up_score": None,
            "score_margin": None,
            "selected_area_px": None,
            "runner_up_area_px": None,
            "selected_centroid_px": None,
            "runner_up_centroid_px": None,
            "selected_bottom_support_px": None,
            "runner_up_bottom_support_px": None,
        }
        # The caller already passes a uint8 mask; astype(...) would copy the
        # whole frame on every call. A non-contiguous or non-uint8 input still
        # gets converted, so the labels are the same array either way.
        labels_input = (
            mask
            if mask.dtype == np.uint8 and mask.flags["C_CONTIGUOUS"]
            else mask.astype(np.uint8)
        )
        count, labels, stats, centroids = cv2.connectedComponentsWithStats(
            labels_input,
            connectivity=8,
        )
        diagnostics["component_count"] = max(0, int(count) - 1)
        if count <= 1:
            return np.zeros_like(mask, dtype=np.uint8), diagnostics
        height, width = mask.shape
        bottom_start = max(0, height - max(3, round(height * 0.06)))
        best_label = 0
        best_score = -1.0
        candidates: list[tuple[float, int, int, int]] = []
        for label in range(1, count):
            bottom_support = int(np.count_nonzero(labels[bottom_start:] == label))
            if bottom_support == 0:
                continue
            area = int(stats[label, cv2.CC_STAT_AREA])
            centre_distance = abs(float(centroids[label, 0]) - width / 2.0) / width
            score = bottom_support * 10.0 + area - centre_distance * area * 0.25
            candidates.append((float(score), int(label), int(bottom_support), int(area)))
            if score > best_score:
                best_label = label
                best_score = score
        diagnostics["eligible_component_count"] = len(candidates)
        if not best_label:
            return np.zeros_like(mask, dtype=np.uint8), diagnostics
        selected = next(item for item in candidates if item[1] == best_label)
        rivals = [item for item in candidates if item[1] != best_label]
        runner_up = max(rivals, key=lambda item: item[0]) if rivals else None
        diagnostics.update({
            "selected_label": int(best_label),
            "selected_score": selected[0],
            "selected_area_px": selected[3],
            "selected_bottom_support_px": selected[2],
            "selected_centroid_px": [float(centroids[best_label, 0]),
                                     float(centroids[best_label, 1])],
            "runner_up_score": runner_up[0] if runner_up else None,
            "runner_up_area_px": runner_up[3] if runner_up else None,
            "runner_up_bottom_support_px": runner_up[2] if runner_up else None,
            "runner_up_centroid_px": ([float(centroids[runner_up[1], 0]),
                                       float(centroids[runner_up[1], 1])]
                                      if runner_up else None),
            "score_margin": (selected[0] - runner_up[0]) if runner_up else None,
        })
        return (labels == best_label).astype(np.uint8), diagnostics

    @staticmethod
    def _select_ego_component(mask: np.ndarray) -> np.ndarray:
        """Return the ego-corridor component selected by the scoring rule."""
        selected, _ = CorridorLaneDetector._component_selection(mask)
        return selected

    def _extract_pixel_geometry(
        self,
        probability: np.ndarray,
    ) -> tuple[tuple[PixelPoint, ...], tuple[PixelPoint, ...], tuple[PixelPoint, ...], float]:
        height, width = probability.shape
        self.last_diagnostics = {
            "component_count": 0,
            "eligible_component_count": 0,
            "selected_label": None,
            "selected_score": None,
            "runner_up_score": None,
            "score_margin": None,
            "selected_area_px": None,
            "runner_up_area_px": None,
            "selected_centroid_px": None,
            "runner_up_centroid_px": None,
            "selected_bottom_support_px": None,
            "runner_up_bottom_support_px": None,
            "valid_rows": 0,
            "sample_rows": 0,
            "row_widths_px": [],
            "mask_pixels": 0,
            "confidence": 0.0,
        }
        mask = (probability >= self.threshold).astype(np.uint8)
        mask[: round(height * self.roi_top_ratio)] = 0
        kernel = np.ones((7, 7), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask, selection = self._component_selection(mask)
        self.last_diagnostics.update(selection)
        self.last_diagnostics["mask_pixels"] = int(np.count_nonzero(mask))
        if not mask.any():
            return (), (), (), 0.0

        row_values = np.linspace(height - 1, round(height * self.roi_top_ratio), self.sample_count)
        self.last_diagnostics["sample_rows"] = len(row_values)
        observations: list[tuple[float, float, float]] = []
        for row_value in row_values:
            row = round(row_value)
            start = max(0, row - 2)
            stop = min(height, row + 3)
            columns = np.flatnonzero(mask[start:stop].any(axis=0))
            if columns.size < max(5, round(width * 0.02)):
                continue
            left = _sorted_quantile(columns, 0.02)
            right = _sorted_quantile(columns, 0.98)
            if right - left < width * 0.04:
                continue
            observations.append((float(row), left, right))
            self.last_diagnostics["row_widths_px"].append(
                [float(row), left, right, right - left]
            )

        self.last_diagnostics["valid_rows"] = len(observations)
        if len(observations) < self.minimum_valid_rows:
            return (), (), (), 0.0
        rows = np.asarray([item[0] for item in observations], dtype=float)
        left_values = np.asarray([item[1] for item in observations], dtype=float)
        right_values = np.asarray([item[2] for item in observations], dtype=float)
        degree = min(2, len(observations) - 1)
        sample_rows = np.linspace(float(rows.max()), float(rows.min()), self.output_point_count)
        try:
            left_fit = np.polyval(np.polyfit(rows, left_values, degree), sample_rows)
            right_fit = np.polyval(np.polyfit(rows, right_values, degree), sample_rows)
        except (FloatingPointError, np.linalg.LinAlgError, ValueError):
            return (), (), (), 0.0
        if not np.all(np.isfinite(left_fit)) or not np.all(np.isfinite(right_fit)):
            return (), (), (), 0.0
        left_fit = np.clip(left_fit, 0.0, width - 1.0)
        right_fit = np.clip(right_fit, 0.0, width - 1.0)
        centre_fit = (left_fit + right_fit) / 2.0
        left = tuple((float(x), float(y)) for x, y in zip(left_fit, sample_rows, strict=True))
        right = tuple((float(x), float(y)) for x, y in zip(right_fit, sample_rows, strict=True))
        centre = tuple((float(x), float(y)) for x, y in zip(centre_fit, sample_rows, strict=True))
        support = len(observations) / self.sample_count
        # view(bool) reads the existing uint8 buffer: same selection, no copy.
        mean_probability = float(probability[mask.view(bool)].mean())
        confidence = float(np.clip(support * mean_probability, 0.0, 1.0))
        self.last_diagnostics["confidence"] = confidence
        self.last_diagnostics["mean_probability"] = mean_probability
        return left, right, centre, confidence

    @staticmethod
    def _lane_pose(
        centreline: tuple[tuple[float, float], ...],
    ) -> tuple[float | None, float | None]:
        if not centreline:
            return None, None
        ordered = sorted(centreline)
        offset = lateral_offset(centreline)
        if len(ordered) < 2:
            return offset, None
        start = ordered[0]
        finish = ordered[-1]
        heading = math.atan2(finish[1] - start[1], finish[0] - start[0])
        return offset, float(heading)

    def detect(self, frame: ImageFrame) -> LaneResult:
        """Infer an ego corridor and return projected metric boundaries and centreline."""
        if self._head_selection:
            # Only the ego-corridor head feeds geometry. Requesting one head
            # skips two sigmoid + device-to-host copies per frame; the network
            # itself is unchanged. Call predict() on the model directly when the
            # lane-marking and road-edge masks are wanted.
            self.last_prediction = self.model.predict_heads(frame, (PRIMARY_HEAD,))
        else:
            self.last_prediction = self.model.predict(frame)
        corridor = self.last_prediction.ego_corridor
        if corridor is None:
            raise RuntimeError("the model returned no ego-corridor head")
        left_px, right_px, centre_px, confidence = self._extract_pixel_geometry(corridor)
        self.last_pixel_centreline = centre_px
        metadata = LaneDetector._get_projection_metadata(frame)
        if not centre_px or metadata is None:
            self.last_diagnostics.update({
                "centreline_source": "none",
                "projection_metadata_valid": metadata is not None,
                "pixel_centreline_point_count": len(centre_px),
                "local_centreline_point_count": 0,
            })
            return self._empty_result()
        (
            horizontal_fov,
            vertical_fov,
            camera_height,
            camera_pitch,
            camera_forward_offset,
        ) = metadata
        height, width = frame.image.shape[:2]

        def project(points: tuple[PixelPoint, ...]) -> tuple[tuple[float, float], ...]:
            projected = LaneDetector._project_points_to_local(
                points,
                image_width=width,
                image_height=height,
                horizontal_fov_rad=horizontal_fov,
                vertical_fov_rad=vertical_fov,
                camera_height_m=camera_height,
                camera_pitch_rad=camera_pitch,
                camera_forward_offset_m=camera_forward_offset,
            )
            return tuple(sorted(projected))

        left = project(left_px)
        right = project(right_px)
        centre = project(centre_px)
        self.last_diagnostics.update({
            "centreline_source": (
                "both_boundaries" if centre and left and right else "none"
            ),
            "projection_metadata_valid": True,
            "pixel_centreline_point_count": len(centre_px),
            "local_centreline_point_count": len(centre),
        })
        if len(centre) < 2:
            return self._empty_result()
        lateral_offset, heading_error = self._lane_pose(centre)
        return LaneResult(
            left_boundary=left,
            right_boundary=right,
            centreline=centre,
            lateral_offset_m=lateral_offset,
            heading_error_rad=heading_error,
            confidence=confidence,
        )
