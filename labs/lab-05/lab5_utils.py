"""
ELEC5308 Lab 5 – Model Profiling Utilities
==========================================
Helper library for profiling PyTorch vision models.

Running example:  A Vision Transformer (ViT-B/16) is used as an
autonomous-driving perception backbone.  We measure how fast and how
memory-efficient the model is before deciding whether it can run on a
vehicle's onboard compute.

Do NOT modify this file.  Import it from your notebook as:

    import lab5_utils as utils
"""

from __future__ import annotations

import time
from dataclasses import dataclass, asdict
from typing import Dict, List, Optional

import numpy as np
import torch
import torchvision.models as tvm

# ---------------------------------------------------------------------------
# Supported models
# ---------------------------------------------------------------------------

SUPPORTED_MODELS: Dict[str, tuple] = {
    "vit_b_16":        (tvm.vit_b_16,        "ViT_B_16_Weights.IMAGENET1K_V1"),
    "resnet50":        (tvm.resnet50,         "ResNet50_Weights.IMAGENET1K_V1"),
    "efficientnet_b0": (tvm.efficientnet_b0,  "EfficientNet_B0_Weights.IMAGENET1K_V1"),
}

# Known architecture constants (no weights download needed for tests)
VIT_B_16_N_PARAMS: int   = 86_567_656
VIT_B_16_MEMORY_MB: float = VIT_B_16_N_PARAMS * 4 / (1024 ** 2)   # fp32 params only


# ---------------------------------------------------------------------------
# Data containers
# ---------------------------------------------------------------------------

@dataclass
class LatencyStats:
    """Results from a latency measurement run."""
    mean_ms: float
    std_ms:  float
    min_ms:  float
    max_ms:  float

    def __repr__(self) -> str:
        return (f"LatencyStats(mean={self.mean_ms:.2f} ms, "
                f"std={self.std_ms:.2f} ms, "
                f"min={self.min_ms:.2f} ms, "
                f"max={self.max_ms:.2f} ms)")

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class ProfileReport:
    """
    Complete profiling report for one model / input combination.

    Attributes
    ----------
    model_name      : identifier string, e.g. 'vit_b_16'
    n_params        : total parameter count (int)
    memory_mb       : weight-only memory footprint in MB (float)
    mean_latency_ms : mean single-sample inference time in ms (float)
    std_latency_ms  : standard deviation of latency in ms (float)
    throughput_fps  : frames per second derived from mean latency (float)
    is_realtime     : True when throughput_fps >= 30.0 (bool)
    """
    model_name:      str
    n_params:        int
    memory_mb:       float
    mean_latency_ms: float
    std_latency_ms:  float
    throughput_fps:  float
    is_realtime:     bool

    def to_dict(self) -> dict:
        return asdict(self)

    def summary(self) -> str:
        """Print-friendly summary table."""
        lines = [
            f"{'Model':<25} {self.model_name}",
            f"{'Parameters':<25} {self.n_params:,}",
            f"{'Memory (weights)':<25} {self.memory_mb:.1f} MB",
            f"{'Latency (mean)':<25} {self.mean_latency_ms:.1f} ms  "
            f"(±{self.std_latency_ms:.1f} ms)",
            f"{'Throughput':<25} {self.throughput_fps:.1f} FPS",
            f"{'Real-time (≥30 FPS)?':<25} {'YES ✓' if self.is_realtime else 'NO  ✗'}",
        ]
        sep = "─" * 48
        return f"\n{sep}\n" + "\n".join(lines) + f"\n{sep}\n"


# ---------------------------------------------------------------------------
# Core utility functions
# ---------------------------------------------------------------------------

def load_model(model_name: str = "vit_b_16",
               pretrained: bool = True) -> torch.nn.Module:
    """
    Load a torchvision model and set it to evaluation mode.

    Parameters
    ----------
    model_name : one of 'vit_b_16', 'resnet50', 'efficientnet_b0'
    pretrained : if True, download ImageNet weights (requires internet)

    Returns
    -------
    torch.nn.Module  in eval() mode
    """
    if model_name not in SUPPORTED_MODELS:
        raise ValueError(
            f"Unknown model '{model_name}'. "
            f"Choose from: {list(SUPPORTED_MODELS.keys())}"
        )
    fn, weight_enum_str = SUPPORTED_MODELS[model_name]
    if pretrained:
        # Resolve the weights enum dynamically so the string in SUPPORTED_MODELS
        # stays readable without importing every weights class at module load.
        cls_name, attr_name = weight_enum_str.split(".")
        weights_cls = getattr(tvm, cls_name)
        weights = getattr(weights_cls, attr_name)
    else:
        weights = None

    model = fn(weights=weights)
    model.eval()
    return model


def make_input(batch_size: int = 1,
               device: str = "cpu") -> torch.Tensor:
    """
    Create a synthetic ImageNet-normalised input tensor.

    Shape: (batch_size, 3, 224, 224)
    Values are drawn from N(0,1) – sufficient for profiling; no real image needed.
    """
    return torch.randn(batch_size, 3, 224, 224, device=device)


def count_parameters(model: torch.nn.Module) -> int:
    """Return the total number of scalar parameters (trainable + frozen)."""
    return sum(p.numel() for p in model.parameters())


def measure_memory_mb(model: torch.nn.Module) -> float:
    """
    Estimate the weight-only memory footprint in megabytes.

    Counts every parameter byte and every buffer byte.
    Does NOT include activations or optimiser state.
    This value is deterministic and hardware-independent.
    """
    param_bytes  = sum(p.nelement() * p.element_size() for p in model.parameters())
    buffer_bytes = sum(b.nelement() * b.element_size() for b in model.buffers())
    return (param_bytes + buffer_bytes) / (1024 ** 2)


def measure_latency(model:        torch.nn.Module,
                    input_tensor: torch.Tensor,
                    n_runs:       int = 50,
                    warmup:       int = 10) -> LatencyStats:
    """
    Measure single-sample inference latency with CPU wall-clock timing.

    Parameters
    ----------
    model        : model in eval() mode
    input_tensor : pre-prepared input, shape (1, 3, 224, 224)
    n_runs       : number of timed inference passes
    warmup       : number of un-timed warm-up passes (fills caches)

    Returns
    -------
    LatencyStats  with mean, std, min, max in milliseconds
    """
    model.eval()
    device = next(model.parameters()).device
    x = input_tensor.to(device)

    with torch.no_grad():
        # Warm up – ensures JIT compilation and cache effects are stable
        for _ in range(warmup):
            _ = model(x)

        times: List[float] = []
        for _ in range(n_runs):
            t0 = time.perf_counter()
            _ = model(x)
            t1 = time.perf_counter()
            times.append((t1 - t0) * 1_000.0)   # seconds → ms

    arr = np.array(times, dtype=np.float64)
    return LatencyStats(
        mean_ms=float(np.mean(arr)),
        std_ms=float(np.std(arr)),
        min_ms=float(np.min(arr)),
        max_ms=float(np.max(arr)),
    )


def compute_throughput(mean_latency_ms: float) -> float:
    """
    Convert mean latency (ms/frame) to throughput (frames/second).

    throughput = 1000 / mean_latency_ms
    """
    if mean_latency_ms <= 0:
        raise ValueError("mean_latency_ms must be > 0.")
    return 1_000.0 / mean_latency_ms


def is_realtime(throughput_fps: float,
                threshold_fps:  float = 30.0) -> bool:
    """Return True if throughput_fps meets the real-time threshold."""
    return throughput_fps >= threshold_fps


# ---------------------------------------------------------------------------
# Optional – convenience batch profiler (used in Optional Task 2)
# ---------------------------------------------------------------------------

def profile_batch_sizes(model:       torch.nn.Module,
                        batch_sizes: List[int],
                        n_runs:      int = 30,
                        warmup:      int = 5,
                        input_tensor = None) -> Dict[int, float]:
    """
    Profile throughput at each batch size.

    Returns a dict  {batch_size: throughput_fps}.
    Throughput for batch B = B * 1000 / (latency_ms for batch B).
    """
    results: Dict[int, float] = {}
    device = input_tensor.device # This is a torch.device object
    dtype = input_tensor.dtype  # Also inferred from input_tensor
    for bs in batch_sizes:
        # Pass the 'device' object explicitly to make_input
        x = utils.make_input(batch_size=bs, device=device)
        stats = utils.measure_latency(model, x, n_runs=n_runs, warmup=warmup)
        fps = bs * 1_000.0 / stats.mean_ms
        results[bs] = fps
    return results
