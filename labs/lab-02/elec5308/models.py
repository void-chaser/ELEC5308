"""
models.py – CNN building blocks and architectures for ELEC5308 Lab 2.

This module provides reusable building blocks that mirror the concepts
covered in Lecture 2 (Computer Vision & Representation Learning):

  - ConvBlock     : Convolution → Batch Normalisation → Activation
  - ResidualBlock : Skip-connection block (as in ResNet)
  - SimpleCNN     : A lightweight baseline CNN for traffic-sign classification
  - get_pretrained_resnet : Fine-tunable ResNet-18 from torchvision

Students are expected to use these building blocks to assemble their own
architectures in the notebook.
"""

from __future__ import annotations

from typing import Optional
import torch
import torch.nn as nn
import torchvision.models as tv_models


# ---------------------------------------------------------------------------
# Building block: ConvBlock
# ---------------------------------------------------------------------------

class ConvBlock(nn.Module):
    """
    A single convolutional building block:

        Conv2d → BatchNorm2d → ReLU (→ optional MaxPool2d)

    This is the fundamental unit of most modern CNNs.  Batch normalisation
    stabilises training by keeping activations in a well-behaved range, and
    ReLU introduces the non-linearity needed to learn complex patterns.

    Parameters
    ----------
    in_channels : int
        Number of input feature-map channels.
    out_channels : int
        Number of output feature-map channels (i.e. number of learnable
        filters).
    kernel_size : int
        Spatial size of each convolutional filter (default 3 × 3).
    stride : int
        Step size of the convolution.  stride > 1 downsamples the feature map.
    padding : int
        Zero-padding added to both sides of the input.  'same' padding keeps
        the spatial size constant when stride = 1 and kernel_size = 3.
    pool : bool
        If True, append a 2 × 2 max-pooling layer that halves the spatial
        resolution.
    activation : nn.Module
        Non-linear activation function.  Defaults to ReLU(inplace=True).

    Example
    -------
    >>> block = ConvBlock(3, 32, kernel_size=3, padding=1, pool=True)
    >>> x = torch.randn(8, 3, 32, 32)   # batch of 8 RGB images, 32×32
    >>> block(x).shape
    torch.Size([8, 32, 16, 16])          # 32 feature maps, 16×16 after pooling
    """

    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        kernel_size: int = 3,
        stride: int = 1,
        padding: int = 1,
        pool: bool = False,
        activation: Optional[nn.Module] = None,
    ) -> None:
        super().__init__()
        layers: list[nn.Module] = [
            nn.Conv2d(in_channels, out_channels, kernel_size,
                      stride=stride, padding=padding, bias=False),
            nn.BatchNorm2d(out_channels),
            activation if activation is not None else nn.ReLU(inplace=True),
        ]
        if pool:
            layers.append(nn.MaxPool2d(kernel_size=2, stride=2))
        self.block = nn.Sequential(*layers)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.block(x)


# ---------------------------------------------------------------------------
# Building block: ResidualBlock
# ---------------------------------------------------------------------------

class ResidualBlock(nn.Module):
    """
    A residual (skip-connection) block as introduced in ResNet:

        y = F(x) + x

    where F(x) is a two-layer convolutional stack and x is the identity
    shortcut.  This allows gradients to flow directly through the skip path,
    solving the vanishing-gradient problem that plagued very deep networks.

    If *in_channels* ≠ *out_channels*, a 1 × 1 projection convolution is
    added to the skip path to match dimensions.

    Parameters
    ----------
    in_channels : int
    out_channels : int
    stride : int
        A stride > 1 in the first convolution downsamples the feature map.

    Example
    -------
    >>> block = ResidualBlock(64, 128, stride=2)
    >>> x = torch.randn(4, 64, 16, 16)
    >>> block(x).shape
    torch.Size([4, 128, 8, 8])
    """

    def __init__(self, in_channels: int, out_channels: int, stride: int = 1) -> None:
        super().__init__()
        self.conv_stack = nn.Sequential(
            nn.Conv2d(in_channels, out_channels, 3, stride=stride, padding=1, bias=False),
            nn.BatchNorm2d(out_channels),
            nn.ReLU(inplace=True),
            nn.Conv2d(out_channels, out_channels, 3, stride=1, padding=1, bias=False),
            nn.BatchNorm2d(out_channels),
        )
        # Projection shortcut to match dimensions when they change
        self.shortcut = nn.Sequential()
        if stride != 1 or in_channels != out_channels:
            self.shortcut = nn.Sequential(
                nn.Conv2d(in_channels, out_channels, 1, stride=stride, bias=False),
                nn.BatchNorm2d(out_channels),
            )
        self.relu = nn.ReLU(inplace=True)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.relu(self.conv_stack(x) + self.shortcut(x))


# ---------------------------------------------------------------------------
# Baseline model: SimpleCNN
# ---------------------------------------------------------------------------

class SimpleCNN(nn.Module):
    """
    A lightweight three-block CNN as a baseline for traffic-sign classification.

    Architecture (default, input 3 × 32 × 32):

        ConvBlock(3  → 32,  pool=True) → 32 × 16 × 16
        ConvBlock(32 → 64,  pool=True) → 64 ×  8 ×  8
        ConvBlock(64 → 128, pool=True) → 128 × 4 ×  4
        GlobalAveragePool              → 128
        Linear(128 → 256) + ReLU + Dropout(0.5)
        Linear(256 → num_classes)

    This is intentionally simple so that students can understand every layer
    and replace/extend it with their own design.

    Parameters
    ----------
    num_classes : int
        Number of output classes (43 for GTSRB).
    in_channels : int
        Number of input channels (3 for RGB images).
    dropout : float
        Dropout probability before the final classifier head.

    Example
    -------
    >>> model = SimpleCNN(num_classes=43)
    >>> x = torch.randn(8, 3, 32, 32)
    >>> model(x).shape
    torch.Size([8, 43])
    """

    def __init__(
        self,
        num_classes: int = 43,
        in_channels: int = 3,
        dropout: float = 0.5,
    ) -> None:
        super().__init__()
        self.features = nn.Sequential(
            ConvBlock(in_channels,  32,  kernel_size=3, padding=1, pool=True),
            ConvBlock(32,           64,  kernel_size=3, padding=1, pool=True),
            ConvBlock(64,           128, kernel_size=3, padding=1, pool=True),
        )
        # Global average pooling replaces flatten + large FC layer → fewer parameters
        self.global_pool = nn.AdaptiveAvgPool2d((1, 1))
        self.classifier = nn.Sequential(
            nn.Flatten(),
            nn.Linear(128, 256),
            nn.ReLU(inplace=True),
            nn.Dropout(dropout),
            nn.Linear(256, num_classes),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = self.features(x)
        x = self.global_pool(x)
        return self.classifier(x)


# ---------------------------------------------------------------------------
# Pretrained model factory
# ---------------------------------------------------------------------------

def get_pretrained_resnet(
    num_classes: int = 43,
    model_name: str = "resnet18",
    freeze_backbone: bool = True,
    pretrained: bool = True,
) -> nn.Module:
    """
    Return a ResNet model with a custom classification head for GTSRB.

    Transfer learning strategy:
      1. Load a ResNet pretrained on ImageNet (1.2 M labelled images).
      2. Replace the final fully-connected layer with a new one matching
         *num_classes* (43 for GTSRB).
      3. Optionally *freeze* all earlier layers so only the new head is
         trained in the first phase.

    When to freeze the backbone:
      - Small datasets / limited GPU memory → freeze → faster training.
      - After initial training, unfreeze all layers for fine-tuning.

    Parameters
    ----------
    num_classes : int
    model_name : {"resnet18", "resnet34", "resnet50"}
    freeze_backbone : bool
        If True, only the final FC layer is trainable initially.
    pretrained : bool
        Load ImageNet weights.

    Returns
    -------
    model : nn.Module

    Example
    -------
    >>> model = get_pretrained_resnet(num_classes=43, freeze_backbone=True)
    >>> trainable = count_parameters(model)
    >>> print(f"Trainable parameters: {trainable:,}")
    """
    weights = "IMAGENET1K_V1" if pretrained else None

    _factory = {
        "resnet18": tv_models.resnet18,
        "resnet34": tv_models.resnet34,
        "resnet50": tv_models.resnet50,
    }
    if model_name not in _factory:
        raise ValueError(f"model_name must be one of {list(_factory.keys())}")

    model = _factory[model_name](weights=weights)

    # Freeze backbone weights
    if freeze_backbone:
        for param in model.parameters():
            param.requires_grad = False

    # Replace the final classifier (always trainable)
    in_features = model.fc.in_features
    model.fc = nn.Linear(in_features, num_classes)

    n_train = count_parameters(model)
    n_total = count_parameters(model, trainable_only=False)
    print(
        f"🏗  {model_name} loaded — "
        f"trainable params: {n_train:,} / {n_total:,} "
        f"({'frozen backbone' if freeze_backbone else 'full fine-tune'})"
    )
    return model


# ---------------------------------------------------------------------------
# Utility: count parameters
# ---------------------------------------------------------------------------

def count_parameters(model: nn.Module, trainable_only: bool = True) -> int:
    """
    Count the number of (optionally trainable) parameters in a model.

    Parameters
    ----------
    model : nn.Module
    trainable_only : bool
        If True, count only parameters with requires_grad=True.

    Returns
    -------
    int
    """
    return sum(
        p.numel()
        for p in model.parameters()
        if (p.requires_grad if trainable_only else True)
    )
