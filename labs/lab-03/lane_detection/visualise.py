"""
lane_detection/visualise.py
-----------------------------
Visualisation utilities for the Lane and Road Detection lab.

Functions
---------
overlay_mask          – blend a colour mask onto an RGB image.
show_pipeline_steps   – display each stage of the classical pipeline.
show_sample_grid      – grid of images with overlaid ground-truth masks.
show_predictions      – side-by-side: input | ground truth | prediction.
plot_training_history – training curves for loss, mIoU, and Dice.
show_bev_from_mask    – apply IPM to a segmentation mask and display BEV.
compare_loss_curves   – overlay multiple training histories on one figure.

University of Sydney – ELEC5308 Intelligent Information Engineering Practice
"""

from __future__ import annotations

from typing import Dict, List, Optional, Tuple

import cv2
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np
import torch


# ---------------------------------------------------------------------------
# Colour palette
# ---------------------------------------------------------------------------

# Default RGB palette: index = class id
DEFAULT_PALETTE: List[Tuple[int, int, int]] = [
    (30,  30,  30),     # 0 – background  (dark grey)
    (0,  200,  80),     # 1 – lane / road (green)
    (220,  60,   0),    # 2 – extra class (orange)
    (0,  120, 255),     # 3 – extra class (blue)
    (220,   0, 220),    # 4 – extra class (magenta)
]

CLASS_NAMES_DEFAULT = ["background", "lane", "road", "other", "extra"]


# ---------------------------------------------------------------------------
# Helper: BGR → RGB
# ---------------------------------------------------------------------------

def _bgr_to_rgb(image: np.ndarray) -> np.ndarray:
    if image.ndim == 3 and image.shape[2] == 3:
        return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    return image


# ---------------------------------------------------------------------------
# Mask overlay
# ---------------------------------------------------------------------------

def overlay_mask(
    image_rgb: np.ndarray,
    mask:      np.ndarray,
    palette:   Optional[List[Tuple[int, int, int]]] = None,
    alpha:     float = 0.45,
) -> np.ndarray:
    """
    Blend a colour-coded class mask onto an RGB image.

    Parameters
    ----------
    image_rgb : np.ndarray  (H, W, 3) uint8.
    mask      : np.ndarray  (H, W)    integer class labels.
    palette   : list of (R, G, B) tuples; uses DEFAULT_PALETTE if None.
    alpha     : blending weight for the mask layer [0, 1].

    Returns
    -------
    blended : np.ndarray (H, W, 3) uint8.
    """
    if palette is None:
        palette = DEFAULT_PALETTE

    colour_mask = np.zeros_like(image_rgb, dtype=np.uint8)
    for cls_id, colour in enumerate(palette):
        colour_mask[mask == cls_id] = colour

    blended = (
        image_rgb.astype(np.float32) * (1 - alpha)
        + colour_mask.astype(np.float32) * alpha
    ).clip(0, 255).astype(np.uint8)

    return blended


# ---------------------------------------------------------------------------
# Classical pipeline visualisation
# ---------------------------------------------------------------------------

def show_pipeline_steps(
    result:  dict,
    figsize: Tuple[int, int] = (22, 5),
    title:   str = "Classical Lane Detection Pipeline",
) -> plt.Figure:
    """
    Display each intermediate result of the classical pipeline side by side.

    Parameters
    ----------
    result : dict returned by ``classical.run_classical_pipeline``.
    """
    steps = [
        ("1. Input Image",       _bgr_to_rgb(result["image_bgr"])),
        ("2. HSV Colour Mask",   result["hsv_mask"]),
        ("3. Canny Edges",       result["edges"]),
        ("4. ROI Masked Edges",  result["masked_edges"]),
        ("5. Lane Overlay",      _bgr_to_rgb(result["lane_overlay"])),
        ("6. Bird's-Eye View",   _bgr_to_rgb(result["bev_image"])),
    ]

    fig, axes = plt.subplots(1, len(steps), figsize=figsize)
    fig.suptitle(title, fontsize=13, fontweight="bold", y=1.02)

    for ax, (label, img) in zip(axes, steps):
        if img.ndim == 2:
            ax.imshow(img, cmap="gray")
        else:
            ax.imshow(img)
        ax.set_title(label, fontsize=9, fontweight="bold")
        ax.axis("off")

    plt.tight_layout()
    return fig


# ---------------------------------------------------------------------------
# Sample grid (dataset exploration)
# ---------------------------------------------------------------------------

def _denorm(tensor: torch.Tensor) -> np.ndarray:
    """Reverse ImageNet normalisation and return (H, W, 3) uint8."""
    mean = np.array([0.485, 0.456, 0.406])
    std  = np.array([0.229, 0.224, 0.225])
    img  = tensor.permute(1, 2, 0).numpy()
    img  = (img * std + mean).clip(0, 1)
    return (img * 255).astype(np.uint8)


def show_sample_grid(
    images:      torch.Tensor,
    masks:       torch.Tensor,
    n_cols:      int = 4,
    class_names: Optional[List[str]] = None,
    palette:     Optional[List[Tuple[int, int, int]]] = None,
    figsize:     Optional[Tuple[int, int]] = None,
) -> plt.Figure:
    """
    Display a grid of images overlaid with their ground-truth masks.

    Parameters
    ----------
    images      : (B, 3, H, W) normalised tensors.
    masks       : (B, H, W)    integer label tensors.
    n_cols      : number of columns in the grid.
    class_names : list of class name strings for the legend.
    palette     : list of (R, G, B) colours; defaults to DEFAULT_PALETTE.
    """
    if palette is None:
        palette = DEFAULT_PALETTE
    if class_names is None:
        class_names = CLASS_NAMES_DEFAULT

    B     = min(images.size(0), n_cols * 3)
    n_rows = (B + n_cols - 1) // n_cols

    if figsize is None:
        figsize = (n_cols * 4, n_rows * 3)

    fig, axes = plt.subplots(n_rows, n_cols, figsize=figsize)
    axes = np.array(axes).flatten()

    for i in range(B):
        img_u8   = _denorm(images[i])
        mask_np  = masks[i].numpy()
        blended  = overlay_mask(img_u8, mask_np, palette)
        axes[i].imshow(blended)
        axes[i].axis("off")

    for ax in axes[B:]:
        ax.axis("off")

    # Legend
    n_classes = len(class_names)
    patches = [
        mpatches.Patch(
            facecolor=tuple(c / 255 for c in palette[j]),
            label=class_names[j],
        )
        for j in range(min(n_classes, len(palette)))
    ]
    fig.legend(handles=patches, loc="lower center",
               ncol=n_classes, fontsize=9, framealpha=0.9)

    plt.tight_layout()
    return fig


# ---------------------------------------------------------------------------
# Prediction comparison
# ---------------------------------------------------------------------------

def show_predictions(
    images:    torch.Tensor,
    preds:     torch.Tensor,
    targets:   torch.Tensor,
    n_samples: int = 4,
    palette:   Optional[List[Tuple[int, int, int]]] = None,
    class_names: Optional[List[str]] = None,
) -> plt.Figure:
    """
    Side-by-side display: Input Image | Ground Truth | Model Prediction.

    Parameters
    ----------
    images    : (B, 3, H, W) normalised tensors.
    preds     : (B, C, H, W) raw logits from the model.
    targets   : (B, H, W)    integer ground-truth labels.
    n_samples : number of rows (samples) to display.
    """
    if palette is None:
        palette = DEFAULT_PALETTE
    if class_names is None:
        class_names = CLASS_NAMES_DEFAULT

    pred_labels = preds.argmax(dim=1)   # (B, H, W)
    n = min(n_samples, images.size(0))

    fig, axes = plt.subplots(n, 3, figsize=(13, n * 3.5))
    if n == 1:
        axes = axes[np.newaxis, :]

    col_titles = ["Input Image", "Ground Truth", "Prediction"]
    for j, title in enumerate(col_titles):
        axes[0, j].set_title(title, fontsize=12, fontweight="bold")

    for i in range(n):
        img_u8  = _denorm(images[i])
        gt_mask = targets[i].numpy()
        pr_mask = pred_labels[i].numpy()

        axes[i, 0].imshow(img_u8)
        axes[i, 1].imshow(overlay_mask(img_u8, gt_mask, palette))
        axes[i, 2].imshow(overlay_mask(img_u8, pr_mask, palette))

        for ax in axes[i]:
            ax.axis("off")

    # Legend
    n_classes = len(class_names)
    patches = [
        mpatches.Patch(
            facecolor=tuple(c / 255 for c in palette[j]),
            label=class_names[j],
        )
        for j in range(min(n_classes, len(palette)))
    ]
    fig.legend(handles=patches, loc="lower center",
               ncol=n_classes, fontsize=9, framealpha=0.9)

    plt.tight_layout()
    return fig


# ---------------------------------------------------------------------------
# Training history
# ---------------------------------------------------------------------------

def plot_training_history(
    history: Dict[str, list],
    figsize: Tuple[int, int] = (15, 4),
) -> plt.Figure:
    """
    Plot training and validation loss, mIoU, and Dice over epochs.

    Parameters
    ----------
    history : dict returned by ``Trainer.run()`` with keys
              train_loss, val_loss, train_miou, val_miou,
              train_dice, val_dice.
    """
    epochs = range(1, len(history["train_loss"]) + 1)
    fig, axes = plt.subplots(1, 3, figsize=figsize)

    panels = [
        ("Loss",        "train_loss",  "val_loss"),
        ("mIoU",        "train_miou",  "val_miou"),
        ("Mean Dice",   "train_dice",  "val_dice"),
    ]

    for ax, (title, tr_key, va_key) in zip(axes, panels):
        ax.plot(epochs, history[tr_key], label="Train", linewidth=2)
        ax.plot(epochs, history[va_key], label="Val",   linewidth=2,
                linestyle="--")
        ax.set_title(title, fontweight="bold")
        ax.set_xlabel("Epoch")
        ax.legend()
        ax.grid(alpha=0.3)

    plt.suptitle("Training History", fontsize=13, fontweight="bold")
    plt.tight_layout()
    return fig


def compare_loss_curves(
    histories:  Dict[str, Dict[str, list]],
    metric:     str = "val_miou",
    figsize:    Tuple[int, int] = (8, 4),
) -> plt.Figure:
    """
    Overlay validation metric curves from multiple experiment runs.

    Parameters
    ----------
    histories : dict of {experiment_label: history_dict}.
    metric    : which history key to plot (e.g. 'val_miou', 'val_loss').

    Example
    -------
    compare_loss_curves({
        "CE":           history_ce,
        "Focal":        history_focal,
        "Combined":     history_combined,
    }, metric="val_miou")
    """
    fig, ax = plt.subplots(figsize=figsize)

    for label, history in histories.items():
        if metric in history:
            epochs = range(1, len(history[metric]) + 1)
            ax.plot(epochs, history[metric], label=label, linewidth=2)

    ax.set_title(f"Experiment Comparison – {metric}", fontweight="bold")
    ax.set_xlabel("Epoch")
    ax.set_ylabel(metric)
    ax.legend()
    ax.grid(alpha=0.3)
    plt.tight_layout()
    return fig


# ---------------------------------------------------------------------------
# BEV from segmentation mask
# ---------------------------------------------------------------------------

def show_bev_from_mask(
    image_rgb:  np.ndarray,
    mask:       np.ndarray,
    M:          np.ndarray,
    dst_size:   Tuple[int, int],
    palette:    Optional[List[Tuple[int, int, int]]] = None,
    figsize:    Tuple[int, int] = (14, 5),
) -> plt.Figure:
    """
    Display (left-to-right):  input image  |  segmentation mask overlay
    |  bird's-eye-view (BEV) segmentation mask.

    Parameters
    ----------
    image_rgb  : (H, W, 3) uint8 RGB image.
    mask       : (H, W) integer class labels.
    M          : 3×3 IPM homography from ``classical.compute_ipm_matrix``.
    dst_size   : (out_H, out_W) of the BEV output.
    """
    if palette is None:
        palette = DEFAULT_PALETTE

    out_H, out_W = dst_size

    # Build colour mask and warp to BEV
    colour_mask_u8 = np.zeros((*mask.shape, 3), dtype=np.uint8)
    for cls_id, colour in enumerate(palette):
        colour_mask_u8[mask == cls_id] = colour

    # Warp with INTER_NEAREST to preserve class label edges
    bev_mask = cv2.warpPerspective(
        mask.astype(np.uint8), M, (out_W, out_H),
        flags=cv2.INTER_NEAREST,
    )
    bev_colour = cv2.warpPerspective(
        colour_mask_u8, M, (out_W, out_H),
    )

    fig, axes = plt.subplots(1, 3, figsize=figsize)
    axes[0].imshow(image_rgb)
    axes[0].set_title("Input Image",         fontweight="bold")

    axes[1].imshow(overlay_mask(image_rgb, mask, palette))
    axes[1].set_title("Segmentation Mask",   fontweight="bold")

    axes[2].imshow(bev_colour)
    axes[2].set_title("BEV Segmentation",    fontweight="bold")

    for ax in axes:
        ax.axis("off")

    plt.suptitle("From Mask to Bird's-Eye View", fontsize=13,
                 fontweight="bold")
    plt.tight_layout()
    return fig
