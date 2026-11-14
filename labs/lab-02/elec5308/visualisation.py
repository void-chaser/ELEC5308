"""
visualisation.py – Plotting utilities for ELEC5308 Lab 2.

Provides clean, publication-ready figures for:
  • Sample images from the GTSRB dataset
  • Class distribution bar charts
  • Training loss / accuracy curves
"""

from __future__ import annotations

import math
from typing import Optional, Sequence
import random
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import numpy as np
import torch
from torch.utils.data import Dataset


# ---------------------------------------------------------------------------
# Sample images
# ---------------------------------------------------------------------------


def show_sample_images(
    dataset: Dataset,
    class_names: Optional[list[str]] = None,
    n_per_class: int = 4,
    classes_to_show: Optional[list[int]] = None,
    figsize_scale: float = 1.2,
    title: str = "GTSRB Sample Images",
) -> plt.Figure:
    """
    Display a grid of sample images, one row per class.

    Parameters
    ----------
    dataset : torch.utils.data.Dataset
        A dataset that returns (image_tensor, label) pairs.
    class_names : list of str, optional
        Row labels.  If None, integer class IDs are shown.
    n_per_class : int
        Number of sample images to show per class.
    classes_to_show : list of int, optional
        Subset of class IDs to display.  If None, all classes are shown.
    figsize_scale : float
        Scale factor for the figure size.
    title : str

    Returns
    -------
    matplotlib.figure.Figure
    """
    # Collect all samples per class
    all_class_samples: dict[int, list] = {}

    for img, label in dataset:
        label = int(label)
        if classes_to_show is not None and label not in classes_to_show:
            continue
        if label not in all_class_samples:
            all_class_samples[label] = []
        all_class_samples[label].append(img)

    # Select n_per_class random samples for each class
    class_samples: dict[int, list] = {}
    for cls in sorted(all_class_samples.keys()):
        if classes_to_show is not None and cls not in classes_to_show:
            continue
        # Ensure we don't try to sample more than available
        num_to_sample = min(n_per_class, len(all_class_samples[cls]))
        class_samples[cls] = random.sample(all_class_samples[cls], num_to_sample)

    classes = sorted(class_samples.keys())
    n_rows  = len(classes)
    # If no classes are found, handle the case gracefully
    if n_rows == 0:
        fig, ax = plt.subplots(figsize=(figsize_scale, figsize_scale))
        ax.text(0.5, 0.5, "No images to display for selected classes",
                horizontalalignment='center', verticalalignment='center')
        ax.axis('off')
        return fig

    n_cols  = n_per_class

    fig, axes = plt.subplots(
        n_rows, n_cols,
        figsize=(n_cols * figsize_scale, n_rows * figsize_scale),
    )
    if n_rows == 1:
        axes = axes[np.newaxis, :]
    # If there's only one column, axes will be 1D, make it 2D for consistent indexing
    if n_cols == 1:
        axes = axes[:, np.newaxis]

    fig.suptitle(title, fontsize=12, fontweight="bold")

    for r, cls in enumerate(classes):
        label_text = class_names[cls] if class_names else f"Class {cls}"
        axes[r, 0].set_ylabel(
            f"{cls}\n{label_text}", fontsize=6, rotation=0,
            ha="right", va="center", labelpad=60,
        )
        for c in range(n_cols):
            ax = axes[r, c]
            ax.axis("off")
            if c < len(class_samples[cls]):
                img = class_samples[cls][c]
                if isinstance(img, torch.Tensor):
                    img = img.permute(1, 2, 0).numpy()
                    # Clip to [0, 1] in case normalisation was applied
                    img = np.clip(img, 0, 1)
                ax.imshow(img)

    fig.tight_layout()
    return fig


# ---------------------------------------------------------------------------
# Class distribution
# ---------------------------------------------------------------------------

def plot_class_distribution(
    labels: Sequence[int],
    class_names: Optional[list[str]] = None,
    title: str = "Class Distribution",
    colour: str = "#E64626",   # University of Sydney red
    figsize: tuple = (16, 5),
) -> plt.Figure:
    """
    Plot a bar chart of per-class sample counts.

    Parameters
    ----------
    labels : array-like of int
        Class label for every sample.
    class_names : list of str, optional
    title : str
    colour : str
        Bar fill colour (hex or named colour).
    figsize : tuple

    Returns
    -------
    matplotlib.figure.Figure
    """
    labels = np.asarray(labels, dtype=int)
    unique, counts = np.unique(labels, return_counts=True)
    n_classes = max(unique) + 1

    # Fill in zeros for missing classes
    full_counts = np.zeros(n_classes, dtype=int)
    full_counts[unique] = counts

    x_ticks = np.arange(n_classes)
    x_labels = (
        [f"{i}\n{class_names[i][:20]}" for i in range(n_classes)]
        if class_names
        else [str(i) for i in range(n_classes)]
    )

    fig, ax = plt.subplots(figsize=figsize)
    bars = ax.bar(x_ticks, full_counts, color=colour, edgecolor="white", linewidth=0.5)

    ax.set_xlabel("Class", fontsize=10)
    ax.set_ylabel("Number of Samples", fontsize=10)
    ax.set_title(title, fontsize=12, fontweight="bold")
    ax.set_xticks(x_ticks)
    ax.set_xticklabels(x_labels, rotation=90, fontsize=6)
    ax.yaxis.set_major_formatter(plt.FuncFormatter(lambda x, _: f"{int(x):,}"))

    # Annotate total
    total = full_counts.sum()
    ax.text(
        0.98, 0.97, f"Total: {total:,} samples",
        transform=ax.transAxes, ha="right", va="top", fontsize=9,
    )

    fig.tight_layout()
    return fig


# ---------------------------------------------------------------------------
# Training history
# ---------------------------------------------------------------------------

def plot_training_history(
    history: dict,
    title: str = "Training History",
    figsize: tuple = (12, 4),
) -> plt.Figure:
    """
    Plot loss and accuracy curves from a training history dictionary.

    Parameters
    ----------
    history : dict
        Expected keys: 'train_loss', 'val_loss', 'train_acc', 'val_acc'.
        (Compatible with the dict returned by :class:`elec5308.Trainer.fit`.)
    title : str
    figsize : tuple

    Returns
    -------
    matplotlib.figure.Figure
    """
    epochs = range(1, len(history["train_loss"]) + 1)

    fig, (ax_loss, ax_acc) = plt.subplots(1, 2, figsize=figsize)
    fig.suptitle(title, fontsize=12, fontweight="bold")

    # --- Loss ---
    ax_loss.plot(epochs, history["train_loss"], "o-", label="Train", color="#E64626")
    ax_loss.plot(epochs, history["val_loss"],   "s--", label="Val",  color="#444444")
    ax_loss.set(xlabel="Epoch", ylabel="Cross-Entropy Loss", title="Loss")
    ax_loss.legend()
    ax_loss.grid(alpha=0.3)

    # --- Accuracy ---
    ax_acc.plot(epochs, history["train_acc"], "o-",  label="Train", color="#E64626")
    ax_acc.plot(epochs, history["val_acc"],   "s--", label="Val",   color="#444444")
    ax_acc.set(xlabel="Epoch", ylabel="Accuracy", title="Accuracy", ylim=(0, 1))
    ax_acc.yaxis.set_major_formatter(plt.FuncFormatter(lambda y, _: f"{y:.0%}"))
    ax_acc.legend()
    ax_acc.grid(alpha=0.3)

    fig.tight_layout()
    return fig
