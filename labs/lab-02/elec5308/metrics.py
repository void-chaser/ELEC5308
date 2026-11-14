"""
metrics.py – Evaluation metrics for multi-class classification.

Implements the metric pipeline covered in Lecture 2:
  • Confusion matrix (binary and multi-class)
  • Accuracy
  • Precision, Recall, F1-Score (per-class, macro, micro, weighted)

All functions accept NumPy arrays or Python lists of integer labels.
"""

from __future__ import annotations

from typing import Optional, Sequence

import numpy as np
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
import pandas as pd
from sklearn.metrics import (
    confusion_matrix,
    precision_score,
    recall_score,
    f1_score,
    accuracy_score,
    classification_report,
)


# ---------------------------------------------------------------------------
# Core metrics function
# ---------------------------------------------------------------------------

def compute_metrics(
    y_true: Sequence[int],
    y_pred: Sequence[int],
    num_classes: int,
    class_names: Optional[list[str]] = None,
) -> dict:
    """
    Compute a comprehensive set of classification metrics.

    Aggregation strategies (as covered in Lecture 2):

    * **Macro average** – compute metric per class, then take the unweighted
      mean.  Every class contributes equally regardless of its sample count.
      Sensitive to rare classes.

    * **Micro average** – aggregate TP/FP/FN across all classes before
      computing the metric.  Dominated by frequent classes.

    * **Weighted average** – like macro, but weights each class by its
      *support* (number of true instances).  Best summary for imbalanced data.

    Parameters
    ----------
    y_true : array-like of int
        Ground-truth class labels.
    y_pred : array-like of int
        Predicted class labels.
    num_classes : int
        Total number of classes (used to build the full confusion matrix even
        if some classes have no predictions in this batch).
    class_names : list of str, optional
        Human-readable class names for the returned report.

    Returns
    -------
    dict with keys:
        accuracy, confusion_matrix,
        precision_{macro,micro,weighted}, recall_{macro,micro,weighted},
        f1_{macro,micro,weighted},
        per_class_precision, per_class_recall, per_class_f1
    """
    y_true = np.asarray(y_true, dtype=int)
    y_pred = np.asarray(y_pred, dtype=int)

    labels = list(range(num_classes))

    cm = confusion_matrix(y_true, y_pred, labels=labels)

    results: dict = {
        # Overall
        "accuracy": float(accuracy_score(y_true, y_pred)),
        "confusion_matrix": cm,

        # Macro (unweighted mean over classes)
        "precision_macro": float(precision_score(y_true, y_pred, labels=labels,
                                                  average="macro", zero_division=0)),
        "recall_macro":    float(recall_score(y_true, y_pred, labels=labels,
                                              average="macro", zero_division=0)),
        "f1_macro":        float(f1_score(y_true, y_pred, labels=labels,
                                          average="macro", zero_division=0)),

        # Micro (global TP/FP/FN)
        "precision_micro": float(precision_score(y_true, y_pred, labels=labels,
                                                  average="micro", zero_division=0)),
        "recall_micro":    float(recall_score(y_true, y_pred, labels=labels,
                                              average="micro", zero_division=0)),
        "f1_micro":        float(f1_score(y_true, y_pred, labels=labels,
                                          average="micro", zero_division=0)),

        # Weighted (by support)
        "precision_weighted": float(precision_score(y_true, y_pred, labels=labels,
                                                     average="weighted", zero_division=0)),
        "recall_weighted":    float(recall_score(y_true, y_pred, labels=labels,
                                                 average="weighted", zero_division=0)),
        "f1_weighted":        float(f1_score(y_true, y_pred, labels=labels,
                                             average="weighted", zero_division=0)),

        # Per-class arrays
        "per_class_precision": precision_score(y_true, y_pred, labels=labels,
                                               average=None, zero_division=0).tolist(),
        "per_class_recall":    recall_score(y_true, y_pred, labels=labels,
                                            average=None, zero_division=0).tolist(),
        "per_class_f1":        f1_score(y_true, y_pred, labels=labels,
                                        average=None, zero_division=0).tolist(),
    }
    return results


# ---------------------------------------------------------------------------
# Classification report as a DataFrame
# ---------------------------------------------------------------------------

def classification_report_df(
    y_true: Sequence[int],
    y_pred: Sequence[int],
    class_names: Optional[list[str]] = None,
) -> pd.DataFrame:
    """
    Return a Pandas DataFrame version of sklearn's classification_report.

    Useful for display in Jupyter notebooks and for saving to CometML.

    Parameters
    ----------
    y_true, y_pred : array-like of int
    class_names : list of str, optional

    Returns
    -------
    pd.DataFrame
    """
    report = classification_report(
        y_true, y_pred,
        target_names=class_names,
        output_dict=True,
        zero_division=0,
    )
    df = pd.DataFrame(report).T
    df.index.name = "class"
    return df.round(4)


# ---------------------------------------------------------------------------
# Confusion matrix visualisation
# ---------------------------------------------------------------------------

def plot_confusion_matrix(
    cm: np.ndarray,
    class_names: Optional[list[str]] = None,
    normalise: bool = True,
    figsize: tuple = (14, 12),
    title: str = "Confusion Matrix",
    cmap: str = "Blues",
    top_k: Optional[int] = None,
) -> plt.Figure:
    """
    Plot a confusion matrix as an annotated heatmap.

    Parameters
    ----------
    cm : np.ndarray of shape (n_classes, n_classes)
        Confusion matrix from :func:`compute_metrics` or
        ``sklearn.metrics.confusion_matrix``.
    class_names : list of str, optional
        Tick labels.
    normalise : bool
        If True, normalise each row by its true-class support so that the
        colour encodes recall (diagonal = per-class recall).
    figsize : tuple
        Figure size in inches.
    title : str
    cmap : str
        Matplotlib colourmap name.
    top_k : int, optional
        If provided, only display the *top_k* most confused class pairs
        (off-diagonal) for readability.

    Returns
    -------
    matplotlib.figure.Figure
    """
    n = cm.shape[0]
    if class_names is None:
        class_names = [str(i) for i in range(n)]

    if normalise:
        cm_display = cm.astype(float)
        row_sums = cm_display.sum(axis=1, keepdims=True)
        row_sums[row_sums == 0] = 1  # avoid division by zero
        cm_display = cm_display / row_sums
        fmt = ".2f"
        vmin, vmax = 0.0, 1.0
    else:
        cm_display = cm.astype(float)
        fmt = "d"
        vmin, vmax = 0, cm.max()

    fig, ax = plt.subplots(figsize=figsize)
    im = ax.imshow(cm_display, interpolation="nearest", cmap=cmap,
                   vmin=vmin, vmax=vmax, aspect="auto")
    plt.colorbar(im, ax=ax, fraction=0.046, pad=0.04)

    ax.set(
        xticks=range(n), yticks=range(n),
        xticklabels=class_names, yticklabels=class_names,
        xlabel="Predicted Class", ylabel="Actual Class",
        title=title,
    )
    plt.setp(ax.get_xticklabels(), rotation=45, ha="right", fontsize=7)
    plt.setp(ax.get_yticklabels(), fontsize=7)

    # Annotate only if n is small enough to be legible
    if n <= 20:
        thresh = (cm_display.max() + cm_display.min()) / 2
        for i in range(n):
            for j in range(n):
                val = cm_display[i, j]
                text = format(val, fmt) if not normalise else f"{val:.2f}"
                ax.text(j, i, text, ha="center", va="center",
                        color="white" if val > thresh else "black", fontsize=6)

    fig.tight_layout()
    return fig


# ---------------------------------------------------------------------------
# Helper: top confused pairs
# ---------------------------------------------------------------------------

def top_confused_pairs(
    cm: np.ndarray,
    class_names: Optional[list[str]] = None,
    k: int = 10,
) -> pd.DataFrame:
    """
    Return the *k* most confused (actual, predicted) class pairs.

    Useful for diagnosing where your model struggles.

    Parameters
    ----------
    cm : np.ndarray
    class_names : list of str, optional
    k : int

    Returns
    -------
    pd.DataFrame with columns [actual, predicted, count]
    """
    n = cm.shape[0]
    if class_names is None:
        class_names = [str(i) for i in range(n)]

    rows = []
    for i in range(n):
        for j in range(n):
            if i != j and cm[i, j] > 0:
                rows.append({
                    "actual":    class_names[i],
                    "predicted": class_names[j],
                    "count":     int(cm[i, j]),
                })
    df = pd.DataFrame(rows).sort_values("count", ascending=False).head(k)
    return df.reset_index(drop=True)
