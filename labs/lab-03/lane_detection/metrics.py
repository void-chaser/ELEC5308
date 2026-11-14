"""
lane_detection/metrics.py
--------------------------
Evaluation metrics for semantic segmentation.

Why not pixel accuracy?
-----------------------
As demonstrated in the lecture, pixel accuracy is highly misleading on
imbalanced road scenes.  A model that predicts background everywhere can
achieve 98 % pixel accuracy while completely failing to detect any lane
markings.  Always report IoU and Dice alongside pixel accuracy.

Metrics
-------
pixel_accuracy      – fraction of correctly classified pixels.
iou_per_class       – per-class Intersection over Union.
mean_iou            – mIoU averaged over present classes.
dice_per_class      – per-class Dice coefficient.
mean_dice           – mean Dice averaged over present classes.
segmentation_report – full metric report as a structured dict.

University of Sydney – ELEC5308 Intelligent Information Engineering Practice
"""

from __future__ import annotations

from typing import Dict, List, Optional

import torch


# ---------------------------------------------------------------------------
# Streaming confusion-matrix helpers
# ---------------------------------------------------------------------------

@torch.no_grad()
def batch_confusion_matrix(
    preds:        torch.Tensor,
    targets:      torch.Tensor,
    num_classes:  int,
    ignore_index: int = -1,
) -> torch.Tensor:
    """Return the confusion matrix for one segmentation batch.

    Rows are ground-truth classes and columns are predicted classes.  Raw
    logits are reduced to hard labels immediately, so callers can accumulate
    this ``C x C`` tensor across an epoch instead of retaining every logit and
    target tensor in host memory.
    """
    if preds.dim() == 4:
        pred_labels = preds.argmax(dim=1)
    elif preds.dim() == 3:
        pred_labels = preds
    else:
        raise ValueError(
            "preds must have shape (B, C, H, W) or (B, H, W)"
        )

    if pred_labels.shape != targets.shape:
        raise ValueError(
            "predicted labels and targets must have the same shape; "
            f"got {tuple(pred_labels.shape)} and {tuple(targets.shape)}"
        )

    pred_labels   = pred_labels.reshape(-1).long()
    target_labels = targets.reshape(-1).long()

    # Dataset targets are expected to be class indices.  Filtering the valid
    # range also keeps a malformed mask from producing invalid bincount bins.
    valid = (
        (target_labels != ignore_index)
        & (target_labels >= 0)
        & (target_labels < num_classes)
    )
    pred_labels   = pred_labels[valid]
    target_labels = target_labels[valid]

    bins = target_labels * num_classes + pred_labels
    return torch.bincount(
        bins, minlength=num_classes * num_classes
    ).reshape(num_classes, num_classes)


def metrics_from_confusion_matrix(
    confusion:        torch.Tensor,
    ignore_background: bool = False,
) -> Dict:
    """Compute epoch-level segmentation metrics from accumulated counts.

    This has the same dataset-level meaning as concatenating every prediction
    and target before calling :func:`pixel_accuracy`, :func:`mean_iou`, and
    :func:`mean_dice`, but its storage is constant in the dataset size.
    """
    if confusion.dim() != 2 or confusion.shape[0] != confusion.shape[1]:
        raise ValueError("confusion must be a square (C, C) tensor")

    counts    = confusion.to(dtype=torch.float32)
    true_sum  = counts.sum(dim=1)
    pred_sum  = counts.sum(dim=0)
    tp        = counts.diag()
    total     = counts.sum()

    union      = true_sum + pred_sum - tp
    dice_denom = true_sum + pred_sum
    nan        = torch.full_like(tp, float("nan"))

    iou  = torch.where(union > 0, tp / union, nan)
    dice = torch.where(dice_denom > 0, 2 * tp / dice_denom, nan)

    start = 1 if ignore_background else 0
    valid_iou  = iou[start:][~torch.isnan(iou[start:])]
    valid_dice = dice[start:][~torch.isnan(dice[start:])]

    return {
        "pixel_accuracy": (
            (tp.sum() / total).item() if total > 0 else 0.0
        ),
        "mean_iou": (
            valid_iou.mean().item() if valid_iou.numel() > 0 else 0.0
        ),
        "mean_dice": (
            valid_dice.mean().item() if valid_dice.numel() > 0 else 0.0
        ),
        "iou_per_class": iou,
        "dice_per_class": dice,
    }


# ---------------------------------------------------------------------------
# Pixel accuracy
# ---------------------------------------------------------------------------

def pixel_accuracy(
    preds:        torch.Tensor,
    targets:      torch.Tensor,
    ignore_index: int = -1,
) -> torch.Tensor:
    """
    Fraction of pixels whose predicted class matches the ground truth.

    ⚠️  This metric is presented in the lecture as the "Pixel Accuracy Trap".
        On imbalanced data (e.g. 98 % background), it does NOT reflect
        how well the model detects rare classes.  Use mIoU or Dice instead.

    Parameters
    ----------
    preds   : (B, C, H, W) raw logits  OR  (B, H, W) integer predictions.
    targets : (B, H, W) integer class labels.

    Returns
    -------
    Scalar float tensor in [0, 1].
    """
    if preds.dim() == 4:
        pred_labels = preds.argmax(dim=1)   # (B, H, W)
    else:
        pred_labels = preds

    valid   = targets != ignore_index
    correct = (pred_labels == targets) & valid

    n_valid   = valid.sum().float()
    n_correct = correct.sum().float()

    return n_correct / n_valid if n_valid > 0 else torch.tensor(0.0)


# ---------------------------------------------------------------------------
# Intersection over Union (Jaccard Index)
# ---------------------------------------------------------------------------

def iou_per_class(
    preds:        torch.Tensor,
    targets:      torch.Tensor,
    num_classes:  int,
    ignore_index: int = -1,
) -> torch.Tensor:
    """
    Per-class Intersection over Union.

    IoU_c = |P_c ∩ G_c| / |P_c ∪ G_c|
          = TP_c / (TP_c + FP_c + FN_c)

    IoU penalises both false positives (predicting a pixel as class c
    when it is not) and false negatives (missing a pixel of class c).

    Parameters
    ----------
    preds        : (B, C, H, W) raw logits  OR  (B, H, W) integer predictions.
    targets      : (B, H, W) integer labels.
    num_classes  : C.
    ignore_index : pixels with this label are excluded.

    Returns
    -------
    iou : torch.Tensor shape (C,).
          NaN for classes not present in this batch.
    """
    if preds.dim() == 4:
        pred_labels = preds.argmax(dim=1).view(-1)
    else:
        pred_labels = preds.view(-1)

    target_labels = targets.view(-1)
    valid         = target_labels != ignore_index
    pred_labels   = pred_labels[valid]
    target_labels = target_labels[valid]

    iou = torch.full((num_classes,), float("nan"))
    for c in range(num_classes):
        tp = ((pred_labels == c) & (target_labels == c)).sum().float()
        fp = ((pred_labels == c) & (target_labels != c)).sum().float()
        fn = ((pred_labels != c) & (target_labels == c)).sum().float()
        denom = tp + fp + fn
        if denom > 0:
            iou[c] = tp / denom

    return iou


def mean_iou(
    preds:             torch.Tensor,
    targets:           torch.Tensor,
    num_classes:       int,
    ignore_index:      int  = -1,
    ignore_background: bool = False,
) -> float:
    """
    Mean IoU (mIoU) — the standard evaluation metric for segmentation.

    Averages per-class IoU so that every class contributes equally,
    regardless of how many pixels it occupies.  This prevents the
    background class from dominating the metric.

    Parameters
    ----------
    ignore_background : If True, class 0 (background) is excluded.
                        Common in lane-detection evaluations.

    Returns
    -------
    float in [0, 1].
    """
    iou   = iou_per_class(preds, targets, num_classes, ignore_index)
    start = 1 if ignore_background else 0
    valid = iou[start:][~torch.isnan(iou[start:])]
    return valid.mean().item() if len(valid) > 0 else 0.0


# ---------------------------------------------------------------------------
# Dice coefficient (F1 for segmentation)
# ---------------------------------------------------------------------------

def dice_per_class(
    preds:        torch.Tensor,
    targets:      torch.Tensor,
    num_classes:  int,
    ignore_index: int = -1,
) -> torch.Tensor:
    """
    Per-class Dice coefficient (F1 score at the pixel level).

    Dice_c = 2 · TP_c / (2 · TP_c + FP_c + FN_c)

    Dice tends to yield slightly higher numerical values than IoU and
    prioritises the overlapping intersection relative to the total pixel
    budget of both prediction and ground truth.

    Because of the monotonic relationship between Dice and IoU, a model
    that maximises one also maximises the other.

    Parameters
    ----------
    preds        : (B, C, H, W) raw logits  OR  (B, H, W) integer predictions.
    targets      : (B, H, W) integer labels.
    num_classes  : C.
    ignore_index : pixels with this label are excluded.

    Returns
    -------
    dice : torch.Tensor shape (C,).
           NaN for classes absent from this batch.
    """
    if preds.dim() == 4:
        pred_labels = preds.argmax(dim=1).view(-1)
    else:
        pred_labels = preds.view(-1)

    target_labels = targets.view(-1)
    valid         = target_labels != ignore_index
    pred_labels   = pred_labels[valid]
    target_labels = target_labels[valid]

    dice = torch.full((num_classes,), float("nan"))
    for c in range(num_classes):
        tp = ((pred_labels == c) & (target_labels == c)).sum().float()
        fp = ((pred_labels == c) & (target_labels != c)).sum().float()
        fn = ((pred_labels != c) & (target_labels == c)).sum().float()
        denom = 2 * tp + fp + fn
        if denom > 0:
            dice[c] = (2 * tp) / denom

    return dice


def mean_dice(
    preds:             torch.Tensor,
    targets:           torch.Tensor,
    num_classes:       int,
    ignore_index:      int  = -1,
    ignore_background: bool = False,
) -> float:
    """
    Mean Dice score averaged over all classes present in the batch.

    Returns
    -------
    float in [0, 1].
    """
    d     = dice_per_class(preds, targets, num_classes, ignore_index)
    start = 1 if ignore_background else 0
    valid = d[start:][~torch.isnan(d[start:])]
    return valid.mean().item() if len(valid) > 0 else 0.0


# ---------------------------------------------------------------------------
# Comprehensive metric report
# ---------------------------------------------------------------------------

def segmentation_report(
    preds:        torch.Tensor,
    targets:      torch.Tensor,
    num_classes:  int,
    class_names:  Optional[List[str]] = None,
    ignore_index: int = -1,
) -> Dict:
    """
    Compute and return a comprehensive metric dictionary.

    Parameters
    ----------
    preds        : (B, C, H, W) raw logits.
    targets      : (B, H, W) integer labels.
    num_classes  : C.
    class_names  : list of strings, one per class (default: class_0, …).
    ignore_index : pixels to exclude.

    Returns
    -------
    report : dict with keys
        pixel_accuracy  – float
        mean_iou        – float
        mean_dice       – float
        iou_per_class   – dict {class_name: float | None}
        dice_per_class  – dict {class_name: float | None}
    """
    if class_names is None:
        class_names = [f"class_{c}" for c in range(num_classes)]

    pa   = pixel_accuracy(preds, targets, ignore_index)
    iou  = iou_per_class(preds, targets, num_classes, ignore_index)
    dice = dice_per_class(preds, targets, num_classes, ignore_index)

    def _safe(t: torch.Tensor) -> Optional[float]:
        return t.item() if not torch.isnan(t) else None

    return {
        "pixel_accuracy": pa.item() if hasattr(pa, "item") else float(pa),
        "mean_iou":       mean_iou(preds, targets, num_classes, ignore_index),
        "mean_dice":      mean_dice(preds, targets, num_classes, ignore_index),
        "iou_per_class":  {class_names[c]: _safe(iou[c])  for c in range(num_classes)},
        "dice_per_class": {class_names[c]: _safe(dice[c]) for c in range(num_classes)},
    }
