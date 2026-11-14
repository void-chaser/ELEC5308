"""
lane_detection/losses.py
-------------------------
Loss functions for semantic segmentation of lane and road scenes.

All loss functions share the same signature convention:

    loss(preds, targets) → scalar tensor

where:
    preds   : torch.Tensor  (B, C, H, W) – raw logits (not softmax/sigmoid).
    targets : torch.Tensor  (B, H, W)    – integer class labels (long).

Functions / Classes
-------------------
cross_entropy_loss          – Standard pixel-level cross-entropy.
weighted_cross_entropy_loss – CE with inverse-frequency class weights.
FocalLoss                   – Lin et al. RetinaNet (2017). ICCV.
focal_loss                  – Functional wrapper.
soft_dice_loss              – Differentiable Dice over soft probabilities.
CombinedLoss                – Weighted sum: focal + soft Dice (recommended).

University of Sydney – ELEC5308 Intelligent Information Engineering Practice
"""

from __future__ import annotations

from typing import List, Optional, Union

import torch
import torch.nn as nn
import torch.nn.functional as F


# ---------------------------------------------------------------------------
# Cross-entropy (baseline)
# ---------------------------------------------------------------------------

def cross_entropy_loss(
    preds:        torch.Tensor,
    targets:      torch.Tensor,
    ignore_index: int = -1,
) -> torch.Tensor:
    """
    Standard pixel-level cross-entropy loss.

    Treats every pixel equally regardless of class frequency.

    ⚠️  In road-scene datasets, the background class typically occupies
        80–95 % of pixels.  Using plain CE will cause the model to ignore
        rare but safety-critical classes such as lane markings.
    """
    return F.cross_entropy(preds, targets, ignore_index=ignore_index)


# ---------------------------------------------------------------------------
# Weighted cross-entropy
# ---------------------------------------------------------------------------

def weighted_cross_entropy_loss(
    preds:        torch.Tensor,
    targets:      torch.Tensor,
    num_classes:  int,
    ignore_index: int = -1,
) -> torch.Tensor:
    """
    Cross-entropy with per-class inverse-frequency weights.

    Weight for class c  =  N_total / (N_c + ε)

    This ensures that rare classes (e.g. lane pixels at 2 % of the image)
    produce the same total gradient magnitude as the dominant background.

    Parameters
    ----------
    preds        : (B, C, H, W) raw logits.
    targets      : (B, H, W) integer labels in [0, num_classes).
    num_classes  : C (number of classes).
    ignore_index : pixels with this label are excluded.
    """
    valid_mask    = targets != ignore_index
    valid_targets = targets[valid_mask]

    counts = torch.zeros(num_classes, device=targets.device, dtype=torch.float)
    for c in range(num_classes):
        counts[c] = (valid_targets == c).sum().float()

    total   = counts.sum() + 1e-6
    weights = total / (counts + 1e-6)
    weights = weights / weights.sum()   # normalise to sum = 1

    return F.cross_entropy(
        preds, targets, weight=weights, ignore_index=ignore_index
    )


# ---------------------------------------------------------------------------
# Focal loss
# ---------------------------------------------------------------------------

class FocalLoss(nn.Module):
    """
    Focal Loss for semantic segmentation.

    FL(p_t) = -α · (1 - p_t)^γ · log(p_t)

    The modulating factor (1 - p_t)^γ down-weights easy, well-classified
    pixels (large p_t) and focuses training on hard, misclassified ones.

    Intuition
    ---------
    Think of a class with 100 students.  95 ace every quiz; 5 struggle.
    A teacher using plain CE spends equal time on each student.  A smarter
    teacher notices the top 95 need no attention and redirects effort to
    the 5 who need help.  Focal Loss does exactly this for pixels.

    Parameters
    ----------
    gamma         : Focusing parameter. γ=0 reduces FL to CE; γ=2 is
                    the recommended default (Lin et al., 2017).
    alpha         : Per-class balancing factor.
                    - None → uniform (α=1 for all classes).
                    - float → same α for every class.
                    - list[float] → one α per class index.
    reduction     : 'mean' (default) or 'sum'.
    ignore_index  : pixels with this label are excluded.

    Reference
    ---------
    Lin, T.-Y., Goyal, P., Girshick, R., He, K., & Dollár, P. (2017).
    Focal Loss for Dense Object Detection.  ICCV.
    """

    def __init__(
        self,
        gamma:        float = 2.0,
        alpha:        Optional[Union[float, List[float]]] = None,
        reduction:    str   = "mean",
        ignore_index: int   = -1,
    ):
        super().__init__()
        self.gamma        = gamma
        self.alpha        = alpha
        self.reduction    = reduction
        self.ignore_index = ignore_index

    def forward(
        self,
        preds:   torch.Tensor,
        targets: torch.Tensor,
    ) -> torch.Tensor:
        """
        Parameters
        ----------
        preds   : (B, C, H, W) raw logits.
        targets : (B, H, W)    integer labels in [0, C).
                  Values equal to ignore_index are masked out.
        """
        B, C, H, W = preds.shape

        # ── Build per-class α tensor ─────────────────────────────────────
        if self.alpha is None:
            alpha_t = torch.ones(C, device=preds.device)
        elif isinstance(self.alpha, (int, float)):
            alpha_t = torch.full((C,), float(self.alpha), device=preds.device)
        else:
            alpha_t = torch.tensor(self.alpha, dtype=torch.float,
                                   device=preds.device)

        # ── Log-probabilities and probabilities ──────────────────────────
        log_prob = F.log_softmax(preds, dim=1)   # (B, C, H, W)
        prob     = torch.exp(log_prob)            # (B, C, H, W)

        # Flatten spatial dims: (B, C, H, W) → (N, C) where N = B·H·W
        log_prob_flat = log_prob.permute(0, 2, 3, 1).reshape(-1, C)
        prob_flat     = prob.permute(0, 2, 3, 1).reshape(-1, C)
        targets_flat  = targets.reshape(-1)

        # ── Ignore-index mask (computed BEFORE clamping) ─────────────────
        valid_mask = targets_flat != self.ignore_index

        # ── Safe class indices: clamp to [0, C-1] ────────────────────────
        # This prevents index-out-of-bounds when mask values are 255 or
        # any other value outside [0, C-1].  Pixels outside [0, C-1] are
        # already excluded by valid_mask (or should be re-mapped upstream
        # in the Dataset).  The clamp here is a defensive safety guard.
        targets_safe = targets_flat.clamp(min=0, max=C - 1)

        n   = targets_safe.shape[0]
        idx = torch.arange(n, device=preds.device)

        log_pt        = log_prob_flat[idx, targets_safe]   # (N,)
        pt            = prob_flat[idx, targets_safe]        # (N,)
        alpha_per_pix = alpha_t[targets_safe]               # (N,)

        focal_weight = (1.0 - pt) ** self.gamma
        loss = -alpha_per_pix * focal_weight * log_pt      # (N,)

        # Apply ignore mask AFTER gathering so shapes stay consistent
        loss = loss[valid_mask]

        if self.reduction == "mean":
            return loss.mean() if loss.numel() > 0 else loss.sum()
        return loss.sum()


def focal_loss(
    preds:   torch.Tensor,
    targets: torch.Tensor,
    gamma:   float = 2.0,
    alpha:   Optional[Union[float, List[float]]] = None,
) -> torch.Tensor:
    """Functional wrapper for FocalLoss (for one-liner use in notebooks)."""
    return FocalLoss(gamma=gamma, alpha=alpha)(preds, targets)


# ---------------------------------------------------------------------------
# Soft Dice loss
# ---------------------------------------------------------------------------

def soft_dice_loss(
    preds:             torch.Tensor,
    targets:           torch.Tensor,
    num_classes:       int,
    smooth:            float = 1.0,
    ignore_background: bool  = True,
) -> torch.Tensor:
    """
    Soft Dice Loss — differentiable approximation of 1 − Dice coefficient.

    Why "soft"?
    -----------
    The standard Dice coefficient uses hard binary predictions, which have
    zero gradient almost everywhere (they are step functions).  By using
    the model's continuous softmax probabilities instead of hard labels,
    we create a smooth, differentiable loss surface that back-propagation
    can traverse.

    Parameters
    ----------
    preds             : (B, C, H, W) raw logits.
    targets           : (B, H, W) integer labels in [0, C).
    num_classes       : C.
    smooth            : Laplace smoothing constant (prevents division by zero).
    ignore_background : If True, class 0 is excluded from the average.
    """
    probs = F.softmax(preds, dim=1)              # (B, C, H, W)

    # Clamp targets defensively before one-hot encoding
    targets_safe = targets.clamp(min=0, max=num_classes - 1)

    # One-hot encode: (B, H, W) → (B, C, H, W)
    one_hot = F.one_hot(targets_safe.long(), num_classes)  # (B, H, W, C)
    one_hot = one_hot.permute(0, 3, 1, 2).float()          # (B, C, H, W)

    start_c = 1 if ignore_background else 0
    dice_losses = []

    for c in range(start_c, num_classes):
        p = probs[:, c]     # (B, H, W)
        g = one_hot[:, c]   # (B, H, W)

        intersection = (p * g).sum(dim=(1, 2))
        cardinality  = p.sum(dim=(1, 2)) + g.sum(dim=(1, 2))

        dice_per_sample = (2.0 * intersection + smooth) / (cardinality + smooth)
        dice_losses.append((1.0 - dice_per_sample).mean())

    if not dice_losses:
        return torch.tensor(0.0, device=preds.device, requires_grad=True)

    return torch.stack(dice_losses).mean()


# ---------------------------------------------------------------------------
# Combined loss (recommended default)
# ---------------------------------------------------------------------------

class CombinedLoss(nn.Module):
    """
    Weighted sum of Focal Loss and Soft Dice Loss.

    ``total_loss = focal_weight × FL + dice_weight × SoftDice``

    Parameters
    ----------
    num_classes  : number of segmentation classes.
    focal_weight : contribution of focal loss (default 0.5).
    dice_weight  : contribution of soft dice loss (default 0.5).
    focal_gamma  : γ for focal loss (default 2.0).
    focal_alpha  : α for focal loss (default None → uniform).
    """

    def __init__(
        self,
        num_classes:  int   = 2,
        focal_weight: float = 0.5,
        dice_weight:  float = 0.5,
        focal_gamma:  float = 2.0,
        focal_alpha:  Optional[Union[float, List[float]]] = None,
    ):
        super().__init__()
        self.num_classes  = num_classes
        self.focal_weight = focal_weight
        self.dice_weight  = dice_weight
        self.focal        = FocalLoss(gamma=focal_gamma, alpha=focal_alpha)

    def forward(
        self,
        preds:   torch.Tensor,
        targets: torch.Tensor,
    ) -> torch.Tensor:
        fl  = self.focal(preds, targets)
        sdl = soft_dice_loss(preds, targets, self.num_classes)
        return self.focal_weight * fl + self.dice_weight * sdl
