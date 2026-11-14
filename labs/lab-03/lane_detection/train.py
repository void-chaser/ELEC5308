"""
lane_detection/train.py
------------------------
Training and evaluation utilities for semantic segmentation.

Functions
---------
train_one_epoch   – run a single training epoch.
evaluate          – evaluate on a val / test DataLoader.

Classes
-------
Trainer           – high-level training loop with epoch logging,
                    best-checkpoint saving, and optional CometML tracking.

University of Sydney – ELEC5308 Intelligent Information Engineering Practice
"""

from __future__ import annotations

import os
import time
from typing import Dict, Optional

import torch
import torch.nn as nn
from torch.utils.data import DataLoader

from .metrics import batch_confusion_matrix, metrics_from_confusion_matrix


# ---------------------------------------------------------------------------
# Single training epoch
# ---------------------------------------------------------------------------

def train_one_epoch(
    model:     nn.Module,
    loader:    DataLoader,
    criterion: nn.Module,
    optimiser: torch.optim.Optimizer,
    device:    torch.device,
    num_classes: int,
    scaler=None,
) -> Dict[str, float]:
    """
    Run one complete training epoch.

    Parameters
    ----------
    model      : segmentation model (nn.Module).
    loader     : training DataLoader.
    criterion  : loss function (nn.Module).
    optimiser  : parameter optimiser.
    device     : target device.
    num_classes: number of segmentation classes.
    scaler     : torch.cuda.amp.GradScaler for AMP, or None.

    Returns
    -------
    dict with keys: loss, pixel_accuracy, mean_iou, mean_dice.
    """
    model.train()
    total_loss    = 0.0
    confusion = torch.zeros(
        (num_classes, num_classes), dtype=torch.int64, device=device
    )

    for images, masks in loader:
        images = images.to(device, non_blocking=True)
        masks  = masks.to(device, non_blocking=True)

        optimiser.zero_grad()

        if scaler is not None:
            with torch.cuda.amp.autocast():
                outputs = model(images)
                loss    = criterion(outputs, masks)
            scaler.scale(loss).backward()
            scaler.step(optimiser)
            scaler.update()
        else:
            outputs = model(images)
            loss    = criterion(outputs, masks)
            loss.backward()
            optimiser.step()

        total_loss += loss.item()
        confusion += batch_confusion_matrix(
            outputs.detach(), masks, num_classes
        )

    metrics = metrics_from_confusion_matrix(
        confusion.cpu(), ignore_background=True
    )

    return {
        "loss":           total_loss / len(loader),
        "pixel_accuracy": metrics["pixel_accuracy"],
        "mean_iou":       metrics["mean_iou"],
        "mean_dice":      metrics["mean_dice"],
    }


# ---------------------------------------------------------------------------
# Evaluation
# ---------------------------------------------------------------------------

@torch.no_grad()
def evaluate(
    model:       nn.Module,
    loader:      DataLoader,
    criterion:   nn.Module,
    device:      torch.device,
    num_classes: int,
) -> Dict[str, float]:
    """
    Evaluate the model on a validation or test DataLoader.

    Parameters
    ----------
    model      : segmentation model.
    loader     : DataLoader for val or test split.
    criterion  : same loss function used during training.
    device     : target device.
    num_classes: number of segmentation classes.

    Returns
    -------
    dict with keys: loss, pixel_accuracy, mean_iou, mean_dice.
    """
    model.eval()
    total_loss   = 0.0
    confusion = torch.zeros(
        (num_classes, num_classes), dtype=torch.int64, device=device
    )

    for images, masks in loader:
        images = images.to(device, non_blocking=True)
        masks  = masks.to(device, non_blocking=True)

        outputs    = model(images)
        loss       = criterion(outputs, masks)
        total_loss += loss.item()

        confusion += batch_confusion_matrix(outputs, masks, num_classes)

    metrics = metrics_from_confusion_matrix(
        confusion.cpu(), ignore_background=True
    )

    return {
        "loss":           total_loss / len(loader),
        "pixel_accuracy": metrics["pixel_accuracy"],
        "mean_iou":       metrics["mean_iou"],
        "mean_dice":      metrics["mean_dice"],
    }


# ---------------------------------------------------------------------------
# High-level Trainer
# ---------------------------------------------------------------------------

class Trainer:
    """
    High-level training loop with logging, checkpointing, and CometML support.

    Parameters
    ----------
    model          : nn.Module – segmentation model.
    train_loader   : DataLoader for the training split.
    val_loader     : DataLoader for the validation split.
    criterion      : nn.Module – loss function.
    optimiser      : torch.optim.Optimizer.
    device         : torch.device.
    num_classes    : int – number of segmentation classes.
    num_epochs     : int – total epochs to run (default 20).
    scheduler      : optional learning-rate scheduler.
    checkpoint_dir : directory where checkpoints are saved.
    experiment     : optional CometML Experiment object for metric logging.
    use_amp        : bool – enable automatic mixed precision (CUDA only).

    Usage
    -----
    trainer = Trainer(model, train_dl, val_dl, criterion, optimiser,
                      device, num_classes=2, num_epochs=25)
    history = trainer.run()
    """

    def __init__(
        self,
        model:          nn.Module,
        train_loader:   DataLoader,
        val_loader:     DataLoader,
        criterion:      nn.Module,
        optimiser:      torch.optim.Optimizer,
        device:         torch.device,
        num_classes:    int,
        num_epochs:     int = 20,
        scheduler=None,
        checkpoint_dir: str  = "checkpoints",
        experiment=None,
        use_amp:        bool = False,
    ):
        self.model          = model
        self.train_loader   = train_loader
        self.val_loader     = val_loader
        self.criterion      = criterion
        self.optimiser      = optimiser
        self.device         = device
        self.num_classes    = num_classes
        self.num_epochs     = num_epochs
        self.scheduler      = scheduler
        self.checkpoint_dir = checkpoint_dir
        self.experiment     = experiment

        os.makedirs(checkpoint_dir, exist_ok=True)

        self.use_amp  = use_amp and (device.type == "cuda")
        self.scaler   = torch.cuda.amp.GradScaler() if self.use_amp else None

        self.best_val_miou = -1.0
        self.history: Dict[str, list] = {
            "train_loss":  [], "val_loss":  [],
            "train_miou":  [], "val_miou":  [],
            "train_dice":  [], "val_dice":  [],
            "train_pa":    [], "val_pa":    [],
        }

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------

    def run(self) -> Dict[str, list]:
        """
        Execute the full training loop for ``num_epochs`` epochs.

        Returns
        -------
        history : dict of metric lists (one value per epoch).
        """
        print(f"Training on {self.device} for {self.num_epochs} epochs\n")
        print(f"{'Ep':>4} | {'Time':>5} | "
              f"{'Train Loss':>10} {'Train mIoU':>10} {'Train Dice':>10} | "
              f"{'Val Loss':>8} {'Val mIoU':>8} {'Val Dice':>8}")
        print("-" * 75)

        for epoch in range(1, self.num_epochs + 1):
            t0 = time.time()

            tr = train_one_epoch(
                self.model, self.train_loader, self.criterion,
                self.optimiser, self.device, self.num_classes, self.scaler
            )
            va = evaluate(
                self.model, self.val_loader, self.criterion,
                self.device, self.num_classes
            )

            # ── LR scheduler ─────────────────────────────────────────
            if self.scheduler is not None:
                if isinstance(
                    self.scheduler,
                    torch.optim.lr_scheduler.ReduceLROnPlateau
                ):
                    self.scheduler.step(va["mean_iou"])
                else:
                    self.scheduler.step()

            elapsed = time.time() - t0

            print(
                f"{epoch:4d} | {elapsed:4.0f}s | "
                f"{tr['loss']:10.4f} {tr['mean_iou']:10.4f} {tr['mean_dice']:10.4f} | "
                f"{va['loss']:8.4f} {va['mean_iou']:8.4f} {va['mean_dice']:8.4f}"
            )

            # ── History ──────────────────────────────────────────────
            self.history["train_loss"].append(tr["loss"])
            self.history["val_loss"].append(va["loss"])
            self.history["train_miou"].append(tr["mean_iou"])
            self.history["val_miou"].append(va["mean_iou"])
            self.history["train_dice"].append(tr["mean_dice"])
            self.history["val_dice"].append(va["mean_dice"])
            self.history["train_pa"].append(tr["pixel_accuracy"])
            self.history["val_pa"].append(va["pixel_accuracy"])

            # ── CometML logging ───────────────────────────────────────
            if self.experiment is not None:
                self.experiment.log_metrics(
                    {
                        "train_loss":  tr["loss"],
                        "train_miou":  tr["mean_iou"],
                        "train_dice":  tr["mean_dice"],
                        "train_pa":    tr["pixel_accuracy"],
                        "val_loss":    va["loss"],
                        "val_miou":    va["mean_iou"],
                        "val_dice":    va["mean_dice"],
                        "val_pa":      va["pixel_accuracy"],
                        "lr": self.optimiser.param_groups[0]["lr"],
                    },
                    step=epoch,
                )

            # ── Checkpoint (save best) ────────────────────────────────
            if va["mean_iou"] > self.best_val_miou:
                self.best_val_miou = va["mean_iou"]
                self._save_checkpoint(epoch, va)

        print("\nTraining complete.")
        print(f"Best val mIoU: {self.best_val_miou:.4f}")
        return self.history

    # ------------------------------------------------------------------
    # Checkpoint helpers
    # ------------------------------------------------------------------

    def _save_checkpoint(self, epoch: int, val_metrics: dict):
        path = os.path.join(self.checkpoint_dir, "best_model.pt")
        torch.save(
            {
                "epoch":                epoch,
                "model_state_dict":     self.model.state_dict(),
                "optimiser_state_dict": self.optimiser.state_dict(),
                "val_miou":             val_metrics["mean_iou"],
                "val_dice":             val_metrics["mean_dice"],
            },
            path,
        )
        print(f"  ✓ Checkpoint saved  (val mIoU = {self.best_val_miou:.4f})")
        if self.experiment is not None:
            self.experiment.log_model("best_model", path)

    def load_best(self):
        """Load the best checkpoint back into the model."""
        path = os.path.join(self.checkpoint_dir, "best_model.pt")
        ckpt = torch.load(path, map_location=self.device)
        self.model.load_state_dict(ckpt["model_state_dict"])
        print(
            f"Loaded best checkpoint from epoch {ckpt['epoch']} "
            f"(val mIoU = {ckpt['val_miou']:.4f})"
        )
        return ckpt
