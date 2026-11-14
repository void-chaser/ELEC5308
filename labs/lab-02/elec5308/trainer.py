"""
trainer.py – Training loop with CometML experiment tracking.

Provides a Trainer class that:
  1. Runs epoch-level train / evaluate loops.
  2. Logs metrics to a CometML experiment object (if provided).
  3. Saves the best model checkpoint based on validation accuracy.
  4. Returns a history dict for local plotting.
"""

from __future__ import annotations

import copy
import time
from pathlib import Path
from typing import Optional

import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import DataLoader
from tqdm.auto import tqdm


class Trainer:
    """
    A self-contained training engine with CometML integration.

    Parameters
    ----------
    model : nn.Module
        The network to train.
    optimiser : torch.optim.Optimizer
        Pre-configured optimiser (e.g. Adam, SGD).
    criterion : nn.Module
        Loss function (e.g. CrossEntropyLoss).
    device : torch.device | str
        'cuda', 'mps', or 'cpu'.
    experiment : comet_ml.Experiment, optional
        An active CometML experiment.  Pass ``None`` to run without tracking.
    checkpoint_dir : str | Path, optional
        Directory to save the best model weights.  Defaults to './checkpoints'.

    Example
    -------
    >>> import torch, torch.nn as nn
    >>> from elec5308 import SimpleCNN, Trainer
    >>> model = SimpleCNN(num_classes=43)
    >>> optimiser = torch.optim.Adam(model.parameters(), lr=1e-3)
    >>> criterion = nn.CrossEntropyLoss()
    >>> trainer = Trainer(model, optimiser, criterion, device='cpu')
    >>> history = trainer.fit(train_loader, val_loader, epochs=10)
    """

    def __init__(
        self,
        model: nn.Module,
        optimiser: torch.optim.Optimizer,
        criterion: nn.Module,
        device: str | torch.device = "cpu",
        experiment=None,        # comet_ml.Experiment (optional)
        checkpoint_dir: str | Path = "./checkpoints",
    ) -> None:
        self.model      = model.to(device)
        self.optimiser  = optimiser
        self.criterion  = criterion
        self.device     = torch.device(device)
        self.experiment = experiment
        self.checkpoint_dir = Path(checkpoint_dir)
        self.checkpoint_dir.mkdir(parents=True, exist_ok=True)

        self._best_val_acc = 0.0
        self._best_state   = None

    # ------------------------------------------------------------------
    # Single epoch – training
    # ------------------------------------------------------------------

    def train_epoch(self, loader: DataLoader) -> tuple[float, float]:
        """
        Run one epoch of gradient-descent training.

        Returns
        -------
        avg_loss : float
        accuracy : float  (fraction correct)
        """
        self.model.train()
        total_loss, correct, total = 0.0, 0, 0

        for images, labels in tqdm(loader, desc="  train", leave=False):
            images, labels = images.to(self.device), labels.to(self.device)

            self.optimiser.zero_grad()
            logits = self.model(images)
            loss   = self.criterion(logits, labels)
            loss.backward()
            self.optimiser.step()

            total_loss += loss.item() * images.size(0)
            preds       = logits.argmax(dim=1)
            correct    += (preds == labels).sum().item()
            total      += images.size(0)

        return total_loss / total, correct / total

    # ------------------------------------------------------------------
    # Single epoch – evaluation
    # ------------------------------------------------------------------

    @torch.no_grad()
    def evaluate(
        self, loader: DataLoader
    ) -> tuple[float, float, np.ndarray, np.ndarray]:
        """
        Evaluate the model on a DataLoader without gradient computation.

        Returns
        -------
        avg_loss : float
        accuracy : float
        all_preds : np.ndarray of int (N,)
        all_labels : np.ndarray of int (N,)
        """
        self.model.eval()
        total_loss, correct, total = 0.0, 0, 0
        all_preds, all_labels = [], []

        for images, labels in tqdm(loader, desc="  eval ", leave=False):
            images, labels = images.to(self.device), labels.to(self.device)
            logits = self.model(images)
            loss   = self.criterion(logits, labels)

            total_loss += loss.item() * images.size(0)
            preds       = logits.argmax(dim=1)
            correct    += (preds == labels).sum().item()
            total      += images.size(0)

            all_preds.append(preds.cpu().numpy())
            all_labels.append(labels.cpu().numpy())

        all_preds  = np.concatenate(all_preds)
        all_labels = np.concatenate(all_labels)
        return total_loss / total, correct / total, all_preds, all_labels

    # ------------------------------------------------------------------
    # Full training loop
    # ------------------------------------------------------------------

    def fit(
        self,
        train_loader: DataLoader,
        val_loader: DataLoader,
        epochs: int = 20,
        scheduler: Optional[object] = None,
        save_best: bool = True,
    ) -> dict:
        """
        Train for *epochs* full passes over *train_loader*, evaluating on
        *val_loader* after each epoch.

        Parameters
        ----------
        train_loader : DataLoader
        val_loader : DataLoader
        epochs : int
        scheduler : LR scheduler, optional
            Called after each epoch (e.g. StepLR, CosineAnnealingLR).
        save_best : bool
            If True, save the model weights that achieved the best
            validation accuracy.

        Returns
        -------
        history : dict with keys
            train_loss, train_acc, val_loss, val_acc
            (each is a list of length *epochs*)
        """
        history = {
            "train_loss": [], "train_acc": [],
            "val_loss":   [], "val_acc":   [],
        }

        if self.experiment:
            self.experiment.log_parameter("epochs", epochs)

        print(f"\n🚀  Starting training on {self.device} for {epochs} epochs\n")

        for epoch in range(1, epochs + 1):
            t0 = time.time()

            tr_loss, tr_acc = self.train_epoch(train_loader)
            va_loss, va_acc, _, _ = self.evaluate(val_loader)

            if scheduler is not None:
                scheduler.step()

            elapsed = time.time() - t0
            history["train_loss"].append(tr_loss)
            history["train_acc"].append(tr_acc)
            history["val_loss"].append(va_loss)
            history["val_acc"].append(va_acc)

            # --- CometML logging ---
            if self.experiment:
                self.experiment.log_metrics(
                    {
                        "train_loss": tr_loss,
                        "train_acc":  tr_acc,
                        "val_loss":   va_loss,
                        "val_acc":    va_acc,
                    },
                    step=epoch,
                )
                if scheduler is not None:
                    lr = scheduler.get_last_lr()[0]
                    self.experiment.log_metric("learning_rate", lr, step=epoch)

            # --- Checkpoint ---
            if save_best and va_acc > self._best_val_acc:
                self._best_val_acc = va_acc
                self._best_state   = copy.deepcopy(self.model.state_dict())
                ckpt_path = self.checkpoint_dir / "best_model.pt"
                torch.save(self._best_state, ckpt_path)

            print(
                f"Epoch {epoch:3d}/{epochs} | "
                f"train loss {tr_loss:.4f}  acc {tr_acc:.4f} | "
                f"val loss {va_loss:.4f}  acc {va_acc:.4f} | "
                f"{elapsed:.1f}s"
                + (" ✨ best" if save_best and va_acc == self._best_val_acc else "")
            )

        print(f"\n✅  Training complete.  Best val accuracy: {self._best_val_acc:.4f}")
        return history

    # ------------------------------------------------------------------
    # Restore best weights
    # ------------------------------------------------------------------

    def load_best(self) -> None:
        """Restore the model weights that achieved the best validation accuracy."""
        if self._best_state is not None:
            self.model.load_state_dict(self._best_state)
            print(f"✅  Loaded best model weights (val_acc={self._best_val_acc:.4f})")
        else:
            print("⚠️  No best state saved yet.")
