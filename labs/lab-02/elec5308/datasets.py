"""
datasets.py – GTSRB dataset utilities for ELEC5308 Lab 2.

The German Traffic Sign Recognition Benchmark (GTSRB) contains 51,839
real-world images across 43 traffic-sign classes, making it an ideal
benchmark for autonomous driving perception pipelines.

Reference: Stallkamp et al., "The German Traffic Sign Recognition
Benchmark: A Multi-class Classification Competition", IJCNN 2011.
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Tuple, Optional

import numpy as np
import torch
from torch.utils.data import DataLoader, random_split
from torchvision import datasets, transforms

# ---------------------------------------------------------------------------
# Class registry – 43 GTSRB classes
# ---------------------------------------------------------------------------

GTSRB_CLASSES: dict[int, str] = {
    0:  "Speed limit (20 km/h)",
    1:  "Speed limit (30 km/h)",
    2:  "Speed limit (50 km/h)",
    3:  "Speed limit (60 km/h)",
    4:  "Speed limit (70 km/h)",
    5:  "Speed limit (80 km/h)",
    6:  "End of speed limit (80 km/h)",
    7:  "Speed limit (100 km/h)",
    8:  "Speed limit (120 km/h)",
    9:  "No passing",
    10: "No passing (>3.5t vehicles)",
    11: "Right-of-way at next intersection",
    12: "Priority road",
    13: "Yield",
    14: "Stop",
    15: "No vehicles",
    16: "Vehicles over 3.5 metric tons prohibited",
    17: "No entry",
    18: "General caution",
    19: "Dangerous curve (left)",
    20: "Dangerous curve (right)",
    21: "Double curve",
    22: "Bumpy road",
    23: "Slippery road",
    24: "Road narrows on the right",
    25: "Road work",
    26: "Traffic signals",
    27: "Pedestrians",
    28: "Children crossing",
    29: "Bicycles crossing",
    30: "Beware of ice/snow",
    31: "Wild animals crossing",
    32: "End of all speed and passing limits",
    33: "Turn right ahead",
    34: "Turn left ahead",
    35: "Ahead only",
    36: "Go straight or right",
    37: "Go straight or left",
    38: "Keep right",
    39: "Keep left",
    40: "Roundabout mandatory",
    41: "End of no passing",
    42: "End of no passing (>3.5t vehicles)",
}

NUM_CLASSES: int = 43  # Number of GTSRB traffic-sign classes

# ImageNet mean/std — used when fine-tuning pretrained models
IMAGENET_MEAN = (0.485, 0.456, 0.406)
IMAGENET_STD  = (0.229, 0.224, 0.225)

# GTSRB per-channel statistics (precomputed on the training split)
GTSRB_MEAN = (0.3403, 0.3121, 0.3214)
GTSRB_STD  = (0.2724, 0.2608, 0.2669)


def get_class_name(class_id: int) -> str:
    """Return the human-readable name for a GTSRB class id."""
    return GTSRB_CLASSES.get(class_id, f"Unknown class {class_id}")


# ---------------------------------------------------------------------------
# Dataset wrapper
# ---------------------------------------------------------------------------

class GTSRBDataset:
    """
    Convenience wrapper around torchvision's built-in GTSRB dataset.

    Downloads the dataset on first use and caches it in *root*.  Provides
    labelled :class:`~torch.utils.data.Dataset` objects ready for use with
    :class:`~torch.utils.data.DataLoader`.

    Parameters
    ----------
    root : str | Path
        Directory where the dataset is stored/downloaded.
    image_size : int
        All images are resized to (image_size × image_size) pixels.
    use_imagenet_stats : bool
        If True, normalise with ImageNet mean/std (useful for fine-tuning
        pretrained models).  Otherwise use GTSRB-specific statistics.
    """

    def __init__(
        self,
        root: str | Path = "./data",
        image_size: int = 32,
        use_imagenet_stats: bool = False,
    ) -> None:
        self.root = Path(root)
        self.image_size = image_size
        self.mean = IMAGENET_MEAN if use_imagenet_stats else GTSRB_MEAN
        self.std  = IMAGENET_STD  if use_imagenet_stats else GTSRB_STD

        # Minimal transform to obtain raw PIL images for exploration
        self._base_transform = transforms.Compose([
            transforms.Resize((image_size, image_size)),
            transforms.ToTensor(),
        ])

        print(f"📦 Loading GTSRB dataset (image_size={image_size}×{image_size}) …")
        self._train_raw = datasets.GTSRB(
            root=str(self.root), split="train", download=True,
            transform=self._base_transform,
        )
        self._test_raw = datasets.GTSRB(
            root=str(self.root), split="test", download=True,
            transform=self._base_transform,
        )
        print(
            f"✅ GTSRB loaded — "
            f"train: {len(self._train_raw):,} images | "
            f"test: {len(self._test_raw):,} images | "
            f"classes: {NUM_CLASSES}"
        )

    # ------------------------------------------------------------------
    # Public helpers
    # ------------------------------------------------------------------

    @property
    def train_raw(self):
        """Training split with base (no-augmentation) transform."""
        return self._train_raw

    @property
    def test_raw(self):
        """Test split with base transform."""
        return self._test_raw

    def get_class_labels(self, split: str = "train") -> np.ndarray:
        """Return an array of integer class labels for the requested split."""
        dataset = self._train_raw if split == "train" else self._test_raw
        return np.array([label for _, label in dataset])

    def class_counts(self, split: str = "train") -> dict[int, int]:
        """Return per-class sample counts for the requested split."""
        labels = self.get_class_labels(split)
        return {c: int((labels == c).sum()) for c in range(NUM_CLASSES)}


# ---------------------------------------------------------------------------
# DataLoader factory
# ---------------------------------------------------------------------------

def load_gtsrb(
    root: str | Path = "./data",
    image_size: int = 32,
    batch_size: int = 64,
    val_fraction: float = 0.15,
    train_transform: Optional[transforms.Compose] = None,
    eval_transform: Optional[transforms.Compose] = None,
    num_workers: int = 2,
    seed: int = 42,
    use_imagenet_stats: bool = False,
) -> Tuple[DataLoader, DataLoader, DataLoader]:
    """
    Create train / validation / test :class:`~torch.utils.data.DataLoader`
    objects for the GTSRB dataset.

    The *official* GTSRB test set is kept separate.  A validation split is
    carved out of the training data (stratification is not applied here;
    for more rigorous splits use k-fold cross-validation).

    Parameters
    ----------
    root : str | Path
        Directory where the dataset is cached.
    image_size : int
        Spatial resolution for all images.
    batch_size : int
        Mini-batch size for all loaders.
    val_fraction : float
        Fraction of training images held out for validation.
    train_transform : torchvision.transforms.Compose, optional
        Custom transform applied to training images.  If *None* a default
        (resize + normalise) transform is applied.
    eval_transform : torchvision.transforms.Compose, optional
        Custom transform for validation and test images.
    num_workers : int
        Number of CPU workers for data loading.
    seed : int
        Random seed for the train/val split.
    use_imagenet_stats : bool
        Use ImageNet normalisation statistics (recommended for pretrained
        models).

    Returns
    -------
    train_loader, val_loader, test_loader : tuple of DataLoader
    """
    mean = IMAGENET_MEAN if use_imagenet_stats else GTSRB_MEAN
    std  = IMAGENET_STD  if use_imagenet_stats else GTSRB_STD

    _default_eval = transforms.Compose([
        transforms.Resize((image_size, image_size)),
        transforms.ToTensor(),
        transforms.Normalize(mean, std),
    ])
    _default_train = transforms.Compose([
        transforms.Resize((image_size, image_size)),
        transforms.ToTensor(),
        transforms.Normalize(mean, std),
    ])

    if train_transform is None:
        train_transform = _default_train
    if eval_transform is None:
        eval_transform = _default_eval

    # Download / load raw splits
    full_train = datasets.GTSRB(
        root=str(root), split="train", download=True,
        transform=train_transform,
    )
    test_dataset = datasets.GTSRB(
        root=str(root), split="test", download=True,
        transform=eval_transform,
    )

    # Train / validation split
    n_val   = int(len(full_train) * val_fraction)
    n_train = len(full_train) - n_val
    generator = torch.Generator().manual_seed(seed)
    train_dataset, val_dataset = random_split(
        full_train, [n_train, n_val], generator=generator
    )

    # Apply eval transform to validation (no augmentation)
    # We override the dataset's transform via a thin wrapper
    class _EvalSubset(torch.utils.data.Dataset):
        def __init__(self, subset, transform):
            self.subset    = subset
            self.transform = transform
        def __len__(self):
            return len(self.subset)
        def __getitem__(self, idx):
            img, label = self.subset.dataset._train_raw[self.subset.indices[idx]] \
                if hasattr(self.subset.dataset, "_train_raw") \
                else self.subset[idx]
            return img, label

    # Simpler approach: reuse the dataset with val transforms
    val_dataset_eval = datasets.GTSRB(
        root=str(root), split="train", download=False,
        transform=eval_transform,
    )
    _, val_dataset_eval = random_split(
        val_dataset_eval, [n_train, n_val], generator=torch.Generator().manual_seed(seed)
    )

    loader_kwargs = dict(batch_size=batch_size, num_workers=num_workers, pin_memory=True)

    train_loader = DataLoader(train_dataset, shuffle=True,  **loader_kwargs)
    val_loader   = DataLoader(val_dataset_eval, shuffle=False, **loader_kwargs)
    test_loader  = DataLoader(test_dataset,  shuffle=False, **loader_kwargs)

    print(
        f"✅ DataLoaders ready — "
        f"train: {len(train_dataset):,} | "
        f"val: {len(val_dataset_eval):,} | "
        f"test: {len(test_dataset):,} samples"
    )
    return train_loader, val_loader, test_loader
