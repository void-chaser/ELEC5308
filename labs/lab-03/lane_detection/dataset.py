"""
lane_detection/dataset.py
--------------------------
Dataset utilities for loading TuSimple-style lane segmentation data
from a preprocessed CSV file.

CSV format
----------
image_path  – relative path to the input JPG image
mask_path   – relative path to the binary / multi-class PNG mask

Both paths are relative to ``data_dir``.

Mask pixel-value convention
----------------------------
TuSimple processed masks are commonly stored as binary PNGs with values
{0, 255} (black = background, white = lane).  This module automatically
detects and remaps such masks to proper class indices {0, 1} so that
they can be used directly as targets in PyTorch's cross-entropy loss.

If your masks already contain integer class indices (e.g. 0, 1, 2 …)
the remapping is skipped automatically.

Classes
-------
LaneDataset          – torch.utils.data.Dataset subclass.
make_dataloaders     – factory that returns (train, val, test) DataLoaders.

University of Sydney – ELEC5308 Intelligent Information Engineering Practice
"""

import os
import random
from typing import Optional, Tuple

import numpy as np
import pandas as pd
from PIL import Image

import torch
from torch.utils.data import Dataset, DataLoader
import torchvision.transforms as T
import torchvision.transforms.functional as TF


# ---------------------------------------------------------------------------
# Core Dataset
# ---------------------------------------------------------------------------

class LaneDataset(Dataset):
    """
    PyTorch Dataset for lane / road semantic segmentation.

    Parameters
    ----------
    csv_path   : str
        Full path to dataset.csv.
    data_dir   : str
        Root directory; image_path and mask_path are resolved relative to this.
    image_size : tuple[int, int]
        (H, W) to which every image and mask is resized.
    augment    : bool
        If True, random horizontal flipping and colour jitter are applied.
        Always set to False for validation and test splits.

    Notes
    -----
    Images are normalised with ImageNet mean and std so that a pretrained
    ResNet-18 encoder receives the distribution it was trained on.
    Masks are NOT normalised — they remain integer class labels (0, 1, …).
    """

    # ImageNet statistics used by the pretrained ResNet-18 backbone
    IMG_MEAN = [0.485, 0.456, 0.406]
    IMG_STD  = [0.229, 0.224, 0.225]

    def __init__(
        self,
        csv_path: str,
        data_dir: str,
        image_size: Tuple[int, int] = (360, 640),
        augment: bool = False,
    ):
        self.df         = pd.read_csv(csv_path)
        self.data_dir   = data_dir
        self.image_size = image_size   # (H, W)
        self.augment    = augment

        self._img_transform = T.Compose([
            T.Resize(image_size),
            T.ToTensor(),
            T.Normalize(mean=self.IMG_MEAN, std=self.IMG_STD),
        ])
        self._mask_resize = T.Resize(
            image_size, interpolation=T.InterpolationMode.NEAREST
        )
        self._colour_jitter = T.ColorJitter(
            brightness=0.3, contrast=0.3, saturation=0.2, hue=0.05
        )

    # ------------------------------------------------------------------
    # Required Dataset interface
    # ------------------------------------------------------------------

    def __len__(self) -> int:
        return len(self.df)

    def __getitem__(self, idx: int):
        row = self.df.iloc[idx]
        img_path = os.path.join(self.data_dir, row["image_path"])
        msk_path = os.path.join(self.data_dir, row["mask_path"])

        image = Image.open(img_path).convert("RGB")
        mask  = Image.open(msk_path)           # keep palette / L mode

        # ── Augmentation (applied identically to image + mask) ──────────
        if self.augment:
            if random.random() > 0.5:
                image = TF.hflip(image)
                mask  = TF.hflip(mask)
            image = self._colour_jitter(image)

        image_tensor = self._img_transform(image)                 # (3, H, W)

        mask_np = np.array(self._mask_resize(mask), dtype=np.int64)

        # ── Remap binary {0, 255} masks → class indices {0, 1} ──────────
        # TuSimple processed masks are often stored as white-on-black PNGs
        # where 255 = lane, 0 = background.  PyTorch loss functions require
        # contiguous integer indices starting at 0, so we remap here.
        # If the mask already holds small integer labels (0, 1, 2 …) the
        # max will be ≤ the number of classes and no remapping is needed.
        mask_np = _normalise_mask(mask_np)

        mask_tensor = torch.from_numpy(mask_np)                   # (H, W)

        return image_tensor, mask_tensor

    # ------------------------------------------------------------------
    # Convenience properties
    # ------------------------------------------------------------------

    @property
    def num_classes(self) -> int:
        """Number of unique class labels found in the CSV's mask files."""
        sample_masks = self.df["mask_path"].head(50)
        classes = set()
        for rel_path in sample_masks:
            arr = np.array(Image.open(os.path.join(self.data_dir, rel_path)))
            classes.update(np.unique(arr).tolist())
        return len(classes)

    # ------------------------------------------------------------------
    # Factory: random train / val / test split
    # ------------------------------------------------------------------

    @classmethod
    def split(
        cls,
        csv_path: str,
        data_dir: str,
        val_fraction:  float = 0.15,
        test_fraction: float = 0.15,
        seed: int = 42,
        **kwargs,
    ):
        """
        Split a single CSV into train / val / test ``LaneDataset`` objects.

        Parameters
        ----------
        csv_path      : path to dataset.csv
        data_dir      : root directory for image and mask files
        val_fraction  : fraction of data for validation
        test_fraction : fraction of data for testing
        seed          : random seed for reproducibility
        **kwargs      : forwarded to ``LaneDataset.__init__``
                        (e.g. image_size)

        Returns
        -------
        train_ds, val_ds, test_ds : LaneDataset
        """
        df = pd.read_csv(csv_path)
        df = df.sample(frac=1, random_state=seed).reset_index(drop=True)

        n      = len(df)
        n_test = int(n * test_fraction)
        n_val  = int(n * val_fraction)

        test_df  = df.iloc[:n_test]
        val_df   = df.iloc[n_test : n_test + n_val]
        train_df = df.iloc[n_test + n_val :]

        image_size = kwargs.pop("image_size", (360, 640))

        def _build(sub_df: pd.DataFrame, augment: bool) -> "LaneDataset":
            ds            = cls.__new__(cls)
            ds.df         = sub_df.reset_index(drop=True)
            ds.data_dir   = data_dir
            ds.image_size = image_size
            ds.augment    = augment
            ds._img_transform = T.Compose([
                T.Resize(image_size),
                T.ToTensor(),
                T.Normalize(mean=cls.IMG_MEAN, std=cls.IMG_STD),
            ])
            ds._mask_resize = T.Resize(
                image_size, interpolation=T.InterpolationMode.NEAREST
            )
            ds._colour_jitter = T.ColorJitter(
                brightness=0.3, contrast=0.3, saturation=0.2, hue=0.05
            )
            return ds

        train_ds = _build(train_df, augment=True)
        val_ds   = _build(val_df,   augment=False)
        test_ds  = _build(test_df,  augment=False)

        print(
            f"Dataset split — "
            f"train: {len(train_ds)}, "
            f"val: {len(val_ds)}, "
            f"test: {len(test_ds)}"
        )
        return train_ds, val_ds, test_ds


# ---------------------------------------------------------------------------
# Mask normalisation helper
# ---------------------------------------------------------------------------

def _normalise_mask(mask_np: np.ndarray) -> np.ndarray:
    """
    Remap mask pixel values to contiguous integer class indices.

    Handles the three most common TuSimple mask formats:

    Case 1 — Binary {0, 255}
        White-on-black PNG.  255 → 1, 0 → 0.
        Detection: max value == 255 and only two unique values.

    Case 2 — Binary {0, 128} or other scaled binary
        Some pipelines use 128 as the foreground value.
        Any non-zero pixel → 1.

    Case 3 — Already class indices {0, 1, 2, …}
        max ≤ a reasonable class count threshold (< 20).
        No remapping needed.

    Parameters
    ----------
    mask_np : np.ndarray  (H, W)  any integer dtype.

    Returns
    -------
    mask_np : np.ndarray  (H, W)  int64  with values in {0, 1, 2, …}.
    """
    unique_vals = np.unique(mask_np)
    max_val     = int(unique_vals.max()) if len(unique_vals) > 0 else 0

    if max_val <= 20:
        # Already looks like class indices — return as-is
        return mask_np.astype(np.int64)

    # Values > 20 almost certainly mean the mask is a uint8 intensity image.
    # Map: 0 → background (0), any non-zero → foreground (1).
    return (mask_np > 0).astype(np.int64)


# ---------------------------------------------------------------------------
# DataLoader factory
# ---------------------------------------------------------------------------

def make_dataloaders(
    train_ds: LaneDataset,
    val_ds:   LaneDataset,
    test_ds:  LaneDataset,
    batch_size:  int = 8,
    num_workers: int = 2,
) -> Tuple[DataLoader, DataLoader, DataLoader]:
    """
    Wrap three ``LaneDataset`` objects in ``DataLoader`` objects.

    Parameters
    ----------
    batch_size  : mini-batch size.
    num_workers : number of parallel data-loading workers.
                  Set to 0 if running on Windows or inside a notebook
                  to avoid multiprocessing issues.

    Returns
    -------
    train_dl, val_dl, test_dl
    """
    _kw = dict(num_workers=num_workers, pin_memory=True)

    train_dl = DataLoader(train_ds, batch_size=batch_size,
                          shuffle=True,  **_kw)
    val_dl   = DataLoader(val_ds,   batch_size=batch_size,
                          shuffle=False, **_kw)
    test_dl  = DataLoader(test_ds,  batch_size=batch_size,
                          shuffle=False, **_kw)

    return train_dl, val_dl, test_dl
