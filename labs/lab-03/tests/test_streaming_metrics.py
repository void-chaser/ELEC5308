from __future__ import annotations

import importlib.util
from pathlib import Path

import torch


ROOT = Path(__file__).resolve().parents[1]


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


new = _load_module(
    "new_metrics", ROOT / "lane_detection" / "metrics.py"
)


def _legacy_metrics(
    preds: torch.Tensor,
    targets: torch.Tensor,
    num_classes: int,
    *,
    ignore_background: bool = False,
) -> dict:
    """Reference implementation matching the original epoch-wide metrics."""
    labels = preds.argmax(dim=1) if preds.dim() == 4 else preds
    labels = labels.reshape(-1)
    targets = targets.reshape(-1)
    valid = targets != -1
    labels = labels[valid]
    targets = targets[valid]

    iou = torch.full((num_classes,), float("nan"))
    dice = torch.full((num_classes,), float("nan"))
    for class_id in range(num_classes):
        tp = ((labels == class_id) & (targets == class_id)).sum().float()
        fp = ((labels == class_id) & (targets != class_id)).sum().float()
        fn = ((labels != class_id) & (targets == class_id)).sum().float()
        iou_denom = tp + fp + fn
        dice_denom = 2 * tp + fp + fn
        if iou_denom > 0:
            iou[class_id] = tp / iou_denom
        if dice_denom > 0:
            dice[class_id] = 2 * tp / dice_denom

    start = 1 if ignore_background else 0
    valid_iou = iou[start:][~torch.isnan(iou[start:])]
    valid_dice = dice[start:][~torch.isnan(dice[start:])]
    pixel_accuracy = (
        (labels == targets).sum().float() / valid.sum().float()
        if valid.sum() > 0
        else torch.tensor(0.0)
    )

    return {
        "pixel_accuracy": pixel_accuracy.item(),
        "mean_iou": valid_iou.mean().item() if valid_iou.numel() else 0.0,
        "mean_dice": valid_dice.mean().item() if valid_dice.numel() else 0.0,
        "iou_per_class": iou,
        "dice_per_class": dice,
    }


def test_streaming_matches_epoch_wide_buffering() -> None:
    generator = torch.Generator().manual_seed(5308)
    num_classes = 3
    batch_sizes = [4, 3, 2]
    logits_batches = []
    target_batches = []

    for batch_size in batch_sizes:
        logits = torch.randn(
            batch_size, num_classes, 9, 13, generator=generator
        )
        targets = torch.randint(
            num_classes, (batch_size, 9, 13), generator=generator
        )
        targets[:, 0, 0] = -1
        logits_batches.append(logits)
        target_batches.append(targets)

    all_logits = torch.cat(logits_batches, dim=0)
    all_targets = torch.cat(target_batches, dim=0)

    confusion = torch.zeros(num_classes, num_classes, dtype=torch.int64)
    for logits, targets in zip(logits_batches, target_batches):
        confusion += new.batch_confusion_matrix(
            logits, targets, num_classes, ignore_index=-1
        )

    streamed = new.metrics_from_confusion_matrix(
        confusion, ignore_background=True
    )

    expected = _legacy_metrics(
        all_logits,
        all_targets,
        num_classes,
        ignore_background=True,
    )

    assert streamed["pixel_accuracy"] == expected["pixel_accuracy"]
    assert streamed["mean_iou"] == expected["mean_iou"]
    assert streamed["mean_dice"] == expected["mean_dice"]
    torch.testing.assert_close(
        streamed["iou_per_class"], expected["iou_per_class"], rtol=0, atol=0,
        equal_nan=True,
    )
    torch.testing.assert_close(
        streamed["dice_per_class"], expected["dice_per_class"], rtol=0, atol=0,
        equal_nan=True,
    )


def test_absent_class_keeps_original_nan_and_mean_semantics() -> None:
    targets = torch.zeros((2, 4, 5), dtype=torch.long)
    labels = torch.zeros_like(targets)
    num_classes = 3

    confusion = new.batch_confusion_matrix(labels, targets, num_classes)
    streamed = new.metrics_from_confusion_matrix(confusion)

    expected = _legacy_metrics(labels, targets, num_classes)

    torch.testing.assert_close(
        streamed["iou_per_class"], expected["iou_per_class"], rtol=0, atol=0,
        equal_nan=True,
    )
    torch.testing.assert_close(
        streamed["dice_per_class"], expected["dice_per_class"], rtol=0, atol=0,
        equal_nan=True,
    )
    assert streamed["mean_iou"] == expected["mean_iou"]
    assert streamed["mean_dice"] == expected["mean_dice"]


def test_cuda_accumulator_matches_cpu_reference_when_available() -> None:
    if not torch.cuda.is_available():
        return

    generator = torch.Generator().manual_seed(3080)
    logits = torch.randn(5, 2, 11, 17, generator=generator)
    targets = torch.randint(2, (5, 11, 17), generator=generator)
    expected = _legacy_metrics(
        logits, targets, num_classes=2, ignore_background=True
    )

    confusion = torch.zeros(2, 2, dtype=torch.int64, device="cuda")
    confusion += new.batch_confusion_matrix(
        logits.cuda(), targets.cuda(), num_classes=2
    )
    streamed = new.metrics_from_confusion_matrix(
        confusion.cpu(), ignore_background=True
    )

    assert streamed["pixel_accuracy"] == expected["pixel_accuracy"]
    assert streamed["mean_iou"] == expected["mean_iou"]
    assert streamed["mean_dice"] == expected["mean_dice"]
