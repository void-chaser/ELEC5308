"""
lane_detection
==============
Python library for ELEC5308 – Week 3: Lane and Road Detection.

Modules
-------
dataset    – TuSimple CSV dataset loader (PyTorch Dataset / DataLoader).
classical  – Classical pipeline: HSV → Canny → ROI → Hough → IPM/BEV.
models     – U-Net with ResNet-18 encoder and lightweight SimpleUNet.
losses     – CE, Weighted CE, Focal Loss, Soft Dice, Combined loss.
metrics    – Pixel accuracy, IoU, Dice, mIoU.
train      – Training loop, Trainer class with checkpointing.
visualise  – Pipeline visualisation, sample grids, prediction overlays.

University of Sydney – ELEC5308 Intelligent Information Engineering Practice
Dr Ali Shakiba
"""

from .dataset import LaneDataset, make_dataloaders
from .classical import (
    ClassicalConfig,
    hsv_threshold,
    canny_edges,
    make_roi_mask,
    apply_roi,
    hough_lines,
    separate_lanes,
    fit_lane_line,
    draw_lanes,
    compute_ipm_matrix,
    apply_ipm,
    apply_ipm_to_mask,
    run_classical_pipeline,
)
from .models import UNet, SimpleUNet, DoubleConv, DecoderBlock
from .losses import (
    cross_entropy_loss,
    weighted_cross_entropy_loss,
    FocalLoss,
    focal_loss,
    soft_dice_loss,
    CombinedLoss,
)
from .metrics import (
    pixel_accuracy,
    iou_per_class,
    mean_iou,
    dice_per_class,
    mean_dice,
    segmentation_report,
)
from .train import train_one_epoch, evaluate, Trainer
from .visualise import (
    overlay_mask,
    show_pipeline_steps,
    show_sample_grid,
    show_predictions,
    plot_training_history,
)

__all__ = [
    # dataset
    "LaneDataset", "make_dataloaders",
    # classical
    "ClassicalConfig", "hsv_threshold", "canny_edges", "make_roi_mask",
    "apply_roi", "hough_lines", "separate_lanes", "fit_lane_line",
    "draw_lanes", "compute_ipm_matrix", "apply_ipm", "apply_ipm_to_mask",
    "run_classical_pipeline",
    # models
    "UNet", "SimpleUNet", "DoubleConv", "DecoderBlock",
    # losses
    "cross_entropy_loss", "weighted_cross_entropy_loss",
    "FocalLoss", "focal_loss", "soft_dice_loss", "CombinedLoss",
    # metrics
    "pixel_accuracy", "iou_per_class", "mean_iou",
    "dice_per_class", "mean_dice", "segmentation_report",
    # train
    "train_one_epoch", "evaluate", "Trainer",
    # visualise
    "overlay_mask", "show_pipeline_steps", "show_sample_grid",
    "show_predictions", "plot_training_history",
]
