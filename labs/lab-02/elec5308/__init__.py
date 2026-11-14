"""
ELEC5308 – Intelligent Information Engineering Practice
Lab 2: Traffic Sign Classification & Experiment Management

Python package providing building blocks, dataset utilities, and training
helpers for the GTSRB traffic-sign classification task.

University of Sydney | School of Electrical and Computer Engineering
"""

__version__ = "0.2.0"
__author__ = "ELEC5308 Teaching Team"

from elec5308.datasets import (
    GTSRBDataset,
    load_gtsrb,
    GTSRB_CLASSES,
    NUM_CLASSES,
    get_class_name,
)
from elec5308.models import (
    ConvBlock,
    ResidualBlock,
    SimpleCNN,
    get_pretrained_resnet,
    count_parameters,
)
from elec5308.metrics import (
    compute_metrics,
    plot_confusion_matrix,
    classification_report_df,
)
from elec5308.trainer import Trainer
from elec5308.visualisation import (
    show_sample_images,
    plot_class_distribution,
    plot_training_history,
)

__all__ = [
    # datasets
    "GTSRBDataset", "load_gtsrb", "GTSRB_CLASSES", "NUM_CLASSES", "get_class_name",
    # models
    "ConvBlock", "ResidualBlock", "SimpleCNN", "get_pretrained_resnet", "count_parameters",
    # metrics
    "compute_metrics", "plot_confusion_matrix", "classification_report_df",
    # trainer
    "Trainer",
    # visualisation
    "show_sample_images", "plot_class_distribution", "plot_training_history",
]
