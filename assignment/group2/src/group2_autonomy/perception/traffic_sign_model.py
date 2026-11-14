"""Lightweight CNN and inference wrapper for GTSRB traffic-sign recognition."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
import torch
from torch import nn

from group2_autonomy.perception.traffic_sign import TrafficSignPrediction


class TrafficSignCNN(nn.Module):
    """Small CNN for 48x48 RGB traffic-sign images."""

    def __init__(self, num_classes: int = 43) -> None:
        super().__init__()

        if num_classes <= 0:
            raise ValueError("num_classes must be positive")

        self.features = nn.Sequential(
            nn.Conv2d(3, 32, kernel_size=3, padding=1),
            nn.ReLU(),
            nn.MaxPool2d(kernel_size=2),
            nn.Conv2d(32, 64, kernel_size=3, padding=1),
            nn.ReLU(),
            nn.MaxPool2d(kernel_size=2),
            nn.Conv2d(64, 128, kernel_size=3, padding=1),
            nn.ReLU(),
            nn.MaxPool2d(kernel_size=2),
        )

        self.classifier = nn.Sequential(
            nn.Flatten(),
            nn.Linear(128 * 6 * 6, 128),
            nn.ReLU(),
            nn.Dropout(p=0.3),
            nn.Linear(128, num_classes),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        """Return class logits for a batch of images."""

        x = self.features(x)
        return self.classifier(x)


_GTSRB_TO_PROJECT_LABEL: dict[int, str] = {
    1: "speed_limit_30",
    2: "speed_limit_50",
    3: "speed_limit_60",
    5: "speed_limit_80",
    14: "stop",
    17: "no_entry",
    35: "mandatory_straight",
    38: "mandatory_keep_right",
    39: "mandatory_keep_left",
}


class GTSRBTrafficSignClassifier:
    """Classify cropped traffic signs using a trained GTSRB CNN."""

    def __init__(
        self,
        weights_path: str | Path,
        *,
        device: str | torch.device | None = None,
    ) -> None:
        if device is None:
            self.device = torch.device(
                "cuda" if torch.cuda.is_available() else "cpu"
            )
        else:
            self.device = torch.device(device)

        #: The file the weights were loaded from. Evidence records use it to prove
        #: which classifier produced a recognised speed limit.
        self.weights_path = str(weights_path)

        self.model = TrafficSignCNN(num_classes=43).to(self.device)

        state_dict = torch.load(
            weights_path,
            map_location=self.device,
            weights_only=True,
        )

        self.model.load_state_dict(state_dict)
        self.model.eval()

    def predict(self, image: np.ndarray) -> TrafficSignPrediction:
        """Return the project label and confidence for one RGB sign crop."""

        image_arr = np.asarray(image)

        if (
            image_arr.ndim != 3
            or image_arr.shape[2] != 3
            or image_arr.dtype != np.uint8
        ):
            raise ValueError(
                "image must be an RGB uint8 array with shape (H, W, 3)"
            )

        resized = cv2.resize(
            image_arr,
            (48, 48),
            interpolation=cv2.INTER_AREA,
        )

        tensor = torch.from_numpy(resized.copy())
        tensor = tensor.permute(2, 0, 1).to(dtype=torch.float32) / 255.0

        tensor = (tensor - 0.5) / 0.5

        tensor = tensor.unsqueeze(0).to(self.device)

        with torch.no_grad():
            logits = self.model(tensor)
            probabilities = torch.softmax(logits, dim=1)

        top_probabilities, top_classes = probabilities.topk(2, dim=1)

        class_id = int(top_classes[0, 0].item())
        confidence = float(top_probabilities[0, 0].item())
        runner_up_id = int(top_classes[0, 1].item())
        runner_up_confidence = float(top_probabilities[0, 1].item())

        label = _GTSRB_TO_PROJECT_LABEL.get(
            class_id,
            "unknown",
        )
        runner_up_label = _GTSRB_TO_PROJECT_LABEL.get(
            runner_up_id,
            "unknown",
        )

        return TrafficSignPrediction(
            label=label,
            confidence=confidence,
            runner_up_label=runner_up_label,
            runner_up_confidence=runner_up_confidence,
        )