"""Object-detection baseline using Faster R-CNN."""

from __future__ import annotations

import numpy as np
import torch
from torchvision.models.detection import (
    FasterRCNN_ResNet50_FPN_Weights,
    fasterrcnn_resnet50_fpn,
)
from torchvision.ops import nms

from group2_autonomy.core import Detection, ImageFrame

# COCO class IDs used by the pretrained Faster R-CNN model.
_COCO_CLASS_MAP = {
    1: "pedestrian",  # person
    3: "vehicle",     # car
    4: "vehicle",     # motorcycle
    6: "vehicle",     # bus
    8: "vehicle",     # truck
}


class FasterRCNNObjectDetector:
    """Detect vehicles and pedestrians in RGB camera frames."""

    def __init__(
        self,
        confidence_threshold: float = 0.5,
        nms_iou_threshold: float = 0.5,
        device: str | None = None,
    ) -> None:
        if not 0.0 <= confidence_threshold <= 1.0:
            raise ValueError("confidence_threshold must be between 0 and 1")

        if not 0.0 <= nms_iou_threshold <= 1.0:
            raise ValueError("nms_iou_threshold must be between 0 and 1")

        self.confidence_threshold = confidence_threshold
        self.nms_iou_threshold = nms_iou_threshold

        if device is None:
            device = "cuda" if torch.cuda.is_available() else "cpu"

        self.device = torch.device(device)

        weights = FasterRCNN_ResNet50_FPN_Weights.DEFAULT
        self.model = fasterrcnn_resnet50_fpn(weights=weights)
        self.model.to(self.device)
        self.model.eval()

    def detect(self, frame: ImageFrame) -> tuple[Detection, ...]:
        """Detect supported objects in one ImageFrame."""

        image_tensor = self._prepare_image(frame.image)

        with torch.inference_mode():
            prediction = self.model([image_tensor])[0]

        candidates: list[tuple[torch.Tensor, str, float]] = []

        for box, label, score in zip(
            prediction["boxes"],
            prediction["labels"],
            prediction["scores"],
            strict=True,
        ):
            confidence = float(score.item())

            if confidence < self.confidence_threshold:
                continue

            class_name = _COCO_CLASS_MAP.get(int(label.item()))

            if class_name is None:
                continue

            candidates.append((box, class_name, confidence))

        detections: list[Detection] = []

        for class_name in ("vehicle", "pedestrian"):
            class_candidates = [
                candidate
                for candidate in candidates
                if candidate[1] == class_name
            ]

            if not class_candidates:
                continue

            boxes = torch.stack(
                [candidate[0] for candidate in class_candidates]
            )

            scores = torch.tensor(
                [candidate[2] for candidate in class_candidates],
                device=boxes.device,
            )

            keep_indices = nms(
                boxes,
                scores,
                self.nms_iou_threshold,
            )

            for index in keep_indices.tolist():
                box, _, confidence = class_candidates[index]
                x_min, y_min, x_max, y_max = box.tolist()

                detections.append(
                    Detection(
                        bounding_box=(x_min, y_min, x_max, y_max),
                        class_name=class_name,
                        confidence=confidence,
                        tracking_id=None,
                        distance_m=None,
                    )
                )

        return tuple(detections)

    def _prepare_image(self, image: np.ndarray) -> torch.Tensor:
        """Convert an RGB uint8 NumPy image into a model input tensor."""

        if not image.flags.writeable:
            image = image.copy()

        tensor = torch.from_numpy(image).permute(2, 0, 1)
        tensor = tensor.to(dtype=torch.float32) / 255.0

        return tensor.to(self.device)