"""YOLO object-detection backend for Assignment 2."""

from __future__ import annotations

import numpy as np
from ultralytics import YOLO

from group2_autonomy.core import Detection, ImageFrame

# Map pretrained COCO class names into the common project labels.
_COCO_CLASS_MAP = {
    "person": "pedestrian",
    "car": "vehicle",
    "motorcycle": "vehicle",
    "bus": "vehicle",
    "truck": "vehicle",
    "traffic light": "traffic_light",
    "stop sign": "traffic_sign",
    "vehicle": "vehicle",
    "pedestrian": "pedestrian",
    "traffic_light": "traffic_light",
    "traffic sign": "traffic_sign",
    "traffic_sign": "traffic_sign",
}


class YOLOObjectDetector:
    """Detect supported road users and traffic lights with YOLO."""

    def __init__(
        self,
        model_name: str = "yolo26n.pt",
        confidence_threshold: float = 0.30,
        nms_iou_threshold: float = 0.5,
        image_size: int = 640,
        device: str | None = None,
        class_mapping: dict[str, str] | None = None,
    ) -> None:
        if not 0.0 <= confidence_threshold <= 1.0:
            raise ValueError(
                "confidence_threshold must be between 0 and 1"
            )

        if not 0.0 <= nms_iou_threshold <= 1.0:
            raise ValueError(
                "nms_iou_threshold must be between 0 and 1"
            )

        if image_size <= 0:
            raise ValueError("image_size must be positive")

        self.class_mapping = {**_COCO_CLASS_MAP, **(class_mapping or {})}
        self.confidence_threshold = confidence_threshold
        self.nms_iou_threshold = nms_iou_threshold
        self.image_size = image_size
        self.device = device

        self.model = YOLO(model_name)

    def detect(
        self,
        frame: ImageFrame,
    ) -> tuple[Detection, ...]:
        """Detect supported objects in one RGB ImageFrame."""

        image_bgr = self._prepare_image(frame.image)

        results = self.model.predict(
            source=image_bgr,
            conf=self.confidence_threshold,
            iou=self.nms_iou_threshold,
            imgsz=self.image_size,
            device=self.device,
            verbose=False,
        )

        if not results:
            return ()

        result = results[0]

        if result.boxes is None:
            return ()

        detections: list[Detection] = []

        for box, class_id, confidence in zip(
            result.boxes.xyxy,
            result.boxes.cls,
            result.boxes.conf,
            strict=True,
        ):
            coco_name = result.names[int(class_id.item())]
            class_name = self.class_mapping.get(coco_name)

            if class_name is None:
                continue

            x_min, y_min, x_max, y_max = box.tolist()

            detections.append(
                Detection(
                    bounding_box=(
                        float(x_min),
                        float(y_min),
                        float(x_max),
                        float(y_max),
                    ),
                    class_name=class_name,
                    confidence=float(confidence.item()),
                    tracking_id=None,
                    distance_m=None,
                )
            )

        return tuple(detections)

    @staticmethod
    def _prepare_image(image: np.ndarray) -> np.ndarray:
        """Convert project RGB image format to YOLO BGR NumPy format."""

        return np.ascontiguousarray(image[..., ::-1])