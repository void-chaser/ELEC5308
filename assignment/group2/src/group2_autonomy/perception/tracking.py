"""Multi-object tracking using DeepSORT."""

from __future__ import annotations

import numpy as np
from deep_sort_realtime.deepsort_tracker import DeepSort

from group2_autonomy.core import Detection


class DeepSORTObjectTracker:
    """Assign stable tracking IDs to object detections across frames."""

    def __init__(
        self,
        max_age: int = 10,
        n_init: int = 2,
        use_gpu: bool = False,
    ) -> None:
        if not isinstance(use_gpu, bool):
            raise TypeError("use_gpu must be bool")
        self.max_age = max_age
        self.n_init = n_init
        self.use_gpu = use_gpu
        self.tracker = DeepSort(
            max_age=max_age,
            n_init=n_init,
            embedder="mobilenet",
            embedder_gpu=use_gpu,
            half=False,
            bgr=False,
        )

    def reset(self) -> None:
        """Start a new tracking episode."""
        self.__init__(max_age=self.max_age, n_init=self.n_init,
                      use_gpu=self.use_gpu)

    def update(
        self,
        image: np.ndarray,
        detections: tuple[Detection, ...],
    ) -> tuple[Detection, ...]:
        """Update tracks using detections from one RGB frame."""

        raw_detections = []

        for detection in detections:
            x_min, y_min, x_max, y_max = detection.bounding_box

            width = x_max - x_min
            height = y_max - y_min

            raw_detections.append(
                (
                    [x_min, y_min, width, height],
                    detection.confidence,
                    detection.class_name,
                )
            )

        tracks = self.tracker.update_tracks(
            raw_detections,
            frame=image,
        )

        tracked_detections: list[Detection] = []

        for track in tracks:
            if not track.is_confirmed():
                continue

            box = track.to_ltrb(orig=True)

            if box is None:
                continue

            x_min, y_min, x_max, y_max = box

            class_name = track.get_det_class()
            confidence = track.get_det_conf()

            if class_name is None or confidence is None:
                continue

            tracked_detections.append(
                Detection(
                    bounding_box=(
                        float(x_min),
                        float(y_min),
                        float(x_max),
                        float(y_max),
                    ),
                    class_name=str(class_name),
                    confidence=float(confidence),
                    tracking_id=int(track.track_id),
                    distance_m=None,
                )
            )

        return tuple(tracked_detections)