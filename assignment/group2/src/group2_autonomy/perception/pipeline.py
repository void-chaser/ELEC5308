"""Combined baseline perception pipeline."""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Protocol

import numpy as np

from group2_autonomy.core.types import (
    Detection,
    ImageFrame,
    LaneResult,
    PerceptionResult,
    TrafficCondition,
)
from group2_autonomy.perf import NULL_PROFILER, NullProfiler, StepProfiler

from .distance import GroundPlaneDistanceEstimator
from .hazard import HazardFilter
from .lane import LaneDetector
from .segmentation import DrivableAreaSegmenter
from .sign_tracking import TrafficSignTracker
from .stop_line import StopLineDetector
from .traffic_light import ElevatedTrafficLightDistanceEstimator, TrafficLightProcessor
from .traffic_sign_distance import TrafficSignDistanceEstimator
from .unified_signs import UnifiedTrafficSignProcessor


class ObjectDetector(Protocol):
    """Interface for an optional object detector."""

    def detect(self, frame: ImageFrame) -> tuple[Detection, ...]:
        """Detect objects in one image frame."""
        ...


class ObjectTracker(Protocol):
    """Interface for an optional object tracker."""

    def update(
        self,
        image: np.ndarray,
        detections: tuple[Detection, ...],
    ) -> tuple[Detection, ...]:
        """Update tracks for one RGB image."""
        ...


class TrafficSignProcessor(Protocol):
    """Interface for optional traffic-sign perception."""

    def process(
        self,
        image: np.ndarray,
    ) -> tuple[TrafficCondition, ...]:
        """Detect and recognize traffic signs in one RGB image."""
        ...


class BaselinePerceptionPipeline:
    """Combine baseline lane, segmentation, object and traffic-sign perception."""

    def __init__(
        self,
        *,
        lane_detector: LaneDetectorBackend | None = None,
        object_detector: ObjectDetector | None = None,
        object_tracker: ObjectTracker | None = None,
        traffic_sign_pipeline: TrafficSignProcessor | UnifiedTrafficSignProcessor | None = None,
        traffic_sign_width_m: float = 0.6,
        min_detection_interval_s: float = 0.2,
        hazard_filter: HazardFilter | None = None,
        sign_tracker: TrafficSignTracker | None = None,
        traffic_light_processor: TrafficLightProcessor | None = None,
        traffic_light_distance_estimator: ElevatedTrafficLightDistanceEstimator | None = None,
        stop_line_detector: StopLineDetector | None = None,
        enable_segmentation: bool = True,
        enable_stop_line: bool = True,
        track_road_users_only: bool = False,
        enable_traffic_lights: bool = True,
        profiler: NullProfiler | StepProfiler | None = None,
    ) -> None:
        if not math.isfinite(min_detection_interval_s) or min_detection_interval_s < 0:
            raise ValueError("min_detection_interval_s must be finite and non-negative")

        if not math.isfinite(traffic_sign_width_m) or traffic_sign_width_m <= 0:
            raise ValueError("traffic_sign_width_m must be finite and positive")

        if object_tracker is not None and object_detector is None:
            raise ValueError("object_tracker requires object_detector")

        for option, value in (
            ("enable_segmentation", enable_segmentation),
            ("enable_stop_line", enable_stop_line),
            ("track_road_users_only", track_road_users_only),
            ("enable_traffic_lights", enable_traffic_lights),
        ):
            if not isinstance(value, bool):
                raise TypeError(f"{option} must be bool")
        self.enable_segmentation = enable_segmentation
        self.enable_stop_line = enable_stop_line
        self.track_road_users_only = track_road_users_only
        self.enable_traffic_lights = enable_traffic_lights
        self.profiler: NullProfiler | StepProfiler = profiler or NULL_PROFILER
        self.stop_line_detector = stop_line_detector or StopLineDetector()
        self.hazard_filter = hazard_filter or HazardFilter()
        self.sign_tracker = sign_tracker or TrafficSignTracker()
        self.traffic_light_processor = traffic_light_processor or TrafficLightProcessor()
        self.traffic_light_distance_estimator = traffic_light_distance_estimator
        self._last_traffic_conditions: tuple[TrafficCondition, ...] = ()
        self._last_frame_timestamp: float | None = None
        self.lane_detector: LaneDetectorBackend = (
            LaneDetector() if lane_detector is None else lane_detector
        )
        self.segmenter = DrivableAreaSegmenter()

        self.object_detector = object_detector
        self.object_tracker = object_tracker

        self.traffic_sign_pipeline = traffic_sign_pipeline
        self.traffic_sign_width_m = float(traffic_sign_width_m)

        self.min_detection_interval_s = float(min_detection_interval_s)

        self._last_detection_timestamp: float | None = None
        self._last_detections: tuple[Detection, ...] = ()

    def process(
        self,
        frame: ImageFrame,
    ) -> PerceptionResult:
        """Process one frame and return combined perception results."""

        profiler = self.profiler
        if self._last_frame_timestamp is not None and frame.timestamp < self._last_frame_timestamp:
            self.reset()
        self._last_frame_timestamp = frame.timestamp
        with profiler.stage("perception.lane"):
            lane_result = self.lane_detector.detect(frame)
        segmentation_result = None
        if self.enable_segmentation:
            with profiler.stage("perception.segmenter"):
                segmentation_result = self.segmenter.segment(frame)

        detections: tuple[Detection, ...] = ()
        raw_detections: tuple[Detection, ...] = ()
        fresh_observations = self.object_detector is None
        traffic_conditions: tuple[TrafficCondition, ...] = ()

        if self.object_detector is not None:
            if self._should_run_object_pipeline(frame.timestamp):
                fresh_observations = True
                with profiler.stage("perception.yolo"):
                    raw_detections = self.object_detector.detect(frame)
                if self.track_road_users_only:
                    # Webots already tracks lamp colour/identity independently
                    # using TrafficLightProcessor + the map. Running CPU
                    # MobileNet appearance embeddings on the same tiny lamp
                    # boxes is duplicate work. Preserve their RAW YOLO boxes
                    # for map association, diagnostics and sign recognition.
                    tracked_input = tuple(
                        d for d in raw_detections
                        if d.class_name in ("vehicle", "pedestrian")
                    )
                    passthrough = tuple(
                        d for d in raw_detections
                        if d.class_name not in ("vehicle", "pedestrian")
                    )
                else:
                    tracked_input = tuple(
                        d for d in raw_detections if d.class_name != "traffic_sign"
                    )
                    passthrough = tuple(
                        d for d in raw_detections if d.class_name == "traffic_sign"
                    )

                detections = tracked_input
                if self.object_tracker is not None:
                    with profiler.stage("perception.tracker"):
                        detections = self.object_tracker.update(
                            image=frame.image,
                            detections=tracked_input,
                        )
                detections += passthrough
                with profiler.stage("perception.detection_distance"):
                    detections = self._add_distances(
                        frame,
                        detections,
                    )

                detections = tuple(
                    replace(detection, observed_at=frame.timestamp)
                    for detection in detections
                )

                self._last_detections = detections
                self._last_detection_timestamp = frame.timestamp

            else:
                with profiler.stage("perception.detection_reuse"):
                    detections = tuple(
                        replace(detection, is_fresh=False) for detection in self._last_detections
                    )

        if fresh_observations:
            if self.traffic_sign_pipeline is not None:
                if isinstance(self.traffic_sign_pipeline, UnifiedTrafficSignProcessor):
                    with profiler.stage("perception.signs"):
                        traffic_conditions = self.traffic_sign_pipeline.process_with_detections(
                            frame.image, raw_detections
                        )
                else:
                    with profiler.stage("perception.signs"):
                        traffic_conditions = self.traffic_sign_pipeline.process(frame.image)
                with profiler.stage("perception.sign_tracker"):
                    traffic_conditions = self.sign_tracker.update(traffic_conditions)
                with profiler.stage("perception.sign_distance"):
                    traffic_conditions = self._add_traffic_sign_distances(
                        frame, traffic_conditions
                    )
            if self.enable_traffic_lights:
                with profiler.stage("perception.lights"):
                    lights = self.traffic_light_processor.process(
                        frame.image, raw_detections
                    )
                    if self.traffic_light_distance_estimator is not None:
                        lights = tuple(
                            self.traffic_light_distance_estimator.estimate(
                                frame.image, condition, frame.camera_info
                            )
                            for condition in lights
                        )
                    traffic_conditions += lights
            traffic_conditions = tuple(
                replace(c, observed_at=frame.timestamp, is_fresh=True) for c in traffic_conditions
            )
            self._last_traffic_conditions = traffic_conditions
        else:
            # Reusing a result must never add temporal confirmation votes.
            with profiler.stage("perception.lights_reuse"):
                traffic_conditions = tuple(
                    replace(c, state="unknown", confidence=0.0, is_fresh=False)
                    if c.condition_type == "traffic_light"
                    else replace(c, is_fresh=False)
                    for c in self._last_traffic_conditions
                )

        with profiler.stage("perception.hazard"):
            hazard_detections = self.hazard_filter.filter(frame, detections, lane_result)
        stop_line_distance_m = None
        if self.enable_stop_line:
            with profiler.stage("perception.stop_line"):
                stop_line_distance_m = self.stop_line_detector.detect(frame, lane_result)

        return PerceptionResult(
            timestamp=frame.timestamp,
            lane_result=lane_result,
            segmentation_result=segmentation_result,
            detections=detections,
            hazard_detections=hazard_detections,
            traffic_conditions=traffic_conditions,
            stop_line_distance_m=stop_line_distance_m,
        )

    def reset(self) -> None:
        """Clear temporal perception state at a simulator episode boundary."""
        self.sign_tracker.reset()
        if self.enable_traffic_lights:
            self.traffic_light_processor.reset()
        self._last_detections = ()
        self._last_traffic_conditions = ()
        self._last_detection_timestamp = None
        self._last_frame_timestamp = None
        if hasattr(self.lane_detector, "reset"):
            self.lane_detector.reset()
        # DeepSORT owns its track lifecycle; reconstruct it only at explicit resets.
        if self.object_tracker is not None and hasattr(self.object_tracker, "reset"):
            self.object_tracker.reset()

    def _should_run_object_pipeline(
        self,
        timestamp: float,
    ) -> bool:
        """Return whether expensive object inference should run."""

        if self._last_detection_timestamp is None:
            return True

        elapsed_s = timestamp - self._last_detection_timestamp

        # If timestamps reset or move backwards, run inference again
        # instead of indefinitely reusing stale detections.
        if elapsed_s < 0:
            return True

        return elapsed_s >= self.min_detection_interval_s

    def _add_distances(
        self,
        frame: ImageFrame,
        detections: tuple[Detection, ...],
    ) -> tuple[Detection, ...]:
        """Add ground-plane distance to road users when metadata is valid."""

        camera_info = frame.camera_info

        if camera_info is None:
            return detections

        if camera_info.get("projection_model") != "perspective":
            return detections

        required_fields = (
            "camera_height_m",
            "vertical_fov_rad",
            "camera_pitch_rad",
        )

        if not all(field in camera_info for field in required_fields):
            return detections

        try:
            horizontal_fov_raw = camera_info.get("horizontal_fov_rad")
            forward_offset_raw = camera_info.get("camera_forward_offset_m", 0.0)
            estimator = GroundPlaneDistanceEstimator(
                camera_height_m=float(camera_info["camera_height_m"]),
                vertical_fov_rad=float(camera_info["vertical_fov_rad"]),
                horizontal_fov_rad=(
                    None if horizontal_fov_raw is None else float(horizontal_fov_raw)
                ),
                camera_pitch_rad=float(camera_info["camera_pitch_rad"]),
                camera_forward_offset_m=float(forward_offset_raw),
            )
        except (TypeError, ValueError, OverflowError):
            return detections

        estimated_detections: list[Detection] = []

        for detection in detections:
            # Only road users should be treated as physical obstacles.
            #
            # Traffic lights are detected by YOLO as image objects, but
            # their state (red/yellow/green) will later be handled through
            # TrafficCondition instead of obstacle-distance behaviour.
            if detection.class_name not in {
                "vehicle",
                "pedestrian",
            }:
                estimated_detections.append(detection)
                continue

            estimated_detections.append(
                estimator.estimate(
                    detection,
                    image_height_px=frame.image.shape[0],
                    image_width_px=frame.image.shape[1],
                )
            )

        return tuple(estimated_detections)

    def _add_traffic_sign_distances(
        self,
        frame: ImageFrame,
        conditions: tuple[TrafficCondition, ...],
    ) -> tuple[TrafficCondition, ...]:
        """Add apparent-size distance estimates to traffic signs."""

        camera_info = frame.camera_info

        if camera_info is None:
            return conditions

        if camera_info.get("projection_model") != "perspective":
            return conditions

        if "horizontal_fov_rad" not in camera_info:
            return conditions

        try:
            estimator = TrafficSignDistanceEstimator(
                horizontal_fov_rad=float(camera_info["horizontal_fov_rad"]),
                sign_width_m=self.traffic_sign_width_m,
                # The adapter publishes the camera-to-origin offset; signs and
                # lamps are measured from the camera, the planner from the
                # vehicle origin. Defaults to 0 when a producer omits it.
                forward_offset_m=float(
                    camera_info.get("camera_forward_offset_m", 0.0) or 0.0
                ),
            )
        except (TypeError, ValueError, OverflowError):
            return conditions

        estimated_conditions: list[TrafficCondition] = []

        for condition in conditions:
            if condition.bounding_box is None:
                estimated_conditions.append(condition)
                continue

            try:
                estimated_condition = estimator.estimate(
                    condition,
                    image_width_px=frame.image.shape[1],
                )
            except (TypeError, ValueError, OverflowError):
                estimated_condition = condition

            estimated_conditions.append(estimated_condition)

        return tuple(estimated_conditions)


class LaneDetectorBackend(Protocol):
    """Interface implemented by classical and deep lane detectors."""

    def detect(self, frame: ImageFrame) -> LaneResult:
        """Detect lane geometry for one image frame."""
        ...
