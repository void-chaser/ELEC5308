"""Shared perception factory for Webots and offline replay."""

from pathlib import Path

from group2_autonomy.perf import NullProfiler, StepProfiler

from .pipeline import BaselinePerceptionPipeline, LaneDetectorBackend
from .traffic_light import ElevatedTrafficLightDistanceEstimator
from .traffic_sign import TrafficSignRecognizer
from .unified_signs import UnifiedTrafficSignProcessor


def build_a2_perception(
    *,
    repository_root: Path | None = None,
    lane_detector: LaneDetectorBackend | None = None,
    model_name: str = "yolo26n.pt",
    sign_weights: Path | None = None,
    sign_source: str = "hybrid",
    confidence: float = 0.3,
    image_size: int = 1280,
    nms_iou: float = 0.4,
    min_detection_interval_s: float = 0.0,
    class_mapping: dict[str, str] | None = None,
    enable_tracking: bool = True,
    enable_segmentation: bool = True,
    enable_stop_line: bool = True,
    track_road_users_only: bool = False,
    tracker_use_gpu: bool = False,
    object_device: str | None = None,
    traffic_light_distance_estimator: ElevatedTrafficLightDistanceEstimator | None = None,
    profiler: NullProfiler | StepProfiler | None = None,
) -> BaselinePerceptionPipeline:
    """Build object, sign and light branches; resolve weights independently of cwd."""
    from .tracking import DeepSORTObjectTracker
    from .traffic_sign_model import GTSRBTrafficSignClassifier
    from .traffic_sign_weights import ensure_traffic_sign_weights
    from .yolo_detection import YOLOObjectDetector

    base = repository_root or Path(__file__).resolve().parents[3]
    model_path = base / model_name
    if model_path.is_file():
        model_name = str(model_path)
    if sign_weights is None:
        sign_weights = ensure_traffic_sign_weights(path=base / "data/gtsrb/traffic_sign_cnn.pt")
    if not sign_weights.is_file():
        raise FileNotFoundError(f"Traffic-sign classifier weights not found: {sign_weights}")
    signs = UnifiedTrafficSignProcessor(
        TrafficSignRecognizer(GTSRBTrafficSignClassifier(sign_weights, device="cpu")),
        source=sign_source,
        profiler=profiler,
    )
    return BaselinePerceptionPipeline(
        lane_detector=lane_detector,
        object_detector=YOLOObjectDetector(
            model_name=model_name,
            confidence_threshold=confidence,
            image_size=image_size,
            nms_iou_threshold=nms_iou,
            device=object_device,
            class_mapping=class_mapping,
        ),
        object_tracker=DeepSORTObjectTracker(use_gpu=tracker_use_gpu) if enable_tracking else None,
        traffic_sign_pipeline=signs,
        traffic_light_distance_estimator=traffic_light_distance_estimator,
        min_detection_interval_s=min_detection_interval_s,
        enable_segmentation=enable_segmentation,
        enable_stop_line=enable_stop_line,
        track_road_users_only=track_road_users_only,
        profiler=profiler,
    )


def build_integration_perception(
    *,
    lane_detector: LaneDetectorBackend,
    enable_objects: bool,
    enable_traffic_lights: bool,
    enable_signs: bool = False,
    repository_root: Path | None = None,
    model_name: str = "yolo26n.pt",
    sign_weights: Path | None = None,
    sign_source: str = "hybrid",
    confidence: float = 0.3,
    image_size: int = 1280,
    nms_iou: float = 0.4,
    min_detection_interval_s: float = 0.0,
    object_device: str | None = None,
    tracker_use_gpu: bool = False,
    traffic_light_distance_estimator: ElevatedTrafficLightDistanceEstimator | None = None,
    profiler: NullProfiler | StepProfiler | None = None,
) -> BaselinePerceptionPipeline:
    """Build the lane model plus only the explicitly requested optional branches.

    This is the Issue #49 item-5 factory: the road-only and junction validation
    modes keep `build_road_only_perception` (lane model only) by default, and
    this factory is used only when an integration channel is switched on.

    Semantics:

    * `enable_objects`: the YOLO detector and the DeepSORT tracker are built and
      the planner receives the detections, so the obstacle rule can run.
    * `enable_traffic_lights`: the detector is built for its lamp boxes (the
      traffic-light processor classifies colour inside them) and the
      traffic-light branch runs. It does NOT by itself enable the planner's
      obstacle rule; the caller decides whether detections are consumed.
    * `enable_signs`: the existing GTSRB classifier is added on the detector's
      sign boxes. It loads a second model, so it is a separate switch.
    * Segmentation and the white-stripe stop-line branch stay off: the city
      planner uses the map stop line and the traffic-light matcher.

    At least one optional branch must be enabled; a request with none of them
    is refused instead of silently building the isolated pipeline.
    """
    from .tracking import DeepSORTObjectTracker
    from .unified_signs import UnifiedTrafficSignProcessor
    from .yolo_detection import YOLOObjectDetector

    if lane_detector is None:
        raise ValueError("integration perception requires the real lane detector")
    if not (enable_objects or enable_traffic_lights or enable_signs):
        raise ValueError("integration perception needs at least one optional channel")

    base = repository_root or Path(__file__).resolve().parents[3]
    model_path = base / model_name
    if model_path.is_file():
        model_name = str(model_path)

    signs = None
    if enable_signs:
        from .traffic_sign_model import GTSRBTrafficSignClassifier
        from .traffic_sign_weights import ensure_traffic_sign_weights

        if sign_weights is None:
            sign_weights = ensure_traffic_sign_weights(
                path=base / "data/gtsrb/traffic_sign_cnn.pt")
        if not sign_weights.is_file():
            raise FileNotFoundError(
                f"Traffic-sign classifier weights not found: {sign_weights}")
        signs = UnifiedTrafficSignProcessor(
            TrafficSignRecognizer(GTSRBTrafficSignClassifier(sign_weights, device="cpu")),
            source=sign_source,
            profiler=profiler,
        )

    return BaselinePerceptionPipeline(
        lane_detector=lane_detector,
        object_detector=YOLOObjectDetector(
            model_name=model_name,
            confidence_threshold=confidence,
            image_size=image_size,
            nms_iou_threshold=nms_iou,
            device=object_device,
        ),
        object_tracker=DeepSORTObjectTracker(use_gpu=tracker_use_gpu) if enable_objects else None,
        traffic_sign_pipeline=signs,
        traffic_light_distance_estimator=traffic_light_distance_estimator,
        min_detection_interval_s=min_detection_interval_s,
        enable_segmentation=False,
        enable_stop_line=False,
        # Keep raw lamp boxes available to the traffic-light processor instead
        # of embedding appearance features for them; road users are still
        # tracked normally.
        track_road_users_only=bool(enable_traffic_lights),
        enable_traffic_lights=bool(enable_traffic_lights),
        profiler=profiler,
    )


def build_road_only_perception(
    *,
    lane_detector: LaneDetectorBackend,
    profiler: NullProfiler | StepProfiler | None = None,
) -> BaselinePerceptionPipeline:
    """Build the road-only validation pipeline: the real lane model and nothing else.

    No YOLO detector, DeepSORT tracker, traffic-sign classifier, traffic-light
    processor, segmentation or stop-line branch is constructed, so none of their
    model files are loaded and none of their state can influence planning. The
    lane detector is mandatory: this mode never substitutes a preset centreline
    or a map path for the model output.
    """
    if lane_detector is None:
        raise ValueError("road-only perception requires the real lane detector")
    return BaselinePerceptionPipeline(
        lane_detector=lane_detector,
        object_detector=None,
        object_tracker=None,
        traffic_sign_pipeline=None,
        traffic_light_distance_estimator=None,
        enable_segmentation=False,
        enable_stop_line=False,
        track_road_users_only=False,
        enable_traffic_lights=False,
        profiler=profiler,
    )
