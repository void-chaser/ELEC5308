"""Simulator-independent shared data structures."""

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import TypeAlias

import numpy as np

Point2D: TypeAlias = tuple[float, float]
BoundingBox: TypeAlias = tuple[float, float, float, float]


def _validate_confidence(value: float) -> None:
    if not 0.0 <= value <= 1.0:
        raise ValueError("confidence must be between 0 and 1")


@dataclass(slots=True)
class ImageFrame:
    """RGB image frame supplied by a simulator adapter.

    ``camera_info`` describes the image projection model and geometry.

    Common camera metadata fields are:

    * ``width``: image width in pixels.
    * ``height``: image height in pixels.
    * ``projection_model``: image projection model.

    For ``projection_model == "perspective"``, the metadata also contains:

    * ``horizontal_fov_rad``: horizontal camera field of view in radians.
      Must be finite and within ``(0, pi)``.
    * ``vertical_fov_rad``: vertical camera field of view in radians.
      Must be finite and within ``(0, pi)``.
    * ``camera_height_m``: camera height above the ground in metres.
      Must be finite and strictly positive.
    * ``camera_pitch_rad``: camera pitch relative to the vehicle frame in radians.
      Must be finite. Positive values indicate that the camera is pitched downward.
    * ``camera_forward_offset_m``: forward distance in metres from the vehicle
      origin to the camera optical centre. Optional; when absent it is 0.0.

    Ground projection (``LaneDetector._pixel_to_local_ground``,
    ``GroundPlaneDistanceEstimator``) reports forward distances from the vehicle
    origin, i.e. it adds this offset, because that is the origin of the planned
    local path. The offset is a pure translation along the heading axis, so it
    changes no lateral coordinate.

    Perspective adapters should use simulator-derived FOV values where
    available. The vertical FOV may be derived from the horizontal FOV and
    image aspect ratio.

    Non-perspective renderers such as highway-env world-surface rendering
    must use a different ``projection_model`` and must not provide fabricated
    perspective-camera FOV, height, or pitch values.
    """

    image: np.ndarray
    timestamp: float
    frame_id: int
    camera_info: Mapping[str, object] | None = None

    def __post_init__(self) -> None:
        if self.image.ndim != 3 or self.image.shape[2] != 3:
            raise ValueError("image must have shape (height, width, 3)")
        if self.frame_id < 0:
            raise ValueError("frame_id must be non-negative")


@dataclass(slots=True)
class VehicleState:
    """Vehicle state expressed in simulator-independent SI units."""

    speed_mps: float
    position: Point2D
    heading_rad: float
    yaw_rate_rad_s: float
    timestamp: float


@dataclass(slots=True)
class LaneResult:
    """Detected lane geometry in local vehicle coordinates.

    Lane boundary and centreline points use ``(forward_m, lateral_m)`` order.

    * ``forward_m`` is positive in front of the vehicle.
    * ``lateral_m`` is positive toward the vehicle left.
    * ``lateral_m`` is negative toward the vehicle right.

    This convention is shared by perception, planning, and simulator
    adapters.

    ``lateral_offset_m`` is the lateral coordinate of the nearest forward
    centreline sample in metres (positive left), or None when unavailable.
    It describes this detected lane, not an adjacent target lane and not an
    extrapolation to forward=0. TargetLaneObservation requires a separately
    observed target-lane offset relative to the current vehicle pose.

    Crossing permission belongs to the directed map/scenario policy supplied
    through TargetLaneObservation, separately from this perception result.
    """

    left_boundary: tuple[Point2D, ...] = field(default_factory=tuple)
    right_boundary: tuple[Point2D, ...] = field(default_factory=tuple)
    centreline: tuple[Point2D, ...] = field(default_factory=tuple)
    lateral_offset_m: float | None = None
    heading_error_rad: float | None = None
    confidence: float = 0.0

    def __post_init__(self) -> None:
        _validate_confidence(self.confidence)


@dataclass(slots=True)
class SegmentationResult:
    """Pixel-level semantic segmentation result."""

    mask: np.ndarray
    class_mapping: Mapping[int, str]
    timestamp: float

    def __post_init__(self) -> None:
        if self.mask.ndim != 2:
            raise ValueError("segmentation mask must be two-dimensional")


@dataclass(slots=True)
class Detection:
    """Detected or tracked object in an image.

    Frame convention for the metric fields, shared with LaneResult and with the
    planned local path:

    * distance_m is the ground distance in the vehicle frame: measured from the
      vehicle origin along the heading axis, positive forward. Producers that
      reconstruct depth from the camera optical centre must add their
      camera-to-origin offset, and adapters publish that offset as
      camera_info["camera_forward_offset_m"].
    * lateral_bounds_m is (min_lateral_m, max_lateral_m), in the same vehicle
      frame, positive toward the vehicle left. Bounds are evaluated at
      distance_m, so consumers must compare them with the corridor at that same
      station, never with the corridor at a different one.
    * ground_contact_visible is False when the projection of the object's ground
      contact falls at or below the last image row, i.e. inside the camera's
      near blind zone. In that case distance_m is an UPPER BOUND: the true
      forward distance is somewhere in [front bumper, distance_m] and the value
      saturates at camera_height / tan(vertical_fov / 2) + camera_forward_offset_m.
      None means the producer could not decide. The lateral bounds of such a
      detection are evaluated at distance_m and are therefore also unresolved.
    * truncated_left / truncated_right report that the bounding box touches the
      left / right image column, so the observed lateral extent is a fragment of
      the object and its inner edge is biased toward the ego axis. These are
      diagnostics today: nothing in the planner treats them as a stop reason.
    * geometry_source is "camera" for a purely monocular estimate and "lidar"
      when the metric fields were replaced by a range-scan cluster that was
      associated with this detection.
    * corridor_confirmed is True only for a detection whose corridor verdict was
      already decided by the producer against the planned local path (the range
      obstacles do this with a point-to-polyline test that also covers the path
      beyond its end). A path-based filter must accept such a detection instead
      of re-projecting its lateral extent onto a shorter path.
    """

    bounding_box: BoundingBox
    class_name: str
    confidence: float
    tracking_id: int | None = None
    distance_m: float | None = None
    lateral_bounds_m: tuple[float, float] | None = None
    # Timestamp of the image measurement that produced this detection.
    # A cached detection keeps this original time even inside a newer result.
    observed_at: float | None = None
    # False when this Detection is a cached copy of an earlier measurement that
    # was reused instead of running the detector on a new image.
    is_fresh: bool = True
    # Near-field semantics of distance_m (see the class docstring). None means
    # the producer did not evaluate it.
    ground_contact_visible: bool | None = None
    truncated_left: bool | None = None
    truncated_right: bool | None = None
    # "camera" for a monocular estimate, "lidar" when a range cluster supplied
    # the geometry. Consumers use it for diagnostics only.
    geometry_source: str = "camera"
    # True when the producer already decided the path-corridor question.
    corridor_confirmed: bool = False

    def __post_init__(self) -> None:
        x_min, y_min, x_max, y_max = self.bounding_box
        if x_min > x_max or y_min > y_max:
            raise ValueError("bounding_box must use (x_min, y_min, x_max, y_max)")
        _validate_confidence(self.confidence)
        if self.observed_at is not None and not math.isfinite(self.observed_at):
            raise ValueError("observed_at must be finite")
        if not isinstance(self.is_fresh, bool):
            raise TypeError("is_fresh must be a bool")
        if self.ground_contact_visible is not None and not isinstance(
            self.ground_contact_visible, bool
        ):
            raise TypeError("ground_contact_visible must be a bool or None")
        if self.truncated_left is not None and not isinstance(self.truncated_left, bool):
            raise TypeError("truncated_left must be a bool or None")
        if self.truncated_right is not None and not isinstance(self.truncated_right, bool):
            raise TypeError("truncated_right must be a bool or None")
        if self.geometry_source not in ("camera", "lidar"):
            raise ValueError("geometry_source must be 'camera' or 'lidar'")
        if not isinstance(self.corridor_confirmed, bool):
            raise TypeError("corridor_confirmed must be a bool")
        if self.distance_m is not None and self.distance_m < 0:
            raise ValueError("distance_m must be non-negative")
        if self.lateral_bounds_m is not None:
            lateral_min_m, lateral_max_m = self.lateral_bounds_m
            if not (math.isfinite(lateral_min_m) and math.isfinite(lateral_max_m)):
                raise ValueError("lateral_bounds_m must be finite")
            if lateral_min_m > lateral_max_m:
                raise ValueError("lateral_bounds_m must use (min_lateral_m, max_lateral_m)")


@dataclass(slots=True)
class RangeScan:
    """One planar lidar scan expressed in the vehicle frame.

    The scan is a simulator-independent snapshot: no Webots type appears here,
    and the values are the raw device output, not a filtered obstacle list.

    Angle convention
    ----------------
    'angle_min_rad' is the azimuth of 'ranges_m[0]' and
    'angle_increment_rad' advances from one beam to the next; the increment may
    be negative, because some devices (Webots' Lidar included) publish their
    beams from the left edge of the field of view to the right edge. Azimuths
    are measured in the lidar frame: 0 points along the mounting direction,
    positive azimuths turn toward the vehicle left, matching the 'lateral_m'
    sign convention of LaneResult and Detection.

    Mounting
    --------
    'mount_forward_m' / 'mount_left_m' / 'mount_up_m' locate the lidar origin in
    the vehicle frame (origin at the rear axle on the road surface, +x forward,
    +y left, +z up), and 'mount_yaw_rad' rotates the scan into that frame the
    same way (positive = counter-clockwise, i.e. toward the left).
    'points_vehicle_frame' applies all four.

    Ranges
    ------
    'ranges_m[i]' is the measured distance in metres to the first obstacle
    along beam 'i'. 'inf' means no return within 'max_range_m'; the value is
    kept as 'inf' so that consumers can distinguish nothing there from a
    zero-length reading.
    """

    timestamp: float
    angle_min_rad: float
    angle_increment_rad: float
    ranges_m: tuple[float, ...]
    max_range_m: float
    mount_forward_m: float = 0.0
    mount_left_m: float = 0.0
    mount_up_m: float = 0.0
    mount_yaw_rad: float = 0.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.timestamp):
            raise ValueError("timestamp must be finite")
        if not math.isfinite(self.angle_min_rad):
            raise ValueError("angle_min_rad must be finite")
        if not math.isfinite(self.angle_increment_rad) or self.angle_increment_rad == 0.0:
            raise ValueError("angle_increment_rad must be finite and non-zero")
        if not self.ranges_m:
            raise ValueError("ranges_m must contain at least one beam")
        if not math.isfinite(self.max_range_m) or self.max_range_m <= 0.0:
            raise ValueError("max_range_m must be a positive finite value")
        for name in ("mount_forward_m", "mount_left_m", "mount_up_m", "mount_yaw_rad"):
            if not math.isfinite(getattr(self, name)):
                raise ValueError(f"{name} must be finite")
        for index, value in enumerate(self.ranges_m):
            if math.isnan(value):
                raise ValueError(f"ranges_m[{index}] must not be NaN")
            if value < 0.0:
                raise ValueError(f"ranges_m[{index}] must be non-negative")

    def __len__(self) -> int:
        return len(self.ranges_m)

    def angle_at(self, index: int) -> float:
        """Return the azimuth, in radians, of beam 'index' in the lidar frame."""
        if index < 0 or index >= len(self.ranges_m):
            raise IndexError("beam index out of range")
        return self.angle_min_rad + index * self.angle_increment_rad

    def angles_rad(self) -> tuple[float, ...]:
        """Return every beam azimuth in the lidar frame."""
        return tuple(
            self.angle_min_rad + index * self.angle_increment_rad
            for index in range(len(self.ranges_m))
        )

    def points_vehicle_frame(self) -> tuple[tuple[float, float] | None, ...]:
        """Return one (forward_m, lateral_m) point per beam.

        Beams without a return ('inf'), or beyond 'max_range_m', map to None.
        The mount translation and yaw are applied, so the result is directly
        comparable with the planned local path and the detection bounds, which
        use the same vehicle frame.
        """
        cos_yaw = math.cos(self.mount_yaw_rad)
        sin_yaw = math.sin(self.mount_yaw_rad)
        points: list[tuple[float, float] | None] = []
        for index, distance in enumerate(self.ranges_m):
            if not math.isfinite(distance) or distance > self.max_range_m:
                points.append(None)
                continue
            angle = self.angle_min_rad + index * self.angle_increment_rad
            local_x = distance * math.cos(angle)
            local_y = distance * math.sin(angle)
            points.append((
                self.mount_forward_m + local_x * cos_yaw - local_y * sin_yaw,
                self.mount_left_m + local_x * sin_yaw + local_y * cos_yaw,
            ))
        return tuple(points)


@dataclass(slots=True)
class TrafficCondition:
    """Detected traffic sign, signal or road condition.

    observed_at is the inference timestamp, not the enclosing result timestamp.
    Cached traffic lights have is_fresh=False, state=unknown and confidence=0.

    distance_m is the forward ground distance from the vehicle origin (the rear
    axle), the same reference as Detection.distance_m and the planned path. A
    producer that measures from the camera optical centre adds its
    camera-to-origin offset there; the planner converts every traffic stop
    distance to a front-bumper gap with its front_overhang_m argument.
    """

    condition_type: str
    state: str
    confidence: float
    distance_m: float | None = None
    bounding_box: BoundingBox | None = None
    observed_at: float | None = None
    is_fresh: bool = True
    # Optional identity within a single perception session. Only the
    # traffic-light tracker assigns it; unrelated lights never share IDs.
    signal_track_id: int | None = None
    # Explicitly verified by the Webots map's heading/pole/bbox geometry;
    # unlike signal_track_id this cannot be inferred from YOLO track identity.
    signal_map_verified: bool = False
    # Untrusted current-approach candidate from an ambiguous RED. Never a clearance ID.
    signal_candidate_id: int | None = None
    # Optional identity of one physical traffic sign within a perception session.
    # The sign tracker assigns it; the planner uses it to require that a speed-limit
    # raise is supported by one consistent sign, not by two different signs or by a
    # label that flipped on the same sign. None for producers without tracking.
    sign_track_id: int | None = None
    # Classifier top-1 minus top-2 probability for a recognised sign. None for
    # producers that do not expose it. The planner requires a clear margin before a
    # speed-limit raise, so a 60/80 coin flip cannot raise the road limit.
    sign_margin: float | None = None
    # Current-frame centre of illuminated colour pixels, in full-image pixels.
    # Unlike a large YOLO housing box, this locates the bulb that was
    # actually classified. Optional for non-Webots and synthetic producers.
    signal_lit_pixel: tuple[float, float] | None = None
    # Stable physical-head identity within the map (for example
    # "TL_D2_W(1)"). None on legacy/synthetic conditions and on ambiguous
    # candidates. Consumers that do not understand it must ignore it; the
    # planner uses signal_track_id for the logical signal, never this field.
    signal_head_id: str | None = None
    # World-coordinate point on the painted stop line that belongs to the same
    # map site as signal_map_verified. This is independent evidence from the
    # lamp identity: signal_map_verified alone only proves which logical
    # signal was seen, not that a cached stop anchor is on that signal's line.
    # A producer that has no map geometry leaves it None; the planner then
    # keeps the conservative no-geometric-release behaviour.
    signal_stop_line_position_m: tuple[float, float] | None = None

    def __post_init__(self) -> None:
        _validate_confidence(self.confidence)
        if not isinstance(self.signal_map_verified, bool):
            raise TypeError("signal_map_verified must be bool")

        if self.observed_at is not None and not math.isfinite(self.observed_at):
            raise ValueError("observed_at must be finite")
        if self.distance_m is not None:
            if not math.isfinite(self.distance_m):
                raise ValueError("distance_m must be finite")

            if self.distance_m < 0:
                raise ValueError("distance_m must be non-negative")

        if self.signal_lit_pixel is not None and (
            len(self.signal_lit_pixel) != 2
            or not all(math.isfinite(float(v)) for v in self.signal_lit_pixel)
        ):
            raise ValueError("signal_lit_pixel must contain two finite pixels")
        if self.signal_head_id is not None and (
            not isinstance(self.signal_head_id, str) or not self.signal_head_id
        ):
            raise ValueError("signal_head_id must be a non-empty string or None")

        if self.signal_stop_line_position_m is not None and (
            len(self.signal_stop_line_position_m) != 2
            or not all(
                math.isfinite(float(value))
                for value in self.signal_stop_line_position_m
            )
        ):
            raise ValueError(
                "signal_stop_line_position_m must contain two finite coordinates"
            )

        if self.bounding_box is not None:
            x_min, y_min, x_max, y_max = self.bounding_box

            if x_min > x_max or y_min > y_max:
                raise ValueError("bounding_box must use (x_min, y_min, x_max, y_max)")


@dataclass(slots=True)
class PerceptionResult:
    """Combined outputs from the perception modules."""

    timestamp: float
    lane_result: LaneResult | None = None
    segmentation_result: SegmentationResult | None = None
    detections: tuple[Detection, ...] = field(default_factory=tuple)
    traffic_conditions: tuple[TrafficCondition, ...] = field(default_factory=tuple)
    # None preserves callers that supply prequalified obstacles directly.
    hazard_detections: tuple[Detection, ...] | None = None
    # Current-frame forward distance from the vehicle origin (the rear axle) to
    # the ego-lane marking: the stop-line detector adds the camera-to-origin
    # offset to its ground projection. Same reference as Detection.distance_m.
    # None means unobserved/ambiguous; no traffic-light or junction association implied.
    stop_line_distance_m: float | None = None
    # True only when this result was computed from the image captured for the
    # current simulator step. A reused result keeps the original timestamp, so
    # consumers must age it from that timestamp, never from the loop clock.
    is_fresh: bool = True
    # Camera metadata of the image that produced the detections, with the same
    # fields as ImageFrame.camera_info. A range-scan consumer needs it to
    # project a cluster into image columns for association. None means the
    # producer did not publish it.
    camera_info: Mapping[str, object] | None = None
    # Optional planar lidar scan of the same cycle. None means no lidar.
    range_scan: RangeScan | None = None

    def __post_init__(self) -> None:
        if self.stop_line_distance_m is not None and (
            not math.isfinite(self.stop_line_distance_m) or self.stop_line_distance_m < 0
        ):
            raise ValueError("stop_line_distance_m must be finite and non-negative")
        if not isinstance(self.is_fresh, bool):
            raise TypeError("is_fresh must be a bool")
        if self.range_scan is not None and not isinstance(self.range_scan, RangeScan):
            raise TypeError("range_scan must be a RangeScan or None")


@dataclass(slots=True)
class NavigationGoal:
    """Optional destination or ordered local route."""

    position: Point2D | None = None
    waypoints: tuple[Point2D, ...] = field(default_factory=tuple)

    def __post_init__(self) -> None:
        if self.position is None and not self.waypoints:
            raise ValueError("a navigation goal requires a position or waypoints")


@dataclass(slots=True)
class PlannedPath:
    """Local path and target speed produced by the planning module."""

    waypoints: tuple[Point2D, ...]
    target_speed_mps: float
    timestamp: float
    emergency_stop: bool = False

    def __post_init__(self) -> None:
        if self.target_speed_mps < 0:
            raise ValueError("target_speed_mps must be non-negative")
        if not isinstance(self.emergency_stop, bool):
            raise TypeError("emergency_stop must be a bool")


@dataclass(slots=True)
class ControlCommand:
    """Normalised steering, throttle and brake command.

    Steering uses a simulator-independent convention:
    positive values steer left, negative values steer right,
    and zero means straight ahead.
    """

    steering: float
    throttle: float
    brake: float
    timestamp: float

    def __post_init__(self) -> None:
        if not -1.0 <= self.steering <= 1.0:
            raise ValueError("steering must be between -1 and 1")
        if not 0.0 <= self.throttle <= 1.0:
            raise ValueError("throttle must be between 0 and 1")
        if not 0.0 <= self.brake <= 1.0:
            raise ValueError("brake must be between 0 and 1")
