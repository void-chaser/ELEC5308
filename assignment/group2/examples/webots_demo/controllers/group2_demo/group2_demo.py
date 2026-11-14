"""Presentation-ready closed-loop Webots demo for Group 2.

Shows:
- front camera with lane centreline, planned path, and object detections;
- live telemetry panel;
- short lane-hold stabilisation for transient perception dropouts;
- the existing simulator-independent perception -> planning -> control pipeline.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from itertools import pairwise
from pathlib import Path

# Webots starts a controller with its own folder first on sys.path, not the controllers folder
# above it. issue22_startup.py lives in that parent folder, so add it only when that file is there.
_STARTUP_HELPER_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if os.path.isfile(os.path.join(_STARTUP_HELPER_DIR, "issue22_startup.py")) and _STARTUP_HELPER_DIR not in sys.path:
    sys.path.append(_STARTUP_HELPER_DIR)

# The lane-change observation module imports lane_change_map from the tools folder. Webots starts a
# controller with its own folder first on sys.path, so add tools/ only when the module is there.
_TOOLS_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tools"))
if os.path.isfile(os.path.join(_TOOLS_DIR, "lane_change_map.py")) and _TOOLS_DIR not in sys.path:
    sys.path.append(_TOOLS_DIR)

try:
    from issue22_startup import record_controller_stage
except ImportError as _startup_error:
    # Keep the controller running, but do not hide the missing recorder: say so on stderr.
    print(f"[group2_demo] startup recorder unavailable, stage records disabled: {_startup_error}",
          file=sys.stderr, flush=True)

    def record_controller_stage(_controller_name: str, _stage: str, **_fields) -> None:
        return None

record_controller_stage("group2_demo", "python_script_started")
record_controller_stage("group2_demo", "before_production_module_imports")
import cv2
import numpy as np

if __package__:
    from .demo_pipeline import run_autonomy_step
else:
    from demo_pipeline import run_autonomy_step

from group2_autonomy.adapters.webots import WebotsAdapter
from group2_autonomy.control import BasicController
from group2_autonomy.perception.evaluation import PerceptionRecorder
from group2_autonomy.perception.gating import FrameGatedPerception
from group2_autonomy.perception.lane_backend import create_lane_detector
from group2_autonomy.perception.runtime import (
    build_a2_perception,
    build_integration_perception,
    build_road_only_perception,
)
from group2_autonomy.perception.traffic_light import ElevatedTrafficLightDistanceEstimator
from group2_autonomy.perception.traffic_sign import (
    TrafficSignCandidateDetector,
    TrafficSignPipeline,
    TrafficSignRecognizer,
)
from group2_autonomy.perception.traffic_sign_model import (
    GTSRBTrafficSignClassifier,
)
from group2_autonomy.perception.traffic_sign_weights import (
    ensure_traffic_sign_weights,
)
from group2_autonomy.perf import profiler_from_env
from group2_autonomy.planning import BasicPlanner
from group2_autonomy.planning.overtaking import OvertakingInput, OvertakingPlanner

if __package__:
    from .overtaking_readiness import audit_overtaking_readiness
else:
    from overtaking_readiness import audit_overtaking_readiness

if __package__:
    from .overtaking_execution_monitor import observe_overtaking_execution
else:
    from overtaking_execution_monitor import observe_overtaking_execution

if __package__:
    from .overtaking_lead_tracker import OvertakingLeadTracker
else:
    from overtaking_lead_tracker import OvertakingLeadTracker
if __package__:
    from .overtaking_lifecycle_coordinator import OvertakingLifecycleCoordinator
else:
    from overtaking_lifecycle_coordinator import OvertakingLifecycleCoordinator
from group2_autonomy.scoring import ScoringTraceRecorder

record_controller_stage("group2_demo", "after_production_module_imports")

if __package__:
    from . import (
        camera_capture,
        camera_geometry,
        demo_entry,
        destination_coverage,
        integration_config,
        junction_config,
        junction_plan,
        junction_runtime,
        road_only_calibration,
        road_only_config,
        road_only_faults,
        road_only_reference,
        sensor_geometry,
        speed_control,
        start_profiles,
        vision_navigation_config,
        vision_navigation_runtime,
    )
    from .destination_routes import ui_catalog as vision_destination_catalog
    from .lane_change_observation import TargetLaneObservationBuilder, WebotsTruthSnapshotReader
    from .lane_change_test_faults import apply_lane_change_test_fault
    from .navigation_advisor import NavigationAdvisor
    from .navigation_guidance import _configured_horizon_m
    from .navigation_planner_bridge import (
        FRONT_SWEEP_M,
        LOCALIZATION_ERROR_M,
        REAR_SWEEP_M,
        VEHICLE_BODY_WIDTH_M,
        WAIT_CLEARANCE_M,
        NavigationPlannerBridge,
    )
    from .red_light_brake import assist_verified_red_stop
    from .sim_left_turn_signal_policy import SimLeftTurnSignalPolicy
    from .sim_timed_green_fallback import SimTimedGreenFallback
    from .traffic_light_map import CityTrafficLightMatcher
    from .webots_map_bridge import WebotsMapBridge
else:
    import camera_capture
    import camera_geometry
    import demo_entry
    import destination_coverage
    import integration_config
    import junction_config
    import junction_plan
    import junction_runtime
    import road_only_calibration
    import road_only_config
    import road_only_faults
    import road_only_reference
    import sensor_geometry
    import speed_control
    import start_profiles
    import vision_navigation_config
    import vision_navigation_runtime
    from destination_routes import ui_catalog as vision_destination_catalog
    from lane_change_observation import TargetLaneObservationBuilder, WebotsTruthSnapshotReader
    from lane_change_test_faults import apply_lane_change_test_fault
    from navigation_advisor import NavigationAdvisor
    from navigation_guidance import _configured_horizon_m
    from navigation_planner_bridge import (
        FRONT_SWEEP_M,
        LOCALIZATION_ERROR_M,
        REAR_SWEEP_M,
        VEHICLE_BODY_WIDTH_M,
        WAIT_CLEARANCE_M,
        NavigationPlannerBridge,
    )
    from red_light_brake import assist_verified_red_stop
    from sim_left_turn_signal_policy import SimLeftTurnSignalPolicy
    from sim_timed_green_fallback import SimTimedGreenFallback
    from traffic_light_map import CityTrafficLightMatcher
    from webots_map_bridge import WebotsMapBridge

def _finite_json(value):
    """Trace evidence must be strict JSON: non-finite floats become null."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {key: _finite_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite_json(item) for item in value]
    return value


# ---------------------------------------------------------------------------
# Driving configuration
# ---------------------------------------------------------------------------

CRUISE_SPEED_MPS = 25.0
MINIMUM_SPEED_MPS = 1.0
#: Speed cap applied only while the plan has fewer than two points, i.e.
#: while the planned path has degenerated and both obstacle corridors fall
#: back to the ego heading (issue #31). 2.0 m/s is deliberately the same
#: value as BasicPlanner's lane_change_exit_speed_mps default: both are the
#: low speed used when the information behind the plan is incomplete. It
#: deliberately does not reuse MINIMUM_SPEED_MPS, which is the lower bound
#: of an obstacle slow zone and therefore the opposite semantic: that one is
#: a floor, this one is a ceiling.
DEGRADED_PATH_SPEED_CAP_MPS = 2.0
#: Comfort deceleration used by the traffic rules (BasicPlanner's
#: traffic_comfort_deceleration_mps2 default). Round 4 reuses the same value for
#: the kinematic obstacle envelope, so the approach cases can always stop inside
#: the remaining bumper gap without a harsher rule appearing from nowhere.
# Red/yellow stopping in the 720p demo gets a conservative 1.5 m/s²
# approach envelope, leaving room for the Webots proportional brake to
# converge. This is a planning cap, not an assertion of actual deceleration.
TRAFFIC_COMFORT_DECELERATION_MPS2 = 1.5
# Reference is the *front-bumper gap*: preserve three metres from the
# authored outer edge of the stop line instead of the generic one metre.
TRAFFIC_STOP_BUFFER_M = 3.0
RADIUS_SPEED_FLOOR_MPS = 15.0
OBSTACLE_SLOW_DISTANCE_M = 10.0
OBSTACLE_LANE_MARGIN_M = 0.35
# Unassociated LiDAR-only roadside clusters are evaluated against the actual
# BmwX5 body sweep, not the wider lane/association corridor (2.10 m).
# 0.35 m localisation allowance plus 0.30 m sensor/sweep buffer: 1.515 m
# half-width for this 1.73 m body. Visible camera objects are NOT filtered.
LIDAR_ONLY_SWEEP_HALF_WIDTH_M = (
    VEHICLE_BODY_WIDTH_M / 2.0 + LOCALIZATION_ERROR_M + 0.30
)
STOP_SLOW_DISTANCE_M = 45.0
STOP_SIGN_CONFIRMATION_S = 0.35
SPEED_LIMIT_INCREASE_CONFIRMATION_S = 0.50

# Keep the normal planner fail-safe: if lane information is genuinely lost,
# stop rather than driving straight blindly.
FALLBACK_SPEED_MPS = 0.0

MIN_LANE_CONFIDENCE = 0.30

DIAGNOSTIC_INTERVAL_S = 1.0

# A2 object detection configuration.
OBJECT_CONFIDENCE_THRESHOLD = 0.30
OBJECT_DETECTION_INTERVAL_S = 0.0
# YOLO letterbox size. Measured on 121 recorded city frames (see
# docs/perf-evidence): raw detections were 3 at 320, 21 at 640 and 8 at 1280,
# while p95 inference was 9.1, 9.6 and 13.1 ms. Downscaling therefore costs
# small-object recall for well under one millisecond per control step, so the
# existing value is kept. Overridable only to re-measure that comparison.
OBJECT_DETECTION_IMAGE_SIZE = int(os.environ.get("GROUP2_OBJECT_IMAGE_SIZE", "1280"))
OBJECT_NMS_IOU_THRESHOLD = 0.40

# The 720p city demo is camera/inference-bound on some PCs. Run visual
# inference at 10 Hz by default, while Webots physics, obstacle safeguards
# and steering/control still execute at each basic simulation step. At the
# 25 m/s ceiling images are at most 2.5 m apart; existing 0.30 s stale-data
# fail-safe remains in force. Override with GROUP2_CAMERA_PERIOD_MS=50 for
# the previous, more responsive 20 Hz perception profile.
CAMERA_PERIOD_MS = 100
# Rendering is presentation-only and need not refresh every perception step.
# Override with GROUP2_DISPLAY_PERIOD_MS=100 for the old 10 Hz dashboard.
DISPLAY_PERIOD_MS = 200

# The oldest camera observation any consumer may act on. Each gated reuse adds
# at most one camera period; exceeding this limit fails closed in the planner.
MAX_PERCEPTION_AGE_S = 0.30

# Lane-change visual consistency is advisory; stale images must not decide it.
MAX_LANE_CHANGE_VISUAL_AGE_S = 0.20

TRAFFIC_SIGN_CONFIDENCE_THRESHOLD = 0.60
TRAFFIC_SIGN_MIN_AREA_PX = 100.0
TRAFFIC_SIGN_WIDTH_M = 0.60

PROJECT_ROOT = Path(__file__).resolve().parents[4]


def _imu_pitch_rad(adapter):
    """Read the IMU pitch for the trace row, or None when it is unavailable.

    Shadow mode only: the value is recorded and never read back by any
    decision. The adapter reads getRollPitchYaw() to derive the heading and
    discards roll and pitch, and VehicleState deliberately keeps no attitude
    field, so the trace reads the device directly instead of widening the
    public state.
    """
    imu = getattr(adapter, "imu", None)
    if imu is None:
        return None
    try:
        roll_pitch_yaw = imu.getRollPitchYaw()
    except Exception:  # noqa: BLE001 - a shadow field must never stop the loop
        return None
    try:
        pitch = float(roll_pitch_yaw[1])
    except (IndexError, TypeError, ValueError):
        return None
    return pitch if math.isfinite(pitch) else None


def _json_safe(value):
    """Convert diagnostic values to strict JSON, replacing non-finite numbers."""
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_json_safe(item) for item in value]
    if isinstance(value, bool) or value is None or isinstance(value, str):
        return value
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    return str(value)


# Observation-builder diagnostics copied verbatim into the trace. They are
# read-only: nothing downstream of the builder reads them back.
_LANE_CHANGE_DIAGNOSTIC_TRACE_KEYS = (
    "visual_lane_confidence",
    "visual_lane_frame_id",
    "visual_lane_timestamp_s",
    "visual_lane_is_fresh",
    "visual_lane_above_confidence_threshold",
    "visual_centreline_source",
    "visual_centreline_local_m",
    "visual_left_boundary_local_m",
    "visual_right_boundary_local_m",
    "visual_centreline_point_count",
    "corridor_component_count",
    "corridor_eligible_component_count",
    "corridor_selected_label",
    "corridor_selected_label_score",
    "corridor_runner_up_score",
    "corridor_score_margin",
    "corridor_selected_centroid_px",
    "corridor_runner_up_centroid_px",
    "corridor_valid_rows",
    "corridor_sample_rows",
    "corridor_width_px_rows",
    "corridor_confidence",
    "visual_map_sample_forward_m",
    "map_source_lateral_m",
    "map_target_lateral_m",
    "map_divider_lateral_m",
    "visual_centre_lateral_m",
    "visual_left_lateral_m",
    "visual_right_lateral_m",
    "visual_corridor_width_m",
    "visual_conflict_source",
    "visual_conflict_target",
    "visual_band_conflict",
    "visual_band_reason",
    "visual_band_valid_samples",
    "visual_band_samples",
)


_LANE_CHANGE_PLANNER_DIAGNOSTIC_KEYS = (
    "speed_limit_sources",
)


def _lidar_scan_record(scan):
    """Return the trace form of one RangeScan, with ranges rounded to millimetres.

    The trace keeps the raw beam order and the raw values: no clustering, no
    filtering, no ego-frame conversion. Beams without a return become null so
    that the JSON stays strict.
    """
    if scan is None:
        return None
    return {
        "timestamp_s": float(scan.timestamp),
        "beam_count": len(scan.ranges_m),
        "angle_min_rad": float(scan.angle_min_rad),
        "angle_increment_rad": float(scan.angle_increment_rad),
        "max_range_m": float(scan.max_range_m),
        "mount_forward_m": float(scan.mount_forward_m),
        "mount_left_m": float(scan.mount_left_m),
        "mount_up_m": float(scan.mount_up_m),
        "mount_yaw_rad": float(scan.mount_yaw_rad),
        # Half-up rounding, not Python's banker's rounding: the trace is a
        # measurement transcript and 1.2345 m must become 1235 mm.
        "range_mm": [
            math.floor(float(value) * 1000.0 + 0.5)
            if math.isfinite(float(value)) else None
            for value in scan.ranges_m
        ],
    }


#: Gate reason the bridge reports on the cycle the planner returns the lane
#: change completion. The same row also carries completed_lane_change_identity,
#: so the row is completion evidence, not a denial.
COMPLETION_HANDSHAKE_REASON = "change_completed_progress_feedback_pending"

#: Every value final_gate_result may take. "completed" is new in round 4; the
#: analyzer and the verifiers accept it explicitly instead of misreading it as
#: "denied".
GATE_RESULTS = ("accepted", "completed", "denied", "maintained", "not_requested")


def _reported_completion_matches(completion_identity, epoch, edge_key) -> bool:
    """True when this row's completion identity is the row's own edge identity.

    The handshake row is only completion evidence when the planner reported the
    completion of the very edge the row is about, in the current route epoch.
    Anything else (missing identity, another edge, another epoch, a malformed
    tuple) stays a plain denial and keeps every denial-based assertion honest.
    """
    if not isinstance(completion_identity, (list, tuple)) or len(completion_identity) != 2:
        return False
    reported_epoch, reported_edge = completion_identity
    if isinstance(reported_epoch, bool) or not isinstance(reported_epoch, int):
        return False
    if not isinstance(reported_edge, str) or not reported_edge:
        return False
    if isinstance(epoch, bool) or not isinstance(epoch, int):
        return False
    if not isinstance(edge_key, str) or not edge_key:
        return False
    return reported_epoch == epoch and reported_edge == edge_key


def _gate_result_label(*, gate_reason, planner_state, emergency_stop, builder_denial,
                       gate_epoch, gate_edge_key, completion_identity) -> str:
    """Classify one cycle for the trace's final_gate_result column.

    Order matters and is unchanged for every pre-existing value:

    1. "accepted"    - the gate accepted this exact edge;
    2. "maintained"  - the planner is executing/returning without a denial;
    3. "completed"   - the completion handshake of this row's own edge (new);
    4. "denied"      - a candidate edge was refused;
    5. "not_requested" - nothing was requested.

    Step 3 only fires on change_completed_progress_feedback_pending with a
    matching completed_lane_change_identity, so a completion row can no longer
    be counted as a denial by wait_before_boundary, while a row with a
    mismatched or missing identity still is.
    """
    if gate_reason == "planner_accepted_exact_edge":
        return "accepted"
    if planner_state in ("EXECUTING", "RETURNING") and not emergency_stop and builder_denial is None:
        return "maintained"
    if (gate_reason == COMPLETION_HANDSHAKE_REASON
            and _reported_completion_matches(completion_identity, gate_epoch, gate_edge_key)):
        return "completed"
    if gate_edge_key:
        return "denied"
    return "not_requested"


def _lane_change_trace_record(*, run_id, scenario_id, state, observation_diagnostics,
                              builder_denial, gate, path, command, planner_state,
                              completion_feedback, planner_world_path,
                              planner_change_identity, planner_lifecycle=None,
                              completion_identity=None, route_epoch_fallback=None,
                              imu_pitch_rad=None):
    """Build one per-cycle truth-to-final-gate diagnostic record."""
    lifecycle = planner_lifecycle if isinstance(planner_lifecycle, dict) else {}
    gate_reason = gate.get("reason") if isinstance(gate, dict) else None
    # The active route epoch is known even when no candidate edge is in the
    # local horizon (after a completion, for example), so it is never
    # inferred from the gate alone. Resolved here so the label and the row
    # compare the completion identity against exactly the same values.
    episode_epoch = (
        gate.get("route_epoch")
        if isinstance(gate, dict) and gate.get("route_epoch") is not None
        else (route_epoch_fallback
              if route_epoch_fallback is not None
              else observation_diagnostics.get("route_epoch"))
    )
    gate_edge_key = gate.get("edge_key") if isinstance(gate, dict) else None
    gate_result = _gate_result_label(
        gate_reason=gate_reason,
        planner_state=planner_state,
        emergency_stop=path.emergency_stop,
        builder_denial=builder_denial,
        gate_epoch=episode_epoch,
        gate_edge_key=gate_edge_key,
        completion_identity=completion_identity,
    )
    return _json_safe({
        "run_id": run_id,
        "scenario_id": scenario_id,
        "simulation_time_s": getattr(state, "timestamp", None),
        # Shadow attitude: recorded, never read. A fast stop pitches the body
        # and the single-layer lidar can then return ground, so the value is
        # kept next to the scan for later analysis (issue #31, item 4).
        "imu_pitch_rad": _json_safe(imu_pitch_rad),
        "ego_state_timestamp_s": getattr(state, "timestamp", None),
        "ego_position_xy_m": getattr(state, "position", None),
        "ego_heading_rad": getattr(state, "heading_rad", None),
        "ego_speed_mps": getattr(state, "speed_mps", None),
        # The active route epoch is known even when no candidate edge is in the
        # local horizon (after a completion, for example), so it is never
        # inferred from the gate alone.
        "route_epoch": episode_epoch,
        "from_waypoint_id": (gate.get("from_waypoint_id") if isinstance(gate, dict)
                             else observation_diagnostics.get("from_waypoint_id")),
        "to_waypoint_id": (gate.get("to_waypoint_id") if isinstance(gate, dict)
                           else observation_diagnostics.get("to_waypoint_id")),
        "boundary_permission_key": (gate.get("boundary_permission_key")
                                     if isinstance(gate, dict)
                                     else observation_diagnostics.get("boundary_permission_key")),
        "permission_range_m": (gate.get("permission_range_m") if isinstance(gate, dict)
                               else observation_diagnostics.get("permission_range_m")),
        "crossing_range_m": (gate.get("crossing_range_m") if isinstance(gate, dict)
                             else observation_diagnostics.get("crossing_range_m")),
        "execution_start_source_road_s_m": observation_diagnostics.get(
            "execution_start_source_road_s_m"
        ),
        "observation_timestamp_s": observation_diagnostics.get("observation_timestamp_s"),
        "observation_age_s": observation_diagnostics.get("observation_age_s"),
        "visual_lane_result_age_s": observation_diagnostics.get("visual_lane_result_age_s"),
        "perception_timestamp_s": observation_diagnostics.get("perception_timestamp_s"),
        "perception_age_s": observation_diagnostics.get("perception_age_s"),
        "perception_is_fresh": observation_diagnostics.get("perception_is_fresh"),
        "packet_source": observation_diagnostics.get("packet_source"),
        "packet_timestamp_s": observation_diagnostics.get("packet_timestamp_s"),
        "packet_sequence": observation_diagnostics.get("packet_sequence"),
        "packet_session_id": observation_diagnostics.get("packet_session_id"),
        "packet_age_s": observation_diagnostics.get("packet_age_s"),
        "packet_rejection_reason": observation_diagnostics.get("packet_rejection_reason"),
        "test_fault_injected": observation_diagnostics.get("test_fault_injected"),
        "coverage_valid": observation_diagnostics.get("coverage_valid", False),
        "expected_actor_ids": observation_diagnostics.get("expected_actor_ids", ()),
        "actor_ids": observation_diagnostics.get("actor_ids", ()),
        "scene_actor_ids": observation_diagnostics.get("scene_actor_ids", ()),
        "missing_actor_ids": observation_diagnostics.get("missing_actor_ids", ()),
        "unregistered_actor_ids": observation_diagnostics.get("unregistered_actor_ids", ()),
        "from_lane_id": observation_diagnostics.get("from_lane_id"),
        "to_lane_id": observation_diagnostics.get("to_lane_id"),
        "lane_pair": gate.get("lane_pair") if isinstance(gate, dict) else None,
        "direction": (observation_diagnostics.get("direction")
                      or (gate.get("direction") if isinstance(gate, dict) else None)),
        "side": (observation_diagnostics.get("side")
                 or (gate.get("side") if isinstance(gate, dict) else None)),
        "observed_source_road_s_m": observation_diagnostics.get("observed_source_road_s_m"),
        "lateral_offset_m": observation_diagnostics.get("lateral_offset_m"),
        "source_lane_tangent_rad": observation_diagnostics.get("source_lane_tangent_rad"),
        "target_lane_tangent_rad": observation_diagnostics.get("target_lane_tangent_rad"),
        "expected_heading_offset_rad": observation_diagnostics.get("expected_heading_offset_rad"),
        "ego_heading_error_rad": observation_diagnostics.get("ego_heading_error_rad"),
        "ego_source_left_offset_m": observation_diagnostics.get("ego_source_left_offset_m"),
        "visual_source_max_delta_m": observation_diagnostics.get("visual_source_max_delta_m"),
        "visual_target_max_delta_m": observation_diagnostics.get("visual_target_max_delta_m"),
        **{key: observation_diagnostics.get(key)
           for key in _LANE_CHANGE_DIAGNOSTIC_TRACE_KEYS},
        "observation_constructed": observation_diagnostics.get("observation_timestamp_s") is not None,
        "front_actor": observation_diagnostics.get("front_actor"),
        "front_gap_m": observation_diagnostics.get("front_gap_m"),
        "front_closing_speed_mps": observation_diagnostics.get("front_closing_speed_mps"),
        "front_ttc_s": observation_diagnostics.get("front_ttc_s"),
        "front_ttc_status": observation_diagnostics.get("front_ttc_status"),
        "rear_actor": observation_diagnostics.get("rear_actor"),
        "rear_gap_m": observation_diagnostics.get("rear_gap_m"),
        "rear_closing_speed_mps": observation_diagnostics.get("rear_closing_speed_mps"),
        "rear_ttc_s": observation_diagnostics.get("rear_ttc_s"),
        "rear_ttc_status": observation_diagnostics.get("rear_ttc_status"),
        "builder_denial_reason": builder_denial,
        "final_gate_result": gate_result,
        "final_gate_reason": gate_reason or observation_diagnostics.get("final_gate_reason"),
        "edge_key": gate_edge_key,
        "planner_state": planner_state,
        "lane_change_phase": lifecycle.get("phase"),
        "lane_change_hold_elapsed_s": lifecycle.get("hold_elapsed_s"),
        "lane_change_hold_reason": lifecycle.get("hold_reason"),
        "lane_change_recovery_count": lifecycle.get("recovery_count"),
        "lane_change_exit_decision": lifecycle.get("exit_decision"),
        "lane_change_aborted_identity": lifecycle.get("aborted_identity"),
        **{key: lifecycle.get(key) for key in _LANE_CHANGE_PLANNER_DIAGNOSTIC_KEYS},
        "completion_feedback": completion_feedback,
        # Set by the planner on the exact cycle it reports the completion, i.e.
        # one cycle before the bridge hands that completion to the navigation
        # advisor in completion_feedback.
        "completed_lane_change_identity": completion_identity,
        "active_lane_change_identity": planner_change_identity,
        "frozen_world_path_m": planner_world_path,
        "emergency_stop": path.emergency_stop,
        "planned_local_path_m": path.waypoints,
        "planned_path_timestamp_s": path.timestamp,
        "target_speed_mps": path.target_speed_mps,
        "steering": command.steering,
        "throttle": command.throttle,
        "brake": command.brake,
        "target_lane_obstacle_source": "Webots Supervisor world truth (simulation-only)",
        # Shadow-mode lidar: the raw scan of the control step, recorded only on
        # a cycle where the device produced a new sample. Nothing downstream of
        # this record reads it back.
        "lidar_scan": observation_diagnostics.get("lidar_scan"),
    })

DEFAULT_LANE_CHECKPOINT_PATH = PROJECT_ROOT / "checkpoints" / "lane_segmentation" / "best_model.pt"
DEFAULT_MULTITASK_CHECKPOINT_PATH = (
    PROJECT_ROOT / "checkpoints" / "road_perception" / "inference_fp32.pt"
)

DEFAULT_TRAFFIC_SIGN_WEIGHTS_PATH = PROJECT_ROOT / "data" / "gtsrb" / "traffic_sign_cnn.pt"


def _configured_lane_backend() -> str:
    """Return the lane backend selected for the Webots demo."""
    return os.environ.get("GROUP2_LANE_BACKEND", "multitask_corridor")


def _is_near_navigation_left_turn(instruction) -> bool:
    """Use tighter preview only when a typed LEFT turn is genuinely near."""
    if getattr(instruction, "status", None) not in ("NAVIGATING", "ARRIVAL_APPROACH"):
        return False
    for edge in getattr(instruction, "local_edges", ()):
        if getattr(edge, "edge_type", None) != "left":
            continue
        distance = getattr(edge, "distance_to_m", None)
        if distance is not None and math.isfinite(float(distance)) and 0.0 <= float(distance) <= 22.0:
            return True
    # Some waypoint exports expose only the first typed manoeuvre.
    distance = getattr(instruction, "distance_to_maneuver_m", None)
    return (
        getattr(instruction, "next_maneuver", None) == "left"
        and distance is not None and math.isfinite(float(distance))
        and 0.0 <= float(distance) <= 22.0
    )


def _configured_display_period_ms() -> int:
    value = os.environ.get("GROUP2_DISPLAY_PERIOD_MS", str(DISPLAY_PERIOD_MS))
    try:
        period = int(value)
    except ValueError as error:
        raise ValueError("GROUP2_DISPLAY_PERIOD_MS must be a positive integer") from error
    if period <= 0:
        raise ValueError("GROUP2_DISPLAY_PERIOD_MS must be a positive integer")
    return period


def _should_refresh_overlay(
    *, sim_time_s: float, frame_id: int,
    last_time_s: float, last_frame_id: int | None,
    period_s: float,
) -> bool:
    """Never redraw an unchanged camera frame, even in the 100 Hz loop."""
    if last_frame_id == frame_id or not math.isfinite(sim_time_s):
        return False
    if sim_time_s < last_time_s:  # Webots simulation was reset/rewound.
        return True
    return sim_time_s - last_time_s + 1e-9 >= period_s


def _acceleration_configuration(cuda_available: bool) -> tuple[str, bool]:
    """Return explicit YOLO device and DeepSORT GPU embedder choice.

    On Windows the YOLO and DeepSORT defaults can independently fall back
    to CPU. For the normal Webots demo auto uses the same CUDA adapter for
    both while retaining float32 detector/model precision. The user can
    force CPU to investigate VRAM contention or an older driver.
    """
    setting = os.environ.get("GROUP2_ACCELERATOR", "auto").strip().lower()
    if setting not in ("auto", "cpu", "cuda"):
        raise ValueError("GROUP2_ACCELERATOR must be auto, cpu or cuda")
    if setting == "cuda" and not cuda_available:
        raise RuntimeError("GROUP2_ACCELERATOR=cuda but torch.cuda is unavailable")
    use_cuda = cuda_available and setting != "cpu"
    return ("0" if use_cuda else "cpu", use_cuda)

DEFAULT_CUDA_INFERENCE_THREADS = 1
INFERENCE_THREADS_ENV = "GROUP2_INFERENCE_THREADS"


def _inference_thread_count(cuda_in_use: bool, value: str | None = None) -> int | None:
    """Return the torch CPU thread count to apply, or None to keep the default.

    Three controller processes run in the city scene and each one opened a
    full OpenMP thread pool for model work that already runs on the GPU: the
    python side measured 10.9 busy cores and the oversubscription cost about
    9% of simulation throughput. The models are GPU-bound, so one CPU thread
    per process changes no inference input or output.

    The decision follows the device the models really use, not the presence of
    a CUDA device. When the work runs on the CPU (no CUDA, an explicit
    GROUP2_ACCELERATOR=cpu, or a lane model pinned to the CPU) the default pool
    is kept, because there one thread would be up to 3.3x slower per lane frame
    and the oversubscription argument does not apply. A malformed value is still
    rejected: silently ignoring a typo would leave the oversubscription in place.
    """
    if value is not None and str(value).strip():
        try:
            threads = int(str(value).strip())
        except (TypeError, ValueError) as error:
            raise ValueError(
                f"{INFERENCE_THREADS_ENV} must be a positive integer, "
                f"received {value!r}"
            ) from error
        if threads <= 0:
            raise ValueError(
                f"{INFERENCE_THREADS_ENV} must be a positive integer, "
                f"received {value!r}"
            )
        selected = threads
    else:
        selected = DEFAULT_CUDA_INFERENCE_THREADS
    return selected if cuda_in_use else None


def _configure_inference_threads(torch_module=None, environ=None) -> int | None:
    """Apply the CPU thread cap and report the thread count in force.

    Returns the number of torch CPU threads actually configured, or None when
    the default pool was left alone.

    The cap follows the accelerator the models will really use, not merely the
    presence of a CUDA device: a CUDA host can be told to run on the CPU with
    GROUP2_ACCELERATOR=cpu, and GROUP2_LANE_DEVICE=cpu pins the lane model to
    the CPU even under auto. Both are documented switches, and in both the model
    work is CPU work, so capping the pool would only slow it down. The CUDA path
    is unchanged: it still applies one thread, and GROUP2_INFERENCE_THREADS
    still overrides the count there.
    """
    if torch_module is None:
        import torch as torch_module
    if environ is None:
        environ = os.environ
    cuda_available = bool(torch_module.cuda.is_available())
    # Reuse the validated switch: it rejects an unknown GROUP2_ACCELERATOR and
    # fails fast when cuda is requested without a CUDA device.
    _, use_cuda = _acceleration_configuration(cuda_available)
    lane_device = (environ.get("GROUP2_LANE_DEVICE") or "").strip().lower()
    cuda_in_use = use_cuda and lane_device != "cpu"
    threads = _inference_thread_count(cuda_in_use, environ.get(INFERENCE_THREADS_ENV))
    if threads is None:
        print(
            "[performance] inference CPU threads: default ",
            f"({torch_module.get_num_threads()}, CUDA not in use)",
            flush=True,
        )
        return None
    torch_module.set_num_threads(threads)
    effective = int(torch_module.get_num_threads())
    print(
        "[performance] inference CPU threads: ",
        effective,
        f"({INFERENCE_THREADS_ENV} override)" if threads != DEFAULT_CUDA_INFERENCE_THREADS else "(default)",
        flush=True,
    )
    return effective


def _configured_camera_period_ms(basic_timestep_ms: int) -> int:
    """Resolve the camera sampling period in whole basic time steps."""
    text = os.environ.get("GROUP2_CAMERA_PERIOD_MS")
    try:
        period_ms = CAMERA_PERIOD_MS if not text else int(text)
    except (TypeError, ValueError) as error:
        raise ValueError("GROUP2_CAMERA_PERIOD_MS must be an integer") from error
    if basic_timestep_ms <= 0:
        raise RuntimeError("Webots returned a non-positive basic time step")
    if period_ms <= 0 or period_ms % basic_timestep_ms != 0:
        raise ValueError(
            "camera period must be a positive multiple of the basic time step "
            f"({basic_timestep_ms} ms); received {period_ms} ms"
        )
    return period_ms


def _create_configured_lane_detector(*, backend: str | None = None):
    """Create the lane backend selected for the Webots demo."""

    if backend is None:
        backend = _configured_lane_backend()

    if backend == "classical":
        return create_lane_detector(
            backend="classical",
        )

    default_checkpoint = (
        DEFAULT_MULTITASK_CHECKPOINT_PATH
        if backend == "multitask_corridor"
        else DEFAULT_LANE_CHECKPOINT_PATH
    )
    checkpoint_path = Path(
        os.environ.get(
            "GROUP2_LANE_CHECKPOINT",
            str(default_checkpoint),
        )
    )
    device = os.environ.get("GROUP2_LANE_DEVICE") or None

    fallback_width_text = os.environ.get(
        "GROUP2_LANE_FALLBACK_WIDTH_M",
        "3.5",
    )

    try:
        fallback_lane_width_m = float(fallback_width_text)
    except ValueError as error:
        raise ValueError("GROUP2_LANE_FALLBACK_WIDTH_M must be a number") from error

    amp_value = os.environ.get("GROUP2_LANE_AMP", "0").strip()
    if amp_value not in ("0", "1"):
        raise ValueError("GROUP2_LANE_AMP must be 0 or 1")
    return create_lane_detector(
        backend=backend,
        checkpoint_path=checkpoint_path,
        device=device,
        fallback_lane_width_m=fallback_lane_width_m,
        use_cuda_amp=(amp_value == "1"),
    )


def _print_lane_detector_configuration(*, backend: str, detector) -> None:
    """Print the resolved lane backend and deep-model configuration."""
    print(f"Lane backend: {backend}")
    print(f"Lane detector: {type(detector).__name__}")

    if backend not in {"deep_learning", "multitask_corridor"}:
        return

    model = getattr(detector, "model", None)

    if model is None:
        print("Model: unavailable")
        return

    print(f"Model: {type(model).__name__}")
    print(f"Device: {getattr(model, 'device', 'unknown')}")
    print(f"Lane CUDA AMP FP16: {getattr(model, 'use_cuda_amp', False)}")
    print(f"Checkpoint: {getattr(model, 'checkpoint_path', 'unknown')}")


def _create_traffic_sign_pipeline() -> TrafficSignPipeline:
    """Create the existing project traffic-sign pipeline for the Webots demo.

    The simulator demo only wires together the existing perception interface;
    recognition logic remains inside ``group2_autonomy.perception``.
    """

    configured_weights = os.environ.get("GROUP2_TRAFFIC_SIGN_WEIGHTS")

    if configured_weights:
        weights_path = Path(configured_weights)

        if not weights_path.is_file():
            raise FileNotFoundError(f"GROUP2_TRAFFIC_SIGN_WEIGHTS does not exist: {weights_path}")
    else:
        weights_path = ensure_traffic_sign_weights(
            path=DEFAULT_TRAFFIC_SIGN_WEIGHTS_PATH,
        )

    device = os.environ.get("GROUP2_TRAFFIC_SIGN_DEVICE") or None

    classifier = GTSRBTrafficSignClassifier(
        weights_path,
        device=device,
    )
    detector = TrafficSignCandidateDetector(
        min_area_px=TRAFFIC_SIGN_MIN_AREA_PX,
    )
    recognizer = TrafficSignRecognizer(
        classifier,
        confidence_threshold=TRAFFIC_SIGN_CONFIDENCE_THRESHOLD,
    )

    print("Traffic-sign perception enabled")
    print(f"Traffic-sign weights: {weights_path}")
    print(f"Traffic-sign device: {classifier.device}")

    return TrafficSignPipeline(
        detector,
        recognizer,
    )


# ---------------------------------------------------------------------------
# GUI configuration
# ---------------------------------------------------------------------------

CAMERA_WINDOW_NAME = "Group 2 - Front Camera"
TELEMETRY_WINDOW_NAME = "Group 2 - Live Data"

CAMERA_DISPLAY_WIDTH = 560
# The header and legend occupy their own rows; never cover the camera pixels.
CAMERA_HEADER_HEIGHT = 68
CAMERA_NAV_HEADER_HEIGHT = 86
CAMERA_LEGEND_HEIGHT = 30
TELEMETRY_WIDTH = 460
#: Tall enough for the two normal-operation rows (confirmed road limit and the
#: binding reason) plus the existing telemetry lines.
TELEMETRY_HEIGHT = 620


def project_ground_point_to_pixel(
    point_xy: tuple[float, float],
    camera_info,
) -> tuple[int, int] | None:
    """Inverse of LaneDetector._pixel_to_local_ground().

    Local lane/planner coordinates:
      +x = forward
      +y = vehicle left

    Positive camera pitch means downward, matching lane.py.
    """

    if camera_info is None:
        return None

    required = (
        "width",
        "height",
        "horizontal_fov_rad",
        "vertical_fov_rad",
        "camera_height_m",
        "camera_pitch_rad",
    )

    if not all(key in camera_info for key in required):
        return None

    # Planner coordinates start at the vehicle origin; the projection model
    # starts at the camera optical centre. Undo the published forward offset so
    # this stays the exact inverse of LaneDetector._pixel_to_local_ground().
    forward_offset_m = camera_info.get("camera_forward_offset_m", 0.0)
    try:
        forward_offset_m = float(forward_offset_m)
    except (TypeError, ValueError):
        return None

    if not math.isfinite(forward_offset_m):
        return None

    forward_m = float(point_xy[0]) - forward_offset_m
    lateral_m = float(point_xy[1])

    if not math.isfinite(forward_m) or not math.isfinite(lateral_m):
        return None

    if forward_m <= 0.05:
        return None

    width = int(camera_info["width"])
    height = int(camera_info["height"])

    horizontal_fov = float(
        camera_info["horizontal_fov_rad"]
    )
    vertical_fov = float(
        camera_info["vertical_fov_rad"]
    )

    camera_height = float(
        camera_info["camera_height_m"]
    )
    pitch = float(
        camera_info["camera_pitch_rad"]
    )

    fx = width / (
        2.0 * math.tan(horizontal_fov / 2.0)
    )

    fy = height / (
        2.0 * math.tan(vertical_fov / 2.0)
    )

    cx = width / 2.0
    cy = height / 2.0

    cos_pitch = math.cos(pitch)
    sin_pitch = math.sin(pitch)

    # Vehicle ground vector relative to camera is:
    # (forward_m, lateral_m, -camera_height).
    # Rotate vehicle (forward, up) back to camera-ray coordinates.
    camera_forward = (
        cos_pitch * forward_m
        + sin_pitch * camera_height
    )

    camera_up = (
        sin_pitch * forward_m
        - cos_pitch * camera_height
    )

    if camera_forward <= 0.05:
        return None

    # lane.py:
    # ray_lateral = (cx - u) / fx
    # ray_up      = -(v - cy) / fy
    u = cx - fx * (
        lateral_m / camera_forward
    )

    v = cy - fy * (
        camera_up / camera_forward
    )

    if not math.isfinite(u) or not math.isfinite(v):
        return None

    u_i = round(u)
    v_i = round(v)

    if (
        0 <= u_i < width
        and 0 <= v_i < height
    ):
        return u_i, v_i

    return None


def _path_length_m(points) -> float:
    """Measured polyline length, not the configured navigation preview budget."""
    return sum(
        math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))
        for a, b in pairwise(points)
    )


def draw_waypoints(
    image: np.ndarray,
    waypoints,
    camera_info,
    colour: tuple[int, int, int],
    label: str,
) -> np.ndarray:
    """Draw local-ground waypoints on the camera image."""

    result = image.copy()

    projected = [
        pixel
        for waypoint in waypoints
        if (
            pixel := project_ground_point_to_pixel(
                waypoint,
                camera_info,
            )
        )
        is not None
    ]

    if len(projected) >= 2:
        points = np.asarray(
            projected,
            dtype=np.int32,
        ).reshape((-1, 1, 2))

        cv2.polylines(
            result,
            [points],
            isClosed=False,
            color=colour,
            thickness=3,
            lineType=cv2.LINE_AA,
        )

    for pixel in projected:
        cv2.circle(
            result,
            pixel,
            5,
            colour,
            -1,
            cv2.LINE_AA,
        )

    if projected:
        x, y = projected[
            min(1, len(projected) - 1)
        ]

        cv2.putText(
            result,
            label,
            (
                x + 8,
                max(20, y - 8),
            ),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.50,
            colour,
            2,
            cv2.LINE_AA,
        )

    return result


def draw_detections(
    image: np.ndarray,
    detections,
) -> np.ndarray:
    """Draw object detector/tracker output on the front-camera image."""

    result = image.copy()

    for detection in detections:
        x1, y1, x2, y2 = (
            detection.bounding_box
        )

        p1 = (
            round(x1),
            round(y1),
        )

        p2 = (
            round(x2),
            round(y2),
        )

        cv2.rectangle(
            result,
            p1,
            p2,
            (0, 0, 255),
            2,
        )

        distance = (
            f" {detection.distance_m:.1f}m"
            if detection.distance_m is not None
            else ""
        )

        track = (
            f" id={detection.tracking_id}"
            if detection.tracking_id is not None
            else ""
        )

        text = (
            f"{detection.class_name} "
            f"{detection.confidence:.2f}"
            f"{distance}"
            f"{track}"
        )

        cv2.putText(
            result,
            text,
            (
                p1[0],
                max(18, p1[1] - 6),
            ),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (0, 0, 255),
            1,
            cv2.LINE_AA,
        )

    return result


def draw_traffic_conditions(image: np.ndarray, traffic_conditions) -> np.ndarray:
    """Draw recognised traffic signs and their estimated distances."""

    result = image.copy()

    for condition in traffic_conditions:
        if condition.bounding_box is None:
            continue

        x1, y1, x2, y2 = condition.bounding_box
        p1 = (round(x1), round(y1))
        p2 = (round(x2), round(y2))

        cv2.rectangle(result, p1, p2, (0, 200, 255), 2)

        distance = f" {condition.distance_m:.1f}m" if condition.distance_m is not None else ""
        text = f"{condition.condition_type}:{condition.state} {condition.confidence:.2f}{distance}"

        cv2.putText(
            result,
            text,
            (p1[0], max(18, p1[1] - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (0, 200, 255),
            1,
            cv2.LINE_AA,
        )

    return result


def _display_available() -> bool:
    """Return whether an interactive display is likely available."""

    if sys.platform.startswith("linux"):
        return bool(
            os.environ.get("DISPLAY")
            or os.environ.get("WAYLAND_DISPLAY")
        )

    return True


def draw_camera_view(
    frame,
    lane_result,
    planned_path,
    detections,
    *,
    lane_confidence: float,
    speed_mps: float,
    traffic_conditions=(),
    hazard_detections=(),
    navigation_instruction=None,
) -> np.ndarray:
    """Build the front-camera presentation window."""

    image = cv2.cvtColor(
        frame.image,
        cv2.COLOR_RGB2BGR,
    )

    # Raw lane geometry = what perception really detected this frame.
    left_boundary = (
        lane_result.left_boundary
        if (
            lane_result is not None
            and lane_result.left_boundary
        )
        else ()
    )

    right_boundary = (
        lane_result.right_boundary
        if (
            lane_result is not None
            and lane_result.right_boundary
        )
        else ()
    )

    lane_waypoints = (
        lane_result.centreline
        if (
            lane_result is not None
            and lane_result.centreline
        )
        else ()
    )

    # Blue: detected left lane boundary.
    image = draw_waypoints(
        image,
        left_boundary,
        frame.camera_info,
        (255, 120, 0),
        "LEFT",
    )

    # Magenta: detected right lane boundary.
    image = draw_waypoints(
        image,
        right_boundary,
        frame.camera_info,
        (255, 0, 255),
        "RIGHT",
    )

    # Yellow: detected lane centreline.
    image = draw_waypoints(
        image,
        lane_waypoints,
        frame.camera_info,
        (0, 255, 255),
        "CENTER",
    )

    # Green: actual path given to controller.
    image = draw_waypoints(
        image,
        planned_path.waypoints,
        frame.camera_info,
        (0, 255, 0),
        "PATH",
    )

    # Red: object detector/tracker.
    image = draw_detections(
        image,
        detections,
    )
    for condition in traffic_conditions:
        if condition.condition_type == "unknown_sign" and condition.confidence == 0:
            continue
        if condition.bounding_box is not None:
            x1, y1, x2, y2 = map(round, condition.bounding_box)
            cv2.rectangle(image, (x1, y1), (x2, y2), (255, 255, 0), 2)
            cv2.putText(image, f"{condition.condition_type}: {condition.state}",
                        (max(0, x1), max(18, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.42, (255, 255, 0), 1)
    for hazard in hazard_detections:
        x1, y1, x2, y2 = map(round, hazard.bounding_box)
        cv2.rectangle(image, (x1, y1), (x2, y2), (0, 165, 255), 2)

    # Orange: traffic-sign recognition result.
    image = draw_traffic_conditions(image, traffic_conditions)

    original_h, original_w = image.shape[:2]

    display_h = int(
        original_h
        * CAMERA_DISPLAY_WIDTH
        / original_w
    )

    camera_pixels = cv2.resize(
        image,
        (
            CAMERA_DISPLAY_WIDTH,
            display_h,
        ),
        interpolation=cv2.INTER_AREA,
    )

    # Show *all* camera pixels below a separate HUD rather than painting a
    # header across the top of the frame. Elevated traffic lights and their
    # bounding boxes often appear in precisely that previously hidden area.
    header_height = (
        CAMERA_NAV_HEADER_HEIGHT
        if navigation_instruction is not None
        else CAMERA_HEADER_HEIGHT
    )
    camera_top = header_height + CAMERA_LEGEND_HEIGHT
    image = np.empty(
        (camera_top + display_h, CAMERA_DISPLAY_WIDTH, 3),
        dtype=np.uint8,
    )
    image[:header_height] = (28, 39, 61)
    image[header_height:camera_top] = (40, 48, 62)
    image[camera_top:] = camera_pixels

    # Header: the labels live outside the actual camera image.


    cv2.putText(
        image,
        "FRONT CAMERA",
        (14, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )

    cv2.putText(
        image,
        (
            f"Lane {lane_confidence:.2f}   "
            f"Speed {speed_mps:.2f}/{planned_path.target_speed_mps:.2f} m/s   "
            f"Objects {len(detections)}   Signs {len(traffic_conditions)}"
        ),
        (14, 49),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )

    if navigation_instruction is not None:
        # NAV is the raw local route prefix (up to the configured horizon).
        # PATH is what the planner actually sends to the controller. A pending
        # unapproved lane change deliberately shortens PATH before the edge.
        preview_m = _path_length_m(navigation_instruction.local_path_m)
        control_m = _path_length_m(planned_path.waypoints)
        cv2.putText(
            image,
            (f"NAV {preview_m:.1f} m / horizon {_configured_horizon_m():.0f} m"
             f"   CTRL PATH {control_m:.1f} m"),
            (14, 68),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.41,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )

    # Colour key is on its own strip, above the first camera image row.
    legend_y = header_height + 18

    legend_items = [
        ("LEFT", (255, 120, 0)),
        ("RIGHT", (255, 0, 255)),
        ("CENTER", (0, 255, 255)),
        ("PATH", (0, 255, 0)),
        ("OBJECT", (0, 0, 255)),
        ("SIGN", (0, 200, 255)),
    ]

    legend_x = 14

    for name, colour in legend_items:
        cv2.line(
            image,
            (
                legend_x,
                legend_y,
            ),
            (
                legend_x + 18,
                legend_y,
            ),
            colour,
            3,
            cv2.LINE_AA,
        )

        cv2.putText(
            image,
            name,
            (
                legend_x + 23,
                legend_y + 4,
            ),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.34,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        legend_x += 88

    return image


def create_telemetry_panel(
    *,
    frame_id: int,
    lane_confidence: float,
    waypoint_count: int,
    detection_count: int,
    nearest_object_distance: float | None,
    target_speed: float,
    speed: float,
    steering: float,
    throttle: float,
    brake: float,
    traffic_conditions=(),
    road_limit_kmh: float | None = None,
    limit_reason: str | None = None,
) -> np.ndarray:
    # Presentation-only code is isolated from planner, map and actuator logic.
    from telemetry_dashboard import draw_telemetry
    return draw_telemetry(
        frame_id=frame_id, lane_confidence=lane_confidence,
        waypoint_count=waypoint_count, detection_count=detection_count,
        nearest_object_distance=nearest_object_distance,
        target_speed=target_speed, speed=speed, steering=steering,
        throttle=throttle, brake=brake, traffic_conditions=traffic_conditions,
        road_limit_kmh=road_limit_kmh, limit_reason=limit_reason,
        width=TELEMETRY_WIDTH, height=TELEMETRY_HEIGHT,
    )


def _round_or_none(value, digits: int):
    """Round a diagnostic value, keeping None as None; keeps the logged targets comparable."""
    return None if value is None else round(float(value), digits)


def main() -> None:
    """Run the complete presentation-ready Webots demo."""

    # The promoted demo world declares controllerArgs ["vision_navigation", "demo"].
    # That explicit pair is the whole native entry: it supplies the authorisation and
    # the four accepted channels, the declared start profile, the dynamic road-limit
    # policy and the B4 signal layout. Worlds without the pair keep their contract.
    demo_entry.activate(sys.argv[1:])

    profiler = profiler_from_env("group2_demo")
    # Cap the CPU thread pool before any model is constructed: with CUDA the
    # models are GPU-bound and the pool only competes with the other two
    # controllers in the scene.
    _configure_inference_threads()
    record_controller_stage("group2_demo", "before_controller_import")
    from vehicle import Driver
    record_controller_stage("group2_demo", "after_controller_import")

    record_controller_stage("group2_demo", "before_driver_init")
    driver = Driver()
    record_controller_stage("group2_demo", "after_driver_init",
                            basic_timestep_ms=int(driver.getBasicTimeStep()))

    # The run mode is decided by one function per mode, shared with the offline tests. Each
    # opt-in needs its mode argument AND its authorisation variable; either alone refuses to
    # start. The junction mode is a third, separate path: it is never enabled implicitly.
    # The normal entry (vision_navigation) is the user-facing fourth path: the same accepted
    # control chain driven by a destination request instead of a frozen test route.
    vision_mode = vision_navigation_config.resolve_run_mode(sys.argv[1:])
    if vision_mode["vision_navigation"]:
        if vision_mode["error"] is not None:
            raise RuntimeError(vision_mode["error"])
        vision_navigation = True
        junction = False
        road_only = False
        navigation_enabled = False
    else:
        vision_navigation = False
        junction_mode = junction_config.resolve_run_mode(sys.argv[1:])
        if junction_mode["junction"]:
            if junction_mode["error"] is not None:
                raise RuntimeError(junction_mode["error"])
            junction = True
            road_only = False
            navigation_enabled = False
        else:
            junction = False
            run_mode = road_only_config.resolve_run_mode(sys.argv[1:])
            if run_mode["error"] is not None:
                raise RuntimeError(run_mode["error"])
            road_only = run_mode["road_only"]
            navigation_enabled = run_mode["navigation_enabled"]
    # Issue #49 item 5: the obstacle, LiDAR and traffic-light channels are only
    # built when an explicit integration switch asks for them. They extend the
    # accepted road-only / junction path strategy and never select
    # navigation_guidance, so map-first driving and the lane-change / overtaking
    # chain stay absent. An invalid switch refuses to start instead of guessing.
    try:
        integration = integration_config.resolve(
            os.environ, road_only=road_only, junction=junction,
            vision_navigation=vision_navigation)
    except integration_config.IntegrationConfigError as _integration_error:
        raise RuntimeError(str(_integration_error)) from _integration_error
    if vision_navigation:
        # The normal entry builds exactly the accepted channels and nothing else.
        # A test-only channel or a widened set refuses to start instead of being
        # silently ignored or silently enabled.
        expected_channels = set(vision_navigation_config.CHANNELS)
        actual_channels = {
            name for name, enabled in (
                ("objects", integration.objects),
                ("lidar", integration.lidar),
                ("lights", integration.traffic_lights),
                ("signs", integration.signs),
            ) if enabled
        }
        if actual_channels != expected_channels:
            raise RuntimeError(
                "vision_navigation requires exactly " + str(sorted(expected_channels))
                + " but got " + str(sorted(actual_channels)))
        for _name, _value in (
            ("GROUP2_ROAD_ONLY_VISION_LOSS", os.environ.get("GROUP2_ROAD_ONLY_VISION_LOSS")),
            ("GROUP2_ROAD_ONLY_REFERENCE", os.environ.get("GROUP2_ROAD_ONLY_REFERENCE")),
            ("GROUP2_ROAD_ONLY_CALIBRATION", os.environ.get("GROUP2_ROAD_ONLY_CALIBRATION")),
            ("GROUP2_SIM_TIMED_GREEN_FALLBACK",
             os.environ.get("GROUP2_SIM_TIMED_GREEN_FALLBACK")),
            ("GROUP2_SIM_LEFT_TURN_SIGNAL_EXEMPT",
             os.environ.get("GROUP2_SIM_LEFT_TURN_SIGNAL_EXEMPT")),
        ):
            if _value not in (None, "", "0"):
                raise RuntimeError(
                    f"vision_navigation never enables the test-only switch {_name}")
    # Default-off fault injection for the authorised road-only test. Constructed before
    # the loop so an invalid switch fails at start-up rather than mid-run. It only marks
    # the lane result unavailable; it cannot write a target speed or a control command.
    vision_loss_injector = road_only_faults.VisionLossInjector.from_environment(
        os.environ,
        road_only=road_only,
        max_age_s=road_only_config.ROAD_ONLY_MAX_AGE_S,
    )
    # Diagnostic-only controller-isolation reference. Default off; it replaces the real
    # model's lane result with the exact declared map lane and is never used for acceptance.
    map_reference_injector = road_only_reference.MapReferenceInjector.from_environment(
        os.environ, road_only=road_only)

    road_only_calibration_enabled = bool(
        road_only and road_only_calibration.enabled(os.environ))

    # Junction mode: one frozen route plan and one phase policy, built before the loop. This
    # is the demo's only junction-specific startup work; the route, the policy and the audit
    # record live in junction_runtime.py.
    junction_runtime_state = (
        junction_runtime.JunctionRuntime.from_environment(
            suppress_vision_on_reacquire=False,
            integration=integration.as_record())
        if junction else None
    )

    # Normal entry: the destination request state, the Robot Window bridge and the
    # accepted junction policy all live in one runtime. The planner receives it as
    # its junction_path_policy, so before GO the executed path is empty and after
    # GO the same accepted phase machine drives the same real perception chain.
    vision_navigation_state = None
    if vision_navigation:
        use_exit_selection = str(
            os.environ.get("GROUP2_VISION_NAV_BASE_GRAPH") or "").strip() != "1"
        vision_graph, vision_graph_source, vision_graph_sha = junction_plan.load_graph(
            exit_selection=use_exit_selection)
        vision_profile = start_profiles.resolve_profile(os.environ)
        vision_coverage = destination_coverage.load_profile_coverage(
            vision_graph_sha, vision_profile.id,
            path=destination_coverage.matrix_path_for_graph(vision_graph))
        vision_bridge = WebotsMapBridge(
            driver, vision_graph,
            vision_destination_catalog(vision_graph, coverage=vision_coverage,
                                     profile=vision_profile))
        vision_navigation_state = vision_navigation_runtime.VisionNavigationRuntime(
            vision_graph,
            graph_source=vision_graph_source,
            graph_sha256=vision_graph_sha,
            bridge=vision_bridge,
            request_path=os.environ.get(vision_navigation_config.REQUEST_ENV) or None,
            environ=os.environ,
        )
        record_controller_stage(
            "group2_demo", "vision_navigation_initialized",
            mode=vision_navigation_config.MODE_ARGUMENT,
            destinations=[item["id"] for item in
                          vision_destination_catalog(
                              vision_graph, coverage=vision_coverage)["destinations"]],
            start_profile=vision_profile.id,
            start_profile_label=vision_profile.label,
            start_pose=list(vision_profile.pose),
            start_lane_id=vision_profile.lane_id,
            coverage_state=("loaded" if vision_coverage else "missing_or_stale"),
            coverage_drive_verified=sum(
                1 for item in vision_coverage.values()
                if item.get("status") == "drive_verified"),
            graph_source=vision_graph_source,
            graph_sha256=vision_graph_sha,
            channels=integration.as_record(),
            request_path=str(vision_navigation_state.request_path or ""),
            disabled_features=list(vision_navigation_config.DISABLED_FEATURES),
        )

    # Per-cycle counts of what the optional channels produced and what Planning was
    # allowed to consume. Diagnostic only; the same numbers go into the frame record
    # so a run proves the switch, not just the code path.
    integration_observation = {
        "raw_detections": 0,
        "raw_traffic_conditions": 0,
        "consumed_detections": 0,
        "detections_stripped": False,
    }

    def _apply_integration_consumer(state, result):
        """Keep only the channels this run explicitly enabled.

        The detector also produces lamp boxes when only the traffic-light channel
        is on. The object channel is a separate switch, so when it is off the
        detections are removed here, before Planning: a light test can never turn
        an unrelated vehicle into an obstacle. The raw counts stay available for
        the evidence record.
        """
        adjusted, counts = integration_config.consume_perception(result, integration)
        integration_observation.update(counts)
        integration_observation["raw_traffic_conditions"] = len(result.traffic_conditions)
        return adjusted

    def _perception_result_adapter(state, result):
        if vision_navigation_state is not None:
            # Per-lane calibration only; no fault injection in the normal entry.
            result = vision_navigation_state.perception_adapter(state, result)
        elif junction_runtime_state is not None:
            # Lane calibration per expected lane, plus the default-off reacquire fault.
            result = junction_runtime_state.perception_adapter(state, result)
        elif map_reference_injector.enabled:
            # Exact synthetic reference (diagnostic) overrides every perception source.
            result = map_reference_injector.apply(state, result)
        else:
            if vision_loss_injector.enabled:
                result = vision_loss_injector.apply(state, result)
            # Do not calibrate an explicitly unavailable lane: the loss policy must see it.
            if road_only_calibration_enabled and not vision_loss_injector.active:
                result = road_only_calibration.apply(result)
        if integration.enabled:
            result = _apply_integration_consumer(state, result)
        return result
    # Enable side-by-side GUI layout only in the two test worlds.
    camera_period_ms = _configured_camera_period_ms(int(driver.getBasicTimeStep()))
    display_period_s = _configured_display_period_ms() / 1000.0

    lane_backend = _configured_lane_backend()
    lane_detector = _create_configured_lane_detector(
        backend=lane_backend,
    )
    _print_lane_detector_configuration(
        backend=lane_backend,
        detector=lane_detector,
    )

    # Camera extrinsics are measured, not guessed: camera_geometry.py records
    # the BmwX5 roof-slot mount and the Supervisor probe that measured it
    # (issue #29, run issue29-rootcause-20261022-a1). The height is the distance
    # to the road surface, and the forward offset converts the range model's
    # camera depth into the ego frame the planned path is expressed in.
    #
    # The lidar is a real sensor of this ego (world lines 7420-7424). It is
    # enabled only when the world declares the device, so the other worlds that
    # reuse this controller keep exactly their previous behaviour.
    if integration.lidar:
        # Item 5: the LiDAR is an explicit, separate switch. When it is on the
        # real device must exist; silently continuing without it would make the
        # run claim a fusion channel it never had.
        try:
            lidar_device = driver.getDevice(sensor_geometry.LIDAR_NAME)
        except (KeyError, TypeError):
            lidar_device = None
        if lidar_device is None:
            raise RuntimeError(
                f"{integration_config.LIDAR_ENV}=1 but {sensor_geometry.LIDAR_NAME} "
                "is not present in this world")
    elif road_only or junction:
        # Road-only / junction without the integration channels: the LiDAR is not
        # acquired at all. Its obstacle and fusion paths never run, so no range data
        # can influence the executed plan.
        lidar_device = None
    else:
        try:
            lidar_device = driver.getDevice(sensor_geometry.LIDAR_NAME)
        except (KeyError, TypeError):
            lidar_device = None
    lidar_enabled = lidar_device is not None

    adapter = WebotsAdapter(
        driver,
        camera_height_m=camera_geometry.CAMERA_HEIGHT_M,
        camera_pitch_rad=camera_geometry.CAMERA_PITCH_RAD,
        camera_forward_offset_m=camera_geometry.CAMERA_FORWARD_OFFSET_M,
        camera_period_ms=camera_period_ms,
        **(
            {
                "lidar_name": sensor_geometry.LIDAR_NAME,
                "lidar_period_ms": sensor_geometry.LIDAR_PERIOD_MS,
                "lidar_mount_forward_m": sensor_geometry.LIDAR_MOUNT_FORWARD_M,
                "lidar_mount_left_m": sensor_geometry.LIDAR_MOUNT_LEFT_M,
                "lidar_mount_up_m": sensor_geometry.LIDAR_MOUNT_UP_M,
                "lidar_mount_yaw_rad": sensor_geometry.LIDAR_MOUNT_YAW_RAD,
            }
            if lidar_enabled
            else {}
        ),
    )
    print(
        "[lidar] device=",
        sensor_geometry.LIDAR_NAME,
        "enabled=",
        lidar_enabled,
        "mount_forward_m=",
        sensor_geometry.LIDAR_MOUNT_FORWARD_M,
        "mount_up_m=",
        sensor_geometry.LIDAR_MOUNT_UP_M,
        "period_ms=",
        adapter.lidar_period_ms if lidar_enabled else None,
    )

    navigation_advisor = (
        NavigationAdvisor(driver)
        if navigation_enabled
        else None
    )

    # The city world supplies per-approach pole coordinates and the actual
    # authored zebra/stop-line geometry. Colour still comes from the camera.
    # Other worlds that do not request navigation retain the old pipeline.
    city_light_matcher = (
        CityTrafficLightMatcher.from_file()
        if (navigation_enabled or integration.traffic_lights) else None
    )
    # Acceptance-only real camera frames.  None in the normal entry.
    camera_capture_state = camera_capture.CameraCapture.from_env()
    # Explicitly opt-in simulation escape hatch, never part of production
    # perception or the reviewer P1 default driving behaviour.
    sim_timed_green_fallback = SimTimedGreenFallback(
        enabled=(
            navigation_enabled
            and os.environ.get("GROUP2_SIM_TIMED_GREEN_FALLBACK", "0") == "1"
        )
    )
    sim_left_turn_policy = SimLeftTurnSignalPolicy(
        enabled=(
            navigation_enabled
            and os.environ.get("GROUP2_SIM_LEFT_TURN_SIGNAL_EXEMPT", "0") == "1"
        )
    )
    print(
        "[sim-traffic-policy-config]",
        f"timed_green={int(sim_timed_green_fallback.enabled)}",
        f"left_exempt={int(sim_left_turn_policy.enabled)}",
        f"navigation={int(navigation_enabled)}",
        "source=Webots-only",
        flush=True,
    )
    if integration.enabled:
        # The integration channels restore the real decisions only. The simulated
        # green schedule / left-turn exemption are never enabled by them: waiting
        # time and a signal plan are not authorization to drive.
        if sim_timed_green_fallback.enabled or sim_left_turn_policy.enabled:
            raise RuntimeError(
                "integration channels must not enable the simulated green or left-turn exemption")
        print(
            "[integration-channels]",
            f"objects={int(integration.objects)}",
            f"lidar={int(integration.lidar)}",
            f"traffic_lights={int(integration.traffic_lights)}",
            f"signs={int(integration.signs)}",
            f"path_mode={'junction_test' if junction else 'road_only_test'}",
            "timed_green=0 left_exempt=0 navigation=0",
            flush=True,
        )
    if city_light_matcher is not None:
        # Verbose lamp projection diagnostics are opt-in; model outputs and
        # red/yellow/green safety decisions are unchanged.
        city_light_matcher.debug = os.environ.get("GROUP2_TRAFFIC_DEBUG", "0") == "1"

    import torch
    device_yolo, device_deepsort_gpu = _acceleration_configuration(
        torch.cuda.is_available()
    )
    print(
        "[performance] YOLO device=", device_yolo,
        "DeepSORT GPU embeddings=", device_deepsort_gpu,
        "CUDA name=", (torch.cuda.get_device_name(0) if device_deepsort_gpu else "N/A"),
    )
    if (road_only or junction or vision_navigation) and integration.enabled:
        # Item 5: explicit integration. The lane model plus only the requested
        # optional branches; the isolated factory above stays the default.
        perception_pipeline = build_integration_perception(
            lane_detector=lane_detector,
            enable_objects=integration.objects,
            enable_traffic_lights=integration.traffic_lights,
            enable_signs=integration.signs,
            model_name=os.environ.get("ELEC5308_YOLO_MODEL", "yolo26n.pt"),
            sign_source=os.environ.get("ELEC5308_SIGN_SOURCE", "hybrid"),
            confidence=OBJECT_CONFIDENCE_THRESHOLD,
            nms_iou=OBJECT_NMS_IOU_THRESHOLD,
            image_size=OBJECT_DETECTION_IMAGE_SIZE,
            min_detection_interval_s=OBJECT_DETECTION_INTERVAL_S,
            object_device=device_yolo,
            tracker_use_gpu=device_deepsort_gpu,
            traffic_light_distance_estimator=(
                None if city_light_matcher is not None
                else ElevatedTrafficLightDistanceEstimator()
            ),
            profiler=profiler,
        )
    elif road_only or junction:
        # Road-only / junction: the real lane model and nothing else. No YOLO, DeepSORT,
        # traffic-sign classifier, traffic-light processing, segmentation or stop-line
        # branch is built.
        perception_pipeline = build_road_only_perception(
            lane_detector=lane_detector,
            profiler=profiler,
        )
    else:
        perception_pipeline = build_a2_perception(
            lane_detector=lane_detector,
            model_name=os.environ.get("ELEC5308_YOLO_MODEL", "yolo26n.pt"),
            sign_source=os.environ.get("ELEC5308_SIGN_SOURCE", "hybrid"),
            confidence=OBJECT_CONFIDENCE_THRESHOLD,
            nms_iou=OBJECT_NMS_IOU_THRESHOLD,
            image_size=OBJECT_DETECTION_IMAGE_SIZE,
            min_detection_interval_s=OBJECT_DETECTION_INTERVAL_S,
            # The Webots city planner uses the road-model corridor, map stop line,
            # and independent traffic-light matcher. These baseline CPU-only
            # segmentation/white-stripe passes are not consumed by its decisions.
            # The standalone/offline perception factory keeps them by default.
            enable_segmentation=False,
            enable_stop_line=False,
            # DeepSORT runs MobileNet embeddings on CPU; don't embed lamp housings
            # when light colour and physical site IDs are already tracked apart.
            # Keep raw YOLO lamp/stop-sign detections fully available.
            track_road_users_only=True,
            object_device=device_yolo,
            tracker_use_gpu=device_deepsort_gpu,
            # On a navigation run the map matcher sets the actual stop-line range,
            # replacing the former arbitrary pole-minus-8m distance. Standalone
            # non-navigation runs retain the original bulb-height estimator.
            traffic_light_distance_estimator=(
                None if city_light_matcher is not None
                else ElevatedTrafficLightDistanceEstimator()
            ),
            profiler=profiler,
        )
    # The Webots demo samples real RGB crops when debugging traffic lights.
    # Diagnostics do not change recognition, confirmation or planned speed.
    if not road_only:
        perception_pipeline.traffic_light_processor.debug = (
            os.environ.get("GROUP2_TRAFFIC_DEBUG", "0") == "1"
        )
    # The full pipeline runs only when the camera produced a new image; other
    # control steps reuse the latest result with its original timestamp.
    perception = FrameGatedPerception(perception_pipeline)
    sign_pipeline = getattr(perception_pipeline, "traffic_sign_pipeline", None)
    sign_classifier_any = getattr(
        getattr(sign_pipeline, "recognizer", None), "classifier", None)
    if not road_only and not junction and not vision_navigation:
        sign_classifier = perception_pipeline.traffic_sign_pipeline.recognizer.classifier
    lane_model = getattr(lane_detector, "model", None)
    if road_only or junction or vision_navigation:
        # Road-only / junction / normal entry: state what was deliberately not
        # constructed. These modes never read attributes of components they did not build.
        record_controller_stage(
            "group2_demo", "road_only_perception_initialized",
            mode=(junction_config.MODE_ARGUMENT if junction
                  else (vision_navigation_config.MODE_ARGUMENT if vision_navigation
                        else road_only_config.MODE_ARGUMENT)),
            lane_backend=lane_backend,
            lane_detector_class=type(lane_detector).__name__,
            lane_checkpoint=str(getattr(lane_model, "checkpoint_path", "")),
            lane_model_loaded=bool(getattr(lane_model, "model", None) is not None),
            object_detector=(
                type(perception_pipeline.object_detector).__name__
                if perception_pipeline.object_detector is not None else "not_constructed"),
            object_tracker=(
                type(perception_pipeline.object_tracker).__name__
                if perception_pipeline.object_tracker is not None else "not_constructed"),
            traffic_sign_pipeline=(
                type(sign_pipeline).__name__
                if sign_pipeline is not None else "not_constructed"),
            traffic_sign_weights=(
                str(getattr(sign_classifier_any, "weights_path", ""))
                if sign_classifier_any is not None else None),
            traffic_sign_model_loaded=bool(
                getattr(sign_classifier_any, "model", None) is not None),
            speed_profile=(
                vision_navigation_state.speed_profile.id
                if vision_navigation_state is not None else None),
            road_speed_cap_mps=(
                vision_navigation_state.speed_profile.road_speed_cap_mps
                if vision_navigation_state is not None else None),
            traffic_lights=(
                "constructed" if perception_pipeline.enable_traffic_lights
                else "not_constructed"),
            city_light_matcher=(
                "constructed" if city_light_matcher is not None else "not_constructed"),
            segmentation="not_constructed",
            stop_line="not_constructed",
            lidar_enabled=bool(lidar_enabled),
            navigation_enabled=False,
            integration=integration.as_record(),
            obstacle_decisions_enabled=bool(integration.objects),
            traffic_light_decisions_enabled=bool(integration.traffic_lights),
            max_perception_age_s=road_only_config.ROAD_ONLY_MAX_AGE_S,
            camera_period_ms=camera_period_ms,
            basic_timestep_ms=int(driver.getBasicTimeStep()),
            vision_loss_injection_enabled=bool(vision_loss_injector.enabled),
            vision_loss_arm_after_s=vision_loss_injector.arm_after_s,
            vision_loss_min_speed_mps=vision_loss_injector.min_speed_mps,
            vision_loss_min_front_remaining_m=vision_loss_injector.min_front_remaining_m,
            reference_mode=(
                "map_straight_synthetic" if map_reference_injector.enabled else "real_model"),
            lane_calibration_enabled=road_only_calibration_enabled,
            lane_calibration_bias_m=(
                road_only_calibration.CORRIDOR_LATERAL_BIAS_M
                if road_only_calibration_enabled else None),
        )
    else:
        record_controller_stage(
            "group2_demo", "production_perception_initialized",
            lane_backend=lane_backend,
            lane_detector_class=type(lane_detector).__name__,
            lane_checkpoint=str(getattr(lane_model, "checkpoint_path", "")),
            lane_model_loaded=bool(getattr(lane_model, "model", None) is not None),
            object_detector_class=type(perception_pipeline.object_detector).__name__,
            object_model_path=os.environ.get("ELEC5308_YOLO_MODEL", "yolo26n.pt"),
            object_model_loaded=bool(
                getattr(perception_pipeline.object_detector, "model", None) is not None
            ),
            object_image_size=OBJECT_DETECTION_IMAGE_SIZE,
            traffic_sign_classifier_class=type(sign_classifier).__name__,
            traffic_sign_weights=str(getattr(sign_classifier, "weights_path", "")),
            traffic_sign_model_loaded=bool(getattr(sign_classifier, "model", None) is not None),
            object_tracker_class=(type(perception_pipeline.object_tracker).__name__
                                  if perception_pipeline.object_tracker is not None else None),
            camera_period_ms=camera_period_ms,
            basic_timestep_ms=int(driver.getBasicTimeStep()),
            perception_gated=isinstance(perception, FrameGatedPerception),
            max_perception_age_s=MAX_PERCEPTION_AGE_S,
            profiler_enabled=bool(getattr(profiler, "enabled", False)),
            lidar_enabled=lidar_enabled,
            lidar_name=sensor_geometry.LIDAR_NAME if lidar_enabled else None,
            lidar_period_ms=adapter.lidar_period_ms,
            lidar_mount_forward_m=(sensor_geometry.LIDAR_MOUNT_FORWARD_M
                                   if lidar_enabled else None),
            lidar_mount_up_m=(sensor_geometry.LIDAR_MOUNT_UP_M if lidar_enabled else None),
        )

    recording_path = os.environ.get("ELEC5308_RECORD_DIR")
    recorder = PerceptionRecorder(Path(recording_path)) if recording_path else None
    scoring_trace_path = os.environ.get("ELEC5308_SCORING_TRACE")
    scoring_trace = None
    if scoring_trace_path:
        try:
            scoring_trace = ScoringTraceRecorder(scoring_trace_path)
        except OSError as error:
            print(f"Scoring trace disabled after open error: {error}")

    trace_path_text = os.environ.get("LANE_CHANGE_TRACE_PATH")
    trace_file = None
    run_id = os.environ.get("LANE_CHANGE_RUN_ID") or f"run-{int(time.time())}"
    scenario_id = os.environ.get("LANE_CHANGE_SCENARIO_ID", "city-default")
    fault_config_path = (
        os.environ.get("LANE_CHANGE_TEST_FAULT_CONFIG")
        if os.environ.get("LANE_CHANGE_TEST_MODE") == "1"
        else None
    )
    if os.environ.get("LANE_CHANGE_TEST_FAULT_CONFIG") and fault_config_path is None:
        print("[lane-change-test] fault injection disabled; set LANE_CHANGE_TEST_MODE=1 explicitly")
    if trace_path_text:
        trace_path = Path(trace_path_text)
        trace_path.parent.mkdir(parents=True, exist_ok=True)
        # Exclusive creation prevents accidentally replacing prior evidence.
        trace_file = trace_path.open("x", encoding="utf-8", newline="\n")
        print(f"[lane-change-trace] writing {trace_path}")

    # The planner's perception age and road-only keywords come from one function for both modes.
    # The legacy mode returns the legacy age and no road-only keyword, so BasicPlanner keeps its
    # defaults. The road-only mode returns the road-only age and keywords. The age used here is
    # the one the log reports.
    if junction:
        planner_perception_age_s = junction_config.VISION_MAX_AGE_S
        planner_road_only_options = junction_config.planner_options(
            junction_runtime_state.policy)
    elif vision_navigation:
        # Same accepted vision validation, stop curve and no-fallback rules; the
        # policy is the normal-entry runtime, which holds until GO.
        planner_perception_age_s = 0.2
        planner_road_only_options = vision_navigation_config.planner_options(
            vision_navigation_state.boundary_cap)
        planner_road_only_options["junction_path_policy"] = vision_navigation_state
    else:
        planner_settings = road_only_config.planner_settings(road_only, MAX_PERCEPTION_AGE_S)
        planner_perception_age_s = planner_settings["perception_age_s"]
        planner_road_only_options = planner_settings["road_only_options"]
    planner = BasicPlanner(
        cruise_speed_mps=CRUISE_SPEED_MPS,
        minimum_speed_mps=MINIMUM_SPEED_MPS,
        fallback_speed_mps=FALLBACK_SPEED_MPS,
        min_lane_confidence=MIN_LANE_CONFIDENCE,
        slow_distance_m=OBSTACLE_SLOW_DISTANCE_M,
        obstacle_lane_margin_m=OBSTACLE_LANE_MARGIN_M,
        lidar_only_half_width_m=LIDAR_ONLY_SWEEP_HALF_WIDTH_M,
        radius_speed_floor_mps=RADIUS_SPEED_FLOOR_MPS,
        stop_sign_slow_distance_m=STOP_SLOW_DISTANCE_M,
        stop_sign_confirmation_s=STOP_SIGN_CONFIRMATION_S,
        speed_limit_increase_confirmation_s=SPEED_LIMIT_INCREASE_CONFIRMATION_S,
        prefer_navigation_route=navigation_enabled,
        max_perception_age_s=planner_perception_age_s,
        # Same comfort deceleration the traffic rules use. The envelope only
        # lowers the obstacle speed target, so it leaves the round-3 behaviour
        # untouched wherever no in-corridor obstacle exists.
        traffic_comfort_deceleration_mps2=TRAFFIC_COMFORT_DECELERATION_MPS2,
        traffic_stop_buffer_m=TRAFFIC_STOP_BUFFER_M,
        # Close-range amber is a dilemma-zone decision: if a new yellow
        # leaves insufficient *physical braking distance*, pass through
        # rather than full-stop inside the painted crossing. Red still stops.
        yellow_dilemma_zone_enabled=navigation_enabled,
        # A new amber is permissive ONLY in the final 4 m of front-bumper
        # clearance AND at <=0.5 s to the stop line; it cannot make a
        # 20 m approach cruise through a two-second amber into red.
        yellow_go_max_bumper_gap_m=4.0,
        yellow_go_max_time_to_line_s=0.5,
        obstacle_envelope_decel_mps2=TRAFFIC_COMFORT_DECELERATION_MPS2,
        # Issue #31: a degenerated plan (fewer than two points) is capped at
        # the lane-change exit speed instead of being trusted at cruise.
        degraded_path_speed_cap_mps=DEGRADED_PATH_SPEED_CAP_MPS,
        # Bumper-gap semantics: every obstacle stop / slow / hysteresis
        # comparison becomes a clearance. 3.6775 m is the front extent of the
        # BmwX5 collision-box union (BmwX5.proto), the same body model the
        # navigation bridge and the scenario geometry use (FRONT_SWEEP_M).
        front_overhang_m=FRONT_SWEEP_M,
        **planner_road_only_options,
    )
    # Bounded parking only.  The hook admits nothing outside an active parking
    # phase, and inside it admits only authored static cars whose actual
    # swept-body clearance is proven this cycle.  Kept as a post-construction
    # assignment so the planner-construction scanner in the wiring tests still
    # reads one plain keyword per line.
    planner.parking_obstacle_admission = (
        vision_navigation_state.parking_obstacle_admission
        if vision_navigation_state is not None else None)

    test_navigation_speed = None
    if navigation_enabled and os.environ.get("LANE_CHANGE_TEST_MODE") == "1":
        speed_text = os.environ.get("LANE_CHANGE_TEST_SPEED_MPS")
        if speed_text:
            try:
                test_navigation_speed = float(speed_text)
            except ValueError as error:
                raise RuntimeError("LANE_CHANGE_TEST_SPEED_MPS must be numeric") from error
    navigation_planner = (
        NavigationPlannerBridge(
            planner,
            **({"navigation_max_speed_mps": test_navigation_speed}
               if test_navigation_speed is not None else {}),
        )
        if navigation_enabled
        else planner
    )

    lane_change_observation_factory = None
    latest_lane_change_observation = {
        "value": None,
        "denial": None,
        "diagnostics": {},
    }
    if navigation_enabled and navigation_advisor is not None:
        lane_map = navigation_advisor.graph.get("lane_change_map", {})
        expected_actor_ids = tuple(lane_map.get("actor_defs", ()))
        truth_reader = WebotsTruthSnapshotReader(
            driver, expected_actor_ids,
            timestep_ms=int(driver.getBasicTimeStep()),
        )
        observation_builder = TargetLaneObservationBuilder(
            navigation_advisor.graph,
            map_valid=navigation_advisor.lane_change_map_valid,
            expected_actor_ids=expected_actor_ids,
        )
        last_lane_change_diagnostic = {"time": float("-inf"), "status": None}
        print(
            "[lane-change] map_valid=",
            navigation_advisor.lane_change_map_valid,
            "obstacle_source=Webots Supervisor world truth (simulation-only)",
            "registered_actors=",
            len(expected_actor_ids),
        )

        def make_lane_change_observation(state, frame, perception_result):
            # Drain the truth channel on every control step. The publisher runs
            # at the physics rate; leaving the receiver unread grows a backlog
            # that costs a JSON parse per queued packet on the first read.
            with profiler.stage("lane_change.truth_read"):
                snapshot = truth_reader.read(float(state.timestamp))
            active_request = navigation_planner.active_change_request
            active = active_request is not None
            request = active_request
            if request is None:
                instruction = navigation_planner.navigation_instruction
                edge = next(
                    (edge for edge in instruction.local_edges
                     if edge.edge_type in ("change_left", "change_right")),
                    None,
                )
                if edge is None:
                    return None
                request = {
                    "from_lane_id": edge.from_lane_id,
                    "to_lane_id": edge.to_lane_id,
                    "crossing_side": edge.crossing_side,
                    "type": edge.edge_type,
                    "distance_to_m": edge.distance_to_m,
                    "from_waypoint_id": edge.from_waypoint_id,
                    "to_waypoint_id": edge.to_waypoint_id,
                    "route_epoch": edge.route_epoch,
                    "edge_key": edge.edge_key,
                    "boundary_permission_key": edge.boundary_permission_key,
                    "permission_range_m": edge.permission_range_m,
                    "crossing_range_m": edge.crossing_range_m,
                    "direction": edge.direction,
                    "source_road_s_m": edge.source_road_s_m,
                }
            # Vision is only an advisory consistency check here. Never let a
            # reused camera result decide it beyond its own freshness limit.
            perception_age_s = float(state.timestamp) - float(perception_result.timestamp)
            lane_result_for_visual = perception_result.lane_result
            if (
                not math.isfinite(perception_age_s)
                or perception_age_s > MAX_LANE_CHANGE_VISUAL_AGE_S
            ):
                lane_result_for_visual = None
            corridor_diagnostics = getattr(lane_detector, "last_diagnostics", None)
            visual_evidence = {
                "frame_id": int(getattr(frame, "frame_id", -1)),
                "timestamp_s": float(perception_result.timestamp),
                "is_fresh": bool(perception_result.is_fresh),
                "corridor": (dict(corridor_diagnostics)
                             if isinstance(corridor_diagnostics, dict) else None),
            }
            with profiler.stage("lane_change.build"):
                built = observation_builder.build(
                    request,
                    state,
                    now_s=float(state.timestamp),
                    actor_snapshot=snapshot,
                    lane_result=lane_result_for_visual,
                    active_change=active,
                    visual_evidence=visual_evidence,
                )
            injected_observation, injected_fault = apply_lane_change_test_fault(
                built.observation,
                simulation_time_s=float(state.timestamp),
                edge_key=request.get("edge_key"),
                config_path=fault_config_path,
                planner_state=getattr(planner, "lane_change_state", None),
            )
            if isinstance(injected_fault, str) and injected_fault.startswith("fault_config_"):
                injected_observation = None
            observation_diagnostics = dict(built.diagnostics)
            observation_diagnostics["test_fault_injected"] = injected_fault
            observation_diagnostics["visual_lane_result_age_s"] = perception_age_s
            latest_lane_change_observation.update(
                value=injected_observation,
                denial=built.denial_reason,
                diagnostics=observation_diagnostics,
            )
            status = built.denial_reason or "qualified"
            if (status != last_lane_change_diagnostic["status"]
                    and float(state.timestamp) - last_lane_change_diagnostic["time"] >= 1.0):
                print("[lane-change]", status)
                last_lane_change_diagnostic.update(time=float(state.timestamp), status=status)
            return injected_observation

        lane_change_observation_factory = make_lane_change_observation

    # Overtaking integration, observation-only until a trusted lead-speed and
    # staged route coordinator are available. Never synthesize authorization.
    overtaking_planner = OvertakingPlanner() if navigation_enabled else None
    overtaking_lead_tracker = OvertakingLeadTracker() if navigation_enabled else None
    overtaking_last_diagnostic_s = float("-inf")
    overtaking_last_stage = None
    overtaking_lifecycle = OvertakingLifecycleCoordinator() if navigation_enabled else None
    if overtaking_planner is not None:
        print("[overtaking] observer connected; route requests disabled pending verified inputs")

    controller = BasicController(
        steering_gain=1.0,
        speed_gain=0.5,
        # Shorter Webots left-turn preview follows the inner bend instead of
        # cutting a large-radius path. Preview ramps back up on turn exit
        # rather than abruptly changing the steering target.
        left_turn_lookahead_distance_m=3.8 if navigation_enabled else None,
        left_turn_lookahead_speed_gain=0.08,
        lookahead_change_step_m=0.16,
    )
    if road_only or junction or vision_navigation:
        # Road-only / junction / normal entry: the planner applies the boundary to its
        # own target and returns that path, so the controller computes exactly once per
        # cycle from the target the log reports. No post-controller hook, no second call.
        control_hook = None
    else:
        control_hook = (
            lambda current_state, current_path, current_command:
                assist_verified_red_stop(
                    current_state, current_path, current_command,
                    speed_sources=planner.last_speed_limit_sources,
                    stop_buffer_m=TRAFFIC_STOP_BUFFER_M,
                )
            if city_light_matcher is not None else None
        )

    display_enabled = _display_available()
    # Diagnostic switch: legacy builds rendered the overlay even in batch mode,
    # so profiling the old behaviour needs it on without a real window.
    overlay_enabled = display_enabled or os.environ.get("GROUP2_FORCE_OVERLAY") == "1"
    display_initialised = False
    last_overlay_time_s = float("-inf")
    last_overlay_frame_id = None

    if not display_enabled:
        print(
            "Interactive preview disabled: "
            "no display detected"
        )

    print(
        "Group 2 closed-loop Webots demo started"
    )

    print(
        "Configuration:",
        f"cruise={CRUISE_SPEED_MPS:.1f} m/s,",
        f"minimum={MINIMUM_SPEED_MPS:.1f} m/s,",
        f"fallback={FALLBACK_SPEED_MPS:.1f} m/s,",
        f"radius_floor={RADIUS_SPEED_FLOOR_MPS:.1f} m/s,",
        f"obstacle_slow={OBSTACLE_SLOW_DISTANCE_M:.1f} m,",
        f"obstacle_lane_margin={OBSTACLE_LANE_MARGIN_M:.2f} m,",
        f"stop_slow={STOP_SLOW_DISTANCE_M:.1f} m,",
        f"stop_confirm={STOP_SIGN_CONFIRMATION_S:.2f} s,",
        f"speed_limit_raise_confirm={SPEED_LIMIT_INCREASE_CONFIRMATION_S:.2f} s,",
        f"min_lane_confidence={MIN_LANE_CONFIDENCE:.2f},",
        f"camera_period={camera_period_ms} ms,",
        f"display_period={display_period_s * 1000:.0f} ms,",
        f"object_image_size={OBJECT_DETECTION_IMAGE_SIZE},",
        f"max_perception_age={planner_perception_age_s:.2f} s,",
    )

    last_diagnostic_time = float(
        "-inf"
    )

    # Compare the raw classifier output with map association whenever an
    # existing RED latch remains close to the stop line. This is diagnostic
    # only: never use the scheduled colour as permission to drive.
    last_latched_signal_evidence_s = float("-inf")
    # Result of the last read-only diagnostic query, recorded in the trace so
    # a run can prove that logging did not change the matcher control state.
    last_diagnostic_read_only = None
    last_diagnostic_frame = None
    last_diagnostic_sim_s = None

    def traffic_snapshot(result):
        return [
            {
                "state": cond.state,
                "confidence": round(float(cond.confidence), 2),
                "fresh": bool(cond.is_fresh),
                "id": cond.signal_track_id,
                "candidate": cond.signal_candidate_id,
                "verified": cond.signal_map_verified,
                "lit_px": (
                    tuple(round(v, 1) for v in cond.signal_lit_pixel)
                    if cond.signal_lit_pixel is not None else None
                ),
                "bbox": (
                    tuple(round(v, 1) for v in cond.bounding_box)
                    if cond.bounding_box is not None else None
                ),
            }
            for cond in result.traffic_conditions
            if cond.condition_type in ("traffic_light", "traffic_signal")
        ]

    def map_traffic_with_latch_diagnostics(state, frame, raw_result):
        nonlocal last_latched_signal_evidence_s
        nonlocal last_diagnostic_read_only, last_diagnostic_frame
        nonlocal last_diagnostic_sim_s
        assert city_light_matcher is not None
        mapped_result = city_light_matcher.apply(state, frame, raw_result)
        # Both simulated escapes are navigation-only opt-ins and are refused for an
        # integration run. Guard the call as well as the switch: the junction /
        # road-only modes have no navigation instruction object to pass, and a
        # disabled escape must not dereference one.
        if sim_timed_green_fallback.enabled:
            mapped_result = sim_timed_green_fallback.apply(
                state, frame, raw_result, mapped_result, planner, city_light_matcher
            )
        if sim_left_turn_policy.enabled and navigation_enabled:
            mapped_result = sim_left_turn_policy.apply(
                state, mapped_result,
                navigation_planner.navigation_instruction,
                planner, city_light_matcher,
            )
        now = float(state.timestamp)
        if (
            planner._red_light_world_position is not None
            and now >= last_latched_signal_evidence_s + 1.5
            and raw_result.is_fresh
        ):
            anchor = planner._red_light_world_position
            heading = planner._red_light_heading
            remaining = (
                (anchor[0] - state.position[0]) * math.cos(heading)
                + (anchor[1] - state.position[1]) * math.sin(heading)
                if heading is not None else float("inf")
            )
            if 0.0 <= remaining <= 30.0:
                last_latched_signal_evidence_s = now
                phase = city_light_matcher.expected_approach_phase(state)
                # Explain WHY green was rejected, not just that map output
                # became UNKNOWN. Keep this offline diagnostic separate
                # from the authoritative perception -> Planner data path.
                # diagnose() is read-only; the snapshots below prove that the
                # query did not advance or reset a confirmation vote.
                before_state = city_light_matcher.control_state_snapshot()
                matcher_evidence = []
                for raw in raw_result.traffic_conditions:
                    if (
                        raw.condition_type not in ("traffic_light", "traffic_signal")
                        or raw.state.lower() not in ("red", "yellow", "green")
                    ):
                        continue
                    _, detail = city_light_matcher.diagnose(
                        state, frame, raw
                    )
                    projected, _ = city_light_matcher._candidate_geometry(
                        state, frame, raw
                    )
                    projected_sites = []
                    if projected is not None and raw.signal_lit_pixel is not None:
                        _, _, candidates = projected
                        lx, ly = raw.signal_lit_pixel
                        closest = sorted(
                            candidates,
                            key=lambda item: (
                                (item["pixel"][0] - lx) ** 2
                                + (item["pixel"][1] - ly) ** 2
                            ),
                        )[:5]
                        projected_sites = [
                            {
                                "site": item["site"]["name"],
                                "id": item["site"]["id"],
                                "head": (item.get("head") or {}).get("head_id"),
                                "eligible": item["eligible"],
                                "stop_forward_m": round(item["distance"], 2),
                                "projected_px": tuple(
                                    round(v, 1) for v in item["pixel"]
                                ),
                                "lit_error_px": (
                                    round(abs(item["pixel"][0] - lx), 1),
                                    round(abs(item["pixel"][1] - ly), 1),
                                ),
                            }
                            for item in closest
                        ]
                    matcher_evidence.append({
                        "raw_state": raw.state,
                        "reason": detail.get("reason"),
                        "matched_id": detail.get("map_id"),
                        "matched_head_id": detail.get("head_id"),
                        "nearest_id": detail.get("nearest_map_id"),
                        "lit_error_px": detail.get("lit_error_px"),
                        "projected_sites": projected_sites,
                    })
                after_state = city_light_matcher.control_state_snapshot()
                last_diagnostic_read_only = before_state == after_state
                last_diagnostic_frame = frame.frame_id
                last_diagnostic_sim_s = now
                print("[traffic-latch-evidence]", json.dumps({
                    "sim_s": round(now, 2),
                    "frame": frame.frame_id,
                    "ego_xy": tuple(round(v, 3) for v in state.position),
                    "ego_heading_rad": round(float(state.heading_rad), 4),
                    "latched_id": planner._red_light_signal_track_id,
                    "latched_candidate": planner._red_light_candidate_id,
                    "remaining_m": round(remaining, 2),
                    "phase_diagnostic": phase,
                    "raw_lights": traffic_snapshot(raw_result),
                    "mapped_lights": traffic_snapshot(mapped_result),
                    "matching_details": matcher_evidence,
                    "diagnostic_read_only": before_state == after_state,
                    "green_confirmation": city_light_matcher.green_confirmation_state(),
                }, separators=(",", ":"), allow_nan=False))
        return mapped_result

    # Most recent lidar sample in trace form. Reused until the device produces
    # a new one, so the trace shows exactly one record per lidar period.
    latest_lidar_record = None

    # Verbose lane-change evidence is still written at every step to the
    # optional trace file, but repetitive console gate JSON is sampled so the
    # meaningful STOP REASON and speed-cap diagnostics remain visible.
    last_gate_log_s = float("-inf")
    last_gate_log_signature = None
    first_step = True
    first_sensor_frame_logged = False
    # A new GO plans a new route epoch.  The accepted speed limit belongs to the road of
    # the previous task, so it is cleared when the epoch advances (never inherited).
    last_speed_limit_epoch = 0
    junction_start_validated = False
    junction_start_detail = None
    state = None
    try:
        while True:
            if first_step:
                record_controller_stage("group2_demo", "before_first_step")
            profiler.step_begin()
            step_block_start = time.perf_counter()
            step_result = driver.step()
            profiler.add("driver.step", time.perf_counter() - step_block_start)
            if first_step:
                record_controller_stage("group2_demo", "first_step_returned", result=step_result,
                                        simulation_time_s=float(driver.getTime()))
                first_step = False
            if step_result == -1:
                break
            step_start = time.perf_counter()
            completion_feedback = None

            if navigation_advisor is not None:
                with profiler.stage("navigation.update"):
                    nav_state = adapter.read_vehicle_state()
                    completion_feedback = navigation_planner.pop_completed_change_edge()
                    instruction = navigation_advisor.update(
                        nav_state,
                        completion_feedback,
                        navigation_planner.active_change_request,
                    )
                    navigation_planner.set_instruction(instruction)

            if navigation_advisor is not None:
                # Read-only stage monitor; Advisor already consumes trusted
                # bridge feedback in navigation.update above.
                execution_status = observe_overtaking_execution(
                    navigation_advisor,
                    completed_change_edge=completion_feedback,
                    active_change_edge=navigation_planner.active_change_request,
                )
                if execution_status.stage != overtaking_last_stage:
                    print("[overtaking-execution]", execution_status.stage,
                          execution_status.reason)
                    overtaking_last_stage = execution_status.stage

            if overtaking_lifecycle is not None:
                lifecycle = overtaking_lifecycle.update(
                    navigation_advisor, navigation_planner,
                    completed_change_edge=completion_feedback,
                )
                if lifecycle.blocked:
                    print("[overtaking-lifecycle] blocked:", lifecycle.reason)

            if navigation_advisor is not None:
                controller.set_left_turn_tracking(
                    _is_near_navigation_left_turn(
                        navigation_planner.navigation_instruction
                    )
                )

            if junction_runtime_state is not None:
                # The junction mode verifies that the ego really starts on the declared
                # route lane before it lets the policy issue any path, and polls the
                # operator request channel (STOP / route replacement) between cycles.
                if not junction_start_validated:
                    junction_start_detail = junction_runtime_state.validate_start(
                        adapter.read_vehicle_state())
                    junction_start_validated = True
                    record_controller_stage(
                        "group2_demo", "junction_start_validated",
                        **junction_start_detail)
                if state is not None:
                    junction_runtime_state.poll(state)
            if vision_navigation_state is not None and state is not None:
                # The Robot Window action and the headless request file both go
                # through handle_request, which validates the start, plans the
                # route and only then arms the accepted phase policy.
                vision_navigation_state.poll(state)
                _epoch = int(getattr(vision_navigation_state, "epoch", 0) or 0)
                if _epoch != last_speed_limit_epoch:
                    planner.reset_speed_limit_state()
                    last_speed_limit_epoch = _epoch
                    print("[speed-limit] state reset for route epoch", _epoch)

            # Do not let the previous cycle's source time or denial leak into
            # a cycle where the factory has no route edge or no receiver data.
            latest_lane_change_observation.update(
                value=None, denial=None, diagnostics={}
            )

            (
                frame,
                state,
                perception_result,
                path,
                command,
            ) = run_autonomy_step(
                adapter,
                perception,
                navigation_planner,
                controller,
                lane_change_observation_factory=lane_change_observation_factory,
                traffic_condition_adapter=(map_traffic_with_latch_diagnostics
                                           if city_light_matcher is not None else None),
                # Perception-consumer boundary for the default-off road-only fault test.
                perception_result_adapter=(
                    _perception_result_adapter
                    if (junction or integration.enabled or vision_loss_injector.enabled
                        or map_reference_injector.enabled
                        or road_only_calibration_enabled)
                    else None
                ),
                control_command_adapter=control_hook,
                # The same instance the perception pipeline was built with, so
                # the outer stages close around the nested perception stages.
                profiler=profiler,
            )
            if junction_runtime_state is not None:
                # Feed the completed cycle's hold state to the phase clock. Only a
                # legal traffic wait (fresh red/yellow, fresh in-path obstacle,
                # confirmed stop sign) pauses the driving-phase timer; a stale
                # channel, a vision failure or an operator STOP never does.
                junction_runtime_state.note_cycle(
                    state=state, path=path, planner=planner)
            if vision_navigation_state is not None:
                vision_navigation_state.note_cycle(
                    state=state, path=path, planner=planner)
            # One-cycle explanation of the speed the controller received.  Presentation
            # and evidence only: the value is derived from the planner's own records.
            speed_cycle = speed_control.summary(
                sources=getattr(planner, "last_speed_limit_sources", None),
                boundary=getattr(planner, "last_road_only_boundary", None),
                stop=getattr(planner, "last_road_only_stop", None),
                final_target_mps=path.target_speed_mps,
                actual_speed_mps=state.speed_mps,
                junction_cap_mps=getattr(
                    getattr(planner, "last_junction_decision", None),
                    "speed_cap_mps", None),
            )
            if camera_capture_state is not None and state is not None:
                camera_capture_state.maybe_save(
                    adapter.camera, float(state.timestamp), state=state,
                    planner=planner, vision_state=vision_navigation_state)
            # Red-light release is a safety-critical state transition. Log
            # it immediately rather than relying on 1 Hz diagnostics: the
            # planner's last_red_light_release is cleared on the next step.
            release = planner.last_red_light_release
            if release is not None:
                phase = (
                    city_light_matcher.expected_approach_phase(state)
                    if city_light_matcher is not None else None
                )
                print("[traffic-release]", json.dumps({
                    "time_s": round(float(state.timestamp), 3),
                    "speed_mps": round(float(state.speed_mps), 3),
                    "release": release,
                    "signals": [
                        {
                            "state": cond.state,
                            "map_id": cond.signal_track_id,
                            "candidate_id": cond.signal_candidate_id,
                            "verified": cond.signal_map_verified,
                            "distance_m": cond.distance_m,
                        }
                        for cond in perception_result.traffic_conditions
                        if cond.condition_type in ("traffic_light", "traffic_signal")
                    ],
                    # Controller schedule is diagnostics only, never a
                    # permission to drive or a reason to clear the latch.
                    "schedule_diagnostic": (
                        {
                            "site": phase.get("site"),
                            "expected": phase.get("expected_colour"),
                            "cross": phase.get("cross_colour"),
                        }
                        if phase is not None else None
                    ),
                    "target_speed_mps": path.target_speed_mps,
                    "brake": command.brake,
                }, separators=(",", ":"), allow_nan=False))
            if not first_sensor_frame_logged and frame is not None:
                camera_image = frame.image
                record_controller_stage(
                    "group2_demo", "first_camera_frame",
                    simulation_time_s=float(state.timestamp),
                    shape=list(camera_image.shape),
                    byte_count=int(camera_image.nbytes),
                )
                first_sensor_frame_logged = True

            if overtaking_planner is not None:
                # Fresh camera detections give a conservative diagnostic lead
                # estimate. This is not sufficient for route authorization.
                lead = overtaking_lead_tracker.update(
                    perception_result.detections,
                    now_s=float(state.timestamp),
                    ego_speed_mps=float(state.speed_mps),
                )
                overtaking_decision = overtaking_planner.update(
                    OvertakingInput(
                        time_s=float(state.timestamp),
                        ego_speed_mps=float(state.speed_mps),
                        lead_distance_m=lead.distance_m if lead else None,
                        lead_speed_mps=lead.speed_mps if lead else None,
                        lead_id=lead.lead_id if lead else None,
                        perception_valid=bool(lead and lead.speed_mps is not None),
                        outbound_route_authorized=False,
                        return_route_authorized=False,
                        outbound_observation=None,
                        return_observation=None,
                        outbound_change_completed=False,
                        return_change_completed=False,
                        lead_passed_with_clearance=False,
                    )
                )
                readiness = audit_overtaking_readiness(
                    advisor=navigation_advisor,
                    lead=lead,
                    # No verified production route or preflight lane observation
                    # exists yet. Never substitute the active route's observation.
                    target_observation=None,
                    route_candidate=None,
                    passing_clearance_verified=False,
                    now_s=float(state.timestamp),
                )
                if float(state.timestamp) - overtaking_last_diagnostic_s >= DIAGNOSTIC_INTERVAL_S:
                    print(
                        "[overtaking]",
                        overtaking_decision.phase.value,
                        overtaking_decision.action,
                        overtaking_decision.reason,
                        f"lead={lead.lead_id if lead else None}",
                        f"distance={lead.distance_m if lead else None}",
                        f"speed_est={lead.speed_mps if lead else None}",
                        "(route authorization disabled)",
                        "blockers=", ",".join(readiness.blockers),
                    )
                    overtaking_last_diagnostic_s = float(state.timestamp)

            gate = getattr(navigation_planner, "last_lane_change_gate", {})
            # Perception age is recorded every cycle, independent of whether a
            # lane-change observation was built, so freshness is auditable.
            if trace_file is not None:
                trace_diagnostics = dict(
                    latest_lane_change_observation.get("diagnostics", {})
                )
                trace_diagnostics["perception_timestamp_s"] = float(
                    perception_result.timestamp
                )
                trace_diagnostics["perception_age_s"] = (
                    float(state.timestamp) - float(perception_result.timestamp)
                )
                trace_diagnostics["perception_is_fresh"] = bool(
                    perception_result.is_fresh
                )
                # Shadow lidar serialization is only required for trace
                # recording; control and collision avoidance use their own
                # live inputs, never this diagnostic dictionary.
                if lidar_enabled:
                    scan = adapter.read_range_scan()
                    if scan is not None and (
                        latest_lidar_record is None
                        or float(scan.timestamp) != latest_lidar_record["timestamp_s"]
                    ):
                        latest_lidar_record = _lidar_scan_record(scan)
                trace_diagnostics["lidar_scan"] = latest_lidar_record
                trace_record = _lane_change_trace_record(
                    run_id=run_id,
                    scenario_id=scenario_id,
                    state=state,
                    imu_pitch_rad=_imu_pitch_rad(adapter),
                    observation_diagnostics=trace_diagnostics,
                    builder_denial=latest_lane_change_observation.get("denial"),
                    gate=gate,
                    path=path,
                    command=command,
                    planner_state=getattr(planner, "lane_change_state", None),
                    completion_feedback=completion_feedback,
                    planner_world_path=getattr(planner, "_lane_change_world_path", None),
                    planner_change_identity=getattr(planner, "_active_lane_change_identity", None),
                    completion_identity=getattr(planner, "completed_lane_change_identity", None),
                    route_epoch_fallback=getattr(
                        getattr(navigation_planner, "navigation_instruction", None),
                        "route_epoch", None,
                    ),
                    planner_lifecycle={
                        "phase": getattr(planner, "lane_change_phase", None),
                        "hold_elapsed_s": getattr(planner, "lane_change_hold_elapsed_s", None),
                        "hold_reason": getattr(planner, "lane_change_hold_reason", None),
                        "recovery_count": getattr(planner, "lane_change_recovery_count", None),
                        "exit_decision": getattr(planner, "lane_change_exit_decision", None),
                        "aborted_identity": getattr(planner, "aborted_lane_change_identity",
                                                      None),
                        "speed_limit_sources": getattr(planner, "last_speed_limit_sources",
                                                       None),
                    },
                )
                with profiler.stage("trace.write"):
                    trace_file.write(
                        json.dumps(_finite_json(trace_record), separators=(",", ":"),
                                   allow_nan=False) + "\n"
                    )
                    trace_file.flush()
            if gate and gate.get("edge_key"):
                observation = latest_lane_change_observation.get("value")
                permission_range = next(
                    (edge.permission_range_m for edge in navigation_planner.navigation_instruction.local_edges
                     if edge.edge_key == gate.get("edge_key")),
                    gate.get("permission_range_m"),
                )
                crossing_range = gate.get("crossing_range_m")
                observed_s = getattr(observation, "observed_source_road_s_m", None)
                interval_margin = None
                measured_range = (crossing_range if gate.get("planner_state") == "EXECUTING"
                                  else permission_range)
                if measured_range is not None and observed_s is not None:
                    interval_margin = min(observed_s - measured_range[0],
                                          measured_range[1] - observed_s)
                observed_at = getattr(observation, "observation_timestamp_s", None)
                gate_log = {
                    "simulation_time_s": float(state.timestamp),
                    "route_epoch": gate.get("route_epoch"),
                    "edge_key": gate.get("edge_key"),
                    "lane_pair": gate.get("lane_pair"),
                    "crossing_side": gate.get("side"),
                    "direction": gate.get("direction"),
                    "boundary_permission_key": gate.get("boundary_permission_key"),
                    "permission_range_m": gate.get("permission_range_m"),
                    "crossing_range_m": crossing_range,
                    "from_waypoint_id": gate.get("from_waypoint_id"),
                    "to_waypoint_id": gate.get("to_waypoint_id"),
                    "execution_start_source_road_s_m": latest_lane_change_observation.get(
                        "diagnostics", {}
                    ).get("execution_start_source_road_s_m"),
                    "source_road_s_m": gate.get("source_road_s_m"),
                    "pose_xy_m": state.position,
                    "heading_rad": state.heading_rad,
                    "speed_mps": state.speed_mps,
                    "distance_to_edge_m": gate.get("distance_to_edge_m"),
                    "modelled_front_boundary_clearance_m": (
                        float(gate["distance_to_edge_m"]) - FRONT_SWEEP_M
                        - LOCALIZATION_ERROR_M
                        if isinstance(gate.get("distance_to_edge_m"), (int, float))
                        else None
                    ),
                    "source_station_permission_margin_m": interval_margin,
                    "observation_timestamp_s": observed_at,
                    "observation_age_s": (float(state.timestamp) - observed_at
                                           if observed_at is not None else None),
                    "observation_denial": latest_lane_change_observation.get("denial"),
                    "test_fault_injected": latest_lane_change_observation.get(
                        "diagnostics", {}
                    ).get("test_fault_injected"),
                    "gate_reason": gate.get("reason"),
                    "execution_state": gate.get("planner_state"),
                    "target_speed_mps": path.target_speed_mps,
                    "steer": command.steering,
                    "throttle": command.throttle,
                    "brake": command.brake,
                    "planned_local_path_m": path.waypoints,
                    "planned_path_timestamp_s": path.timestamp,
                    "body_front_extent_m": FRONT_SWEEP_M,
                    "body_rear_extent_m": REAR_SWEEP_M,
                    "body_width_m": VEHICLE_BODY_WIDTH_M,
                    "localization_allowance_m": LOCALIZATION_ERROR_M,
                    "source_hold_margin_m": WAIT_CLEARANCE_M,
                    "target_lane_obstacle_source": "Webots Supervisor world truth (simulation-only)",
                }
                # The full waypoint list is preserved in the optional JSONL
                # trace, but does not belong in per-step console diagnostics.
                gate_log["planned_local_path_point_count"] = len(path.waypoints)
                gate_log.pop("planned_local_path_m", None)
                gate_signature = (
                    gate.get("planner_state"),
                    gate.get("reason"),
                    getattr(planner, "lane_change_phase", None),
                    getattr(planner, "lane_change_hold_reason", None),
                    path.emergency_stop,
                    path.target_speed_mps <= 0.01,
                )
                if (
                    gate_signature != last_gate_log_signature
                    or state.timestamp - last_gate_log_s >= 1.0
                ):
                    gate_log["planner_phase"] = getattr(planner, "lane_change_phase", None)
                    gate_log["planner_hold_reason"] = getattr(
                        planner, "lane_change_hold_reason", None
                    )
                    print("[lane-change-gate] " + json.dumps(
                        gate_log, separators=(",", ":"), allow_nan=False
                    ))
                    last_gate_log_s = float(state.timestamp)
                    last_gate_log_signature = gate_signature

            if recorder is not None:
                with profiler.stage("recorder.record"):
                    recorder.record(frame, perception_result,
                                    latency_ms=(time.perf_counter() - step_start) * 1000)

            if scoring_trace is not None:
                try:
                    trace_extra = {
                        "planner_target_speed_mps": float(path.target_speed_mps),
                        "planner_speed_sources": dict(
                            planner.last_speed_limit_sources or {}
                        ),
                        "red_light_latched": (
                            planner._red_light_world_position is not None
                        ),
                        "red_light_signal_track_id": (
                            planner._red_light_signal_track_id
                        ),
                        "red_light_candidate_id": planner._red_light_candidate_id,
                        "red_light_map_verified": planner._red_light_map_verified,
                        "red_light_map_stop_line_position_m": (
                            None if planner._red_light_map_stop_line_position is None
                            else list(planner._red_light_map_stop_line_position)
                        ),
                        "red_light_release": planner.last_red_light_release,
                        "red_light_hold": planner.last_red_light_hold,
                        "red_light_ignored": planner.last_red_light_ignored,
                        "green_confirmation": (
                            city_light_matcher.green_confirmation_state()
                            if city_light_matcher is not None else None
                        ),
                        "diagnostic": (
                            None if last_diagnostic_sim_s is None else {
                                "sim_s": round(last_diagnostic_sim_s, 3),
                                "frame": last_diagnostic_frame,
                                "read_only": last_diagnostic_read_only,
                            }
                        ),
                        "traffic_conditions": [
                            {
                                "condition_type": condition.condition_type,
                                "state": condition.state,
                                "confidence": float(condition.confidence),
                                "distance_m": (
                                    None if condition.distance_m is None
                                    else float(condition.distance_m)
                                ),
                                "signal_track_id": condition.signal_track_id,
                                "signal_head_id": condition.signal_head_id,
                                "signal_map_verified": condition.signal_map_verified,
                                "signal_candidate_id": condition.signal_candidate_id,
                                "signal_stop_line_position_m": (
                                    None if condition.signal_stop_line_position_m is None
                                    else list(condition.signal_stop_line_position_m)
                                ),
                                "is_fresh": condition.is_fresh,
                            }
                            for condition in perception_result.traffic_conditions
                        ],
                    }
                    scoring_trace.record(
                        state, path, command,
                        cycle_ms=(time.perf_counter() - step_start) * 1000,
                        extra=trace_extra,
                    )
                except (OSError, TypeError, ValueError, OverflowError) as error:
                    print(f"Scoring trace disabled after recording error: {error}")
                    try:
                        scoring_trace.close()
                    except OSError:
                        pass
                    finally:
                        scoring_trace = None

            lane_result = perception_result.lane_result
            lane_confidence = lane_result.confidence if lane_result is not None else 0.0
            detections = perception_result.detections
            traffic_conditions = perception_result.traffic_conditions

            valid_distances = [
                float(
                    detection.distance_m
                )
                for detection in detections
                if (
                    detection.distance_m
                    is not None
                    and math.isfinite(
                        float(
                            detection.distance_m
                        )
                    )
                    and float(
                        detection.distance_m
                    )
                    >= 0.0
                )
            ]

            nearest_object_distance = (
                min(valid_distances)
                if valid_distances
                else None
            )

            camera_view = None
            telemetry = None
            if overlay_enabled and _should_refresh_overlay(
                sim_time_s=float(state.timestamp),
                frame_id=int(frame.frame_id),
                last_time_s=last_overlay_time_s,
                last_frame_id=last_overlay_frame_id,
                period_s=display_period_s,
            ):
                # Only camera-fresh, rate-limited previews need expensive RGB
                # conversion, dozens of overlay paths, panels and imshow.
                last_overlay_time_s = float(state.timestamp)
                last_overlay_frame_id = int(frame.frame_id)
                with profiler.stage("render.overlay"):
                    camera_view = draw_camera_view(
                        frame,
                        lane_result,
                        path,
                        detections,
                        lane_confidence=lane_confidence,
                        speed_mps=state.speed_mps,
                        traffic_conditions=perception_result.traffic_conditions,
                        hazard_detections=perception_result.hazard_detections or (),
                        navigation_instruction=(
                            navigation_planner.navigation_instruction
                            if navigation_enabled else None
                        ),
                    )

                    telemetry = create_telemetry_panel(
                        frame_id=frame.frame_id,
                        lane_confidence=lane_confidence,
                        waypoint_count=len(
                            path.waypoints
                        ),
                        detection_count=len(
                            detections
                        ),
                        nearest_object_distance=(
                            nearest_object_distance
                        ),
                        target_speed=(
                            path.target_speed_mps
                        ),
                        speed=state.speed_mps,
                        steering=command.steering,
                        throttle=command.throttle,
                        brake=command.brake,
                        traffic_conditions=traffic_conditions,
                        road_limit_kmh=speed_cycle["confirmed_road_limit_kmh"],
                        limit_reason=speed_cycle["primary_reason"],
                    )

            if display_enabled and camera_view is not None and telemetry is not None:
                try:
                    # One readable desktop dashboard; never downsample to the
                    # World's legacy 200x150 Display (whose bytes are hashed by
                    # the safety-verified lane-change map).
                    from display_dashboard import compose_dashboard
                    dashboard = compose_dashboard(camera_view, telemetry)
                    if not display_initialised:
                        cv2.namedWindow("Group 2 | Camera + Telemetry", cv2.WINDOW_NORMAL)
                        cv2.resizeWindow(
                            "Group 2 | Camera + Telemetry",
                            dashboard.shape[1], dashboard.shape[0],
                        )
                        cv2.moveWindow("Group 2 | Camera + Telemetry", 20, 80)
                        display_initialised = True
                    cv2.imshow("Group 2 | Camera + Telemetry", dashboard)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
                except cv2.error as exc:
                    display_enabled = False
                    print("Interactive preview disabled: OpenCV GUI unavailable", exc)
                    try:
                        cv2.destroyAllWindows()
                    except cv2.error:
                        pass
                    display_initialised = False

            # Per-cycle, synchronous control record (diagnostic only, no control effect).
            # Written every cycle so a bounded run still yields the whole start-to-stop trace.
            _frame_record_path = os.environ.get("GROUP2_FRAME_TRACE")
            if _frame_record_path:
                # One manifest per trace folder: which file and interpreter actually ran this
                # controller, so a record can be tied to a code revision without guessing.
                _manifest_path = os.path.join(os.path.dirname(_frame_record_path),
                                              "run_manifest.json")
                if not os.path.exists(_manifest_path):
                    try:
                        with open(_manifest_path, "w", encoding="utf-8") as _manifest:
                            json.dump({
                                "run_id": run_id,
                                "controller_file": os.path.abspath(__file__),
                                "python_executable": sys.executable,
                                "controller_arguments": list(sys.argv[1:]),
                                "mode": ("junction" if junction
                                         else ("vision_navigation" if vision_navigation
                                               else ("road_only" if road_only else "legacy"))),
                                "road_only": bool(road_only),
                                "vision_navigation": bool(vision_navigation),
                                "junction": (
                                    junction_runtime_state.manifest()
                                    if junction_runtime_state is not None else None),
                                # Issue #49 item 5: which optional channels this run
                                # actually built. The path strategy is unchanged.
                                "integration": integration.as_record(),
                                "speed_profile": (
                                    vision_navigation_state.speed_profile.id
                                    if vision_navigation_state is not None else None),
                                "road_speed_cap_mps": (
                                    vision_navigation_state.speed_profile.road_speed_cap_mps
                                    if vision_navigation_state is not None else None),
                                "traffic_sign_model": {
                                    "pipeline": (type(sign_pipeline).__name__
                                                 if sign_pipeline is not None else None),
                                    "weights": str(getattr(
                                        sign_classifier_any, "weights_path", "")) or None,
                                    "loaded": bool(getattr(
                                        sign_classifier_any, "model", None) is not None),
                                    "source": os.environ.get(
                                        "ELEC5308_SIGN_SOURCE", "hybrid"),
                                },
                                "lidar_enabled": bool(lidar_enabled),
                                "city_light_matcher": bool(city_light_matcher is not None),
                                "sim_timed_green_fallback": bool(
                                    sim_timed_green_fallback.enabled),
                                "sim_left_turn_exemption": bool(sim_left_turn_policy.enabled),
                                "junction_start": junction_start_detail,
                                "boundary_cap_wired": getattr(
                                    planner, "road_only_boundary_cap_fn", None) is not None,
                                "perception_age_limit_s": planner.max_perception_age_s,
                                "reference_mode": (
                                    "map_straight_synthetic"
                                    if map_reference_injector.enabled else "real_model"),
                                "lane_calibration": {
                                    "enabled": road_only_calibration_enabled,
                                    "bias_m": (road_only_calibration.CORRIDOR_LATERAL_BIAS_M
                                               if road_only_calibration_enabled else None),
                                    "source": (road_only_calibration.CALIBRATION_SOURCE
                                               if road_only_calibration_enabled else None),
                                },
                                "vision_loss_injection": {
                                    "enabled": bool(vision_loss_injector.enabled),
                                    "arm_after_s": vision_loss_injector.arm_after_s,
                                    "min_speed_mps": vision_loss_injector.min_speed_mps,
                                    "min_front_remaining_m":
                                        vision_loss_injector.min_front_remaining_m,
                                },
                                "heading_convention": {
                                    "lane_heading_rad": road_only_config.TEST_LANE_HEADING_RAD,
                                    "heading_error": "wrap(vehicle_heading - lane_heading)",
                                    "lateral_error": "+left of lane centre",
                                },
                            }, _manifest, indent=1)
                            _manifest.flush()
                    except OSError:
                        pass
                try:
                    _boundary = getattr(planner, "last_road_only_boundary", None) or {}
                    _stop = getattr(planner, "last_road_only_stop", None) or {}
                    _reading = (
                        road_only_config.distance_reading(
                            float(state.position[1]),
                            road_only_config.TEST_LANE_START_Y_M,
                            road_only_config.TEST_LANE_LENGTH_M,
                        )
                        if road_only else None
                    )
                    # Heading and lane geometry are logged from independent sources: the
                    # vehicle's measured heading, the declared test-lane heading, and the
                    # anchored model centreline. Steering is not used as a heading proxy.
                    _world_path = (
                        getattr(planner, "_road_only_last_valid_world", None)
                        if (road_only or junction) else None
                    )
                    _model_heading_rad = None
                    if _world_path and len(_world_path) >= 2:
                        _mx = _world_path[1][0] - _world_path[0][0]
                        _my = _world_path[1][1] - _world_path[0][1]
                        if math.hypot(_mx, _my) > 1e-9:
                            _model_heading_rad = math.atan2(_my, _mx)
                    _model_lateral_m = (
                        road_only_config.path_lateral_offset_m(state.position, _world_path)
                        if (road_only or junction) else None
                    )
                    _record = {
                        "run_id": run_id,
                        "mode": ("junction" if junction
                                 else ("vision_navigation" if vision_navigation
                                       else ("road_only" if road_only else "legacy"))),
                        "t": round(float(state.timestamp), 3),
                        "frame": int(frame.frame_id),
                        "x": round(float(state.position[0]), 3),
                        "y": round(float(state.position[1]), 3),
                        "speed_mps": round(float(state.speed_mps), 3),
                        "steering": round(float(command.steering), 4),
                        "throttle": round(float(command.throttle), 4),
                        "brake": round(float(command.brake), 4),
                        "emergency_stop": bool(path.emergency_stop),
                        "final_target_mps": round(float(path.target_speed_mps), 4),
                        "planner_target_mps": _round_or_none(
                            _boundary.get("planner_target_mps"), 4),
                        "boundary_cap_mps": _round_or_none(
                            _boundary.get("boundary_cap_mps"), 4),
                        "reason": _boundary.get("reason"),
                        "reference_remaining_m": (
                            None if _reading is None
                            else round(float(_reading.reference_remaining_m), 4)
                        ),
                        "front_remaining_m": (
                            None if _reading is None
                            else round(float(_reading.front_remaining_m), 4)
                        ),
                        "front_extent_m": road_only_config.FRONT_EXTENT_M if road_only else None,
                        "stop_margin_m": road_only_config.STOP_MARGIN_M if road_only else None,
                        "decel_mps2": road_only_config.COMFORT_DECEL_MPS2 if road_only else None,
                        "control_delay_s": road_only_config.CONTROL_DELAY_S if road_only else None,
                        "vision_valid": _stop.get("vision_valid"),
                        "vision_target_mps": _stop.get("vision_target_mps"),
                        "path_forward_m": _stop.get("usable_forward_m"),
                        "path_source": getattr(planner, "last_path_source", None),
                        "perception_age_s": (
                            None if planner.last_perception_age_s is None
                            else round(float(planner.last_perception_age_s), 4)
                        ),
                        "waypoints": len(path.waypoints),
                        # Actual heading, declared lane heading and their normalised
                        # difference (+ = vehicle points left). The model heading is
                        # measured from the anchored centreline, not from steering.
                        "heading_rad": round(float(state.heading_rad), 5),
                        "lane_heading_rad": (
                            round(road_only_config.TEST_LANE_HEADING_RAD, 5)
                            if road_only else None
                        ),
                        "heading_error_rad": (
                            round(road_only_config.heading_error_rad(
                                float(state.heading_rad)), 5)
                            if road_only else None
                        ),
                        "model_heading_rad": (
                            None if _model_heading_rad is None
                            else round(road_only_config.normalize_angle(
                                _model_heading_rad), 5)
                        ),
                        "model_heading_error_rad": (
                            None if _model_heading_rad is None
                            else round(road_only_config.heading_error_rad(
                                float(state.heading_rad), _model_heading_rad), 5)
                        ),
                        # Lateral error: + = vehicle reference point left of the lane
                        # centre. lateral_error_m uses the declared lane centre;
                        # model_lateral_offset_m uses the anchored model centreline.
                        "lateral_error_m": (
                            round(road_only_config.lateral_error_m(
                                float(state.position[0])), 4)
                            if road_only else None
                        ),
                        "model_lateral_offset_m": (
                            None if _model_lateral_m is None
                            else round(float(_model_lateral_m), 4)
                        ),
                        "model_path_start": (
                            [round(float(_world_path[0][0]), 3),
                             round(float(_world_path[0][1]), 3)]
                            if _world_path else None
                        ),
                        "model_path_end": (
                            [round(float(_world_path[-1][0]), 3),
                             round(float(_world_path[-1][1]), 3)]
                            if _world_path else None
                        ),
                        "reference_source": (
                            "map_straight_synthetic" if map_reference_injector.enabled
                            else "real_model"),
                        "lane_calibration_applied": road_only_calibration_enabled,
                        "lane_calibration_bias_m": (
                            road_only_calibration.CORRIDOR_LATERAL_BIAS_M
                            if road_only_calibration_enabled else None),
                        "vision_fault_active": bool(vision_loss_injector.active),
                        "vision_fault_trigger_t_s": (
                            None if vision_loss_injector.triggered_at_s is None
                            else round(float(vision_loss_injector.triggered_at_s), 3)
                        ),
                        "vision_fault_held_reason": vision_loss_injector.held_reason,
                        "stop_cause": (
                            road_only_config.stop_cause(
                                emergency_stop=bool(path.emergency_stop),
                                perception_stale=bool(
                                    planner.last_perception_age_s is not None
                                    and planner.last_perception_age_s
                                    > planner.max_perception_age_s),
                                vision_valid=bool(_stop.get("vision_valid")),
                                boundary_reason=_boundary.get("reason"),
                                vision_fault_active=bool(vision_loss_injector.active),
                            )
                            if road_only else None
                        ),
                    }
                    # Speed-control evidence for every mode: the confirmed road limit,
                    # the pending raise, every cap and the single binding reason for the
                    # target the controller actually received.
                    _record["speed_control"] = speed_cycle
                    if junction_runtime_state is not None:
                        _record.update(junction_runtime_state.frame_record(
                            state=state, path=path, command=command))
                    if road_only or junction or vision_navigation:
                        # All three visual modes have the same pipeline, so all
                        # record the same lane/vision diagnostics. Keeping this out of the
                        # junction block is what makes a road-only stop explainable: which
                        # validity rule failed, with how many points and what confidence.
                        _record["vision_path_start"] = (
                            [round(float(_world_path[0][0]), 3),
                             round(float(_world_path[0][1]), 3)]
                            if _world_path else None)
                        _record["vision_path_end"] = (
                            [round(float(_world_path[-1][0]), 3),
                             round(float(_world_path[-1][1]), 3)]
                            if _world_path else None)
                        _record["vision_path_points"] = len(_world_path or ())
                        _record["lane_confidence"] = round(float(lane_confidence), 4)
                        _record["road_only_validity"] = getattr(
                            planner, "last_road_only_validity", None)
                        _record["lane_point_count"] = (
                            0 if lane_result is None else len(lane_result.centreline))
                        _record["lane_forward_range"] = (
                            None if lane_result is None or not lane_result.centreline
                            else [round(float(lane_result.centreline[0][0]), 3),
                                  round(float(lane_result.centreline[-1][0]), 3)])
                        _record["lane_lateral_range"] = (
                            None if lane_result is None or not lane_result.centreline
                            else [round(min(float(p[1]) for p in lane_result.centreline), 3),
                                  round(max(float(p[1]) for p in lane_result.centreline), 3)])
                        _record["executed_path_start"] = (
                            [round(float(path.waypoints[0][0]), 3),
                             round(float(path.waypoints[0][1]), 3)]
                            if path.waypoints else None)
                        _record["executed_path_end"] = (
                            [round(float(path.waypoints[-1][0]), 3),
                             round(float(path.waypoints[-1][1]), 3)]
                            if path.waypoints else None)
                        _record["executed_path_points"] = len(path.waypoints)
                    # Item 5 evidence: what the optional channels produced, what the
                    # planner consumed, and why the cycle was stopped. Diagnostic only.
                    if integration.enabled:
                        _limits = getattr(planner, "last_speed_limit_sources", None) or {}
                        _record["integration"] = {
                            "channels": integration.as_record(),
                            "lidar_enabled": bool(lidar_enabled),
                            "raw_detections": integration_observation["raw_detections"],
                            "consumed_detections": integration_observation["consumed_detections"],
                            "detections_stripped": integration_observation["detections_stripped"],
                            "traffic_conditions": [
                                {
                                    "condition_type": condition.condition_type,
                                    "state": condition.state,
                                    "confidence": round(float(condition.confidence), 4),
                                    "distance_m": (
                                        None if condition.distance_m is None
                                        else round(float(condition.distance_m), 3)),
                                    "signal_track_id": condition.signal_track_id,
                                    "signal_head_id": condition.signal_head_id,
                                    "signal_map_verified": bool(condition.signal_map_verified),
                                    "signal_candidate_id": condition.signal_candidate_id,
                                    "signal_stop_line_position_m": (
                                        None if condition.signal_stop_line_position_m is None
                                        else list(condition.signal_stop_line_position_m)),
                                    "is_fresh": bool(condition.is_fresh),
                                    "observed_at": (
                                        None if condition.observed_at is None
                                        else round(float(condition.observed_at), 3)),
                                }
                                for condition in perception_result.traffic_conditions
                                if condition.condition_type in ("traffic_light", "traffic_signal")
                            ],
                            "obstacle_nearest": getattr(planner, "last_obstacle_nearest", None),
                            "range_fusion": _limits.get("range_fusion") if lidar_enabled else None,
                            "hold": getattr(planner, "last_hold", None),
                            "red_light": {
                                "latched": getattr(planner, "_red_light_world_position", None)
                                is not None,
                                "track_id": getattr(planner, "_red_light_signal_track_id", None),
                                "candidate_id": getattr(planner, "_red_light_candidate_id", None),
                                "map_verified": bool(
                                    getattr(planner, "_red_light_map_verified", False)),
                                "age_s": _limits.get("red_light_age_s"),
                                "remaining_m": _limits.get("red_light_remaining_m"),
                                "map_stop_line_position_m": _limits.get(
                                    "red_light_map_stop_line_position_m"),
                                "map_stop_line_remaining_m": _limits.get(
                                    "red_light_map_stop_line_remaining_m"),
                                "release": getattr(planner, "last_red_light_release", None),
                                "hold": getattr(planner, "last_red_light_hold", None),
                                "ignored": getattr(planner, "last_red_light_ignored", None),
                            },
                            "green_confirmation": (
                                city_light_matcher.green_confirmation_state()
                                if city_light_matcher is not None else None),
                            "diagnostic": {
                                "sim_s": last_diagnostic_sim_s,
                                "frame": last_diagnostic_frame,
                                "read_only": last_diagnostic_read_only,
                            },
                            "speed_limits": _limits,
                            "perception": {
                                "timestamp_s": round(float(perception_result.timestamp), 3),
                                "age_s": round(
                                    float(state.timestamp) - float(perception_result.timestamp), 4),
                                "is_fresh": bool(perception_result.is_fresh),
                                "lane_confidence": round(float(lane_confidence), 4),
                                "detection_count": len(perception_result.detections),
                            },
                        }
                    if vision_navigation_state is not None:
                        # Normal-entry evidence: request results, route shape, the
                        # accepted phase machine and the per-cycle hold. The
                        # top-level aliases keep the existing trace readers
                        # (phase/connector) working for the normal entry too.
                        _vision_status = vision_navigation_state.status_record()
                        _record["driving_phase"] = _vision_status.get("phase")
                        _record["junction_id"] = _vision_status.get("junction_id")
                        _record["connector_id"] = _vision_status.get("connector_id")
                        _record["exit_lane_id"] = _vision_status.get("exit_lane_id")
                        _record["route_station_m"] = _vision_status.get("station_m")
                        _record["vision_navigation"] = {
                            **_vision_status,
                            "requests": list(vision_navigation_state.requests[-4:]),
                            "connector_occurrences": list(
                                vision_navigation_state.occurrences),
                            "legal_wait_total_s": round(
                                vision_navigation_state.legal_wait_total_s, 3),
                            "hold": dict(vision_navigation_state.last_hold),
                        }
                    with open(_frame_record_path, "a", encoding="utf-8") as _trace:
                        _trace.write(json.dumps(_finite_json(_record),
                                                 allow_nan=False) + "\n")
                        _trace.flush()
                except OSError:
                    pass

            if (
                state.timestamp
                - last_diagnostic_time
                >= DIAGNOSTIC_INTERVAL_S
            ):
                _diag_boundary = getattr(planner, "last_road_only_boundary", None) or {}
                _diag_stop = getattr(planner, "last_road_only_stop", None) or {}
                _diag_reading = (
                    road_only_config.distance_reading(
                        float(state.position[1]),
                        road_only_config.TEST_LANE_START_Y_M,
                        road_only_config.TEST_LANE_LENGTH_M,
                    )
                    if road_only else None
                )
                _diag_front_left = (
                    None if _diag_reading is None
                    else round(float(_diag_reading.front_remaining_m), 2)
                )
                _diag_path_forward = _diag_stop.get("usable_forward_m")
                _diag_path_forward = (
                    None if _diag_path_forward is None
                    else round(float(_diag_path_forward), 2)
                )
                _diag_age = (
                    None if planner.last_perception_age_s is None
                    else round(float(planner.last_perception_age_s), 3)
                )
                _diag_source = getattr(planner, "last_path_source", None)
                print(
                    "Diagnostics:",
                    f"frame={frame.frame_id}",
                    f"lane={lane_confidence:.2f}",
                    f"waypoints={len(path.waypoints)}",
                    f"detections={len(detections)}",
                    f"signs={len(traffic_conditions)}",
                    f"planner_target={_diag_boundary.get('planner_target_mps')}",
                    f"boundary_cap={_diag_boundary.get('boundary_cap_mps')}",
                    f"final_target={path.target_speed_mps:.3f} m/s",
                    f"reason={_diag_boundary.get('reason')}",
                    "road_limit_kmh="
                    f"{speed_cycle['confirmed_road_limit_kmh']}",
                    f"limit_reason={speed_cycle['primary_reason']}",
                    "pending_raise_kmh="
                    f"{speed_cycle['pending_raise_kmh']}",
                    f"speed={state.speed_mps:.2f} m/s",
                    f"steering={command.steering:.3f}",
                    f"throttle={command.throttle:.3f}",
                    f"brake={command.brake:.3f}",
                    f"pos=({state.position[0]:.2f},{state.position[1]:.2f})",
                    f"estop={path.emergency_stop}",
                    f"front_left={_diag_front_left}",
                    f"vision_valid={_diag_stop.get('vision_valid')}",
                    f"path_fwd={_diag_path_forward}",
                    f"path_source={_diag_source}",
                    f"age={_diag_age}",
                )

                if navigation_enabled:
                    nav = navigation_planner.navigation_instruction
                    if city_light_matcher is not None:
                        phase = city_light_matcher.expected_approach_phase(state)
                        if phase is not None:
                            print(
                                "[signal-phase-diagnostic]",
                                f"approach={phase['site']}",
                                f"distance_m={phase['distance_m']}",
                                f"expected={phase['expected_colour']}",
                                f"cross={phase['cross_colour']}",
                                "source=webots_controller_schedule_only",
                            )
                    print(
                        "[nav-debug]",
                        f"status={nav.status}",
                        f"local_points={len(nav.local_path_m)}",
                        f"nav_horizon_m={_configured_horizon_m():.1f}",
                        f"nav_preview_m={_path_length_m(nav.local_path_m):.1f}",
                        f"ctrl_path_m={_path_length_m(path.waypoints):.1f}",
                        f"next_maneuver={nav.next_maneuver}",
                        f"maneuver_distance={nav.distance_to_maneuver_m}",
                        f"turn_cap={navigation_planner.last_junction_turn_speed_cap_mps}",
                        f"change_state={planner.lane_change_state}",
                        f"gate={navigation_planner.last_lane_change_gate_reason}",
                        f"emergency={path.emergency_stop}",
                        f"speed_caps={planner.last_speed_limit_sources}",
                    )
                    # A green scene does not override an independent lane
                    # change HOLD or an obstacle rule. Expose the actual veto
                    # (and the red-light latch) so stationary demos are
                    # diagnosable without inferring a cause from the pixels.
                    if path.target_speed_mps <= 0.01:
                        caps = planner.last_speed_limit_sources
                        # Preserve the red latch while exposing why a genuine
                        # green has not resumed driving. A green in the camera
                        # is not proof of the ego approach's traffic phase.
                        green_signals = [
                            (
                                cond.state,
                                cond.signal_track_id,
                                cond.signal_map_verified,
                                cond.distance_m,
                            )
                            for cond in perception_result.traffic_conditions
                            if cond.condition_type in ("traffic_light", "traffic_signal")
                            and cond.state.lower() == "green"
                        ]
                        if caps.get("red_light_latched") and green_signals:
                            print(
                                "[green-stuck]",
                                f"green_signals={green_signals}",
                                f"latched_id={caps.get('red_light_signal_track_id')}",
                                f"latched_map_verified={caps.get('red_light_map_verified')}",
                                f"remaining_m={caps.get('red_light_remaining_m')}",
                                f"release={caps.get('red_light_release')}",
                                f"hold={caps.get('red_light_hold')}",
                                f"traffic_cap_mps={caps.get('traffic_mps')}",
                            )
                        reasons = []
                        if caps.get("lane_change_hold"):
                            reasons.append("lane_change_hold:" + str(caps.get("lane_change_hold_reason")))
                        if caps.get("perception_stale"):
                            reasons.append("stale_perception")
                        if caps.get("obstacles_mps", float("inf")) <= 0.01:
                            reasons.append("obstacle")
                        if caps.get("traffic_mps", float("inf")) <= 0.01:
                            reasons.append("traffic_rule")
                        if caps.get("red_light_latched"):
                            reasons.append("cached_red_signal")
                        if caps.get("stop_sign_latched"):
                            reasons.append("stop_sign")
                        # Distinguish a STOP requested by the navigation
                        # bridge from the BasicPlanner's source caps. This
                        # is essential during the one-tick route handover
                        # after lane-change completion: none of the raw
                        # curvature/traffic/obstacle caps need be zero.
                        gate_reason = navigation_planner.last_lane_change_gate_reason
                        if gate_reason:
                            reasons.append("nav_gate:" + str(gate_reason))
                        if path.emergency_stop and not caps.get("lane_change_hold"):
                            reasons.append("bridge_or_path_emergency")
                        if not path.waypoints:
                            reasons.append("empty_control_path")
                        if caps.get("curvature_mps", float("inf")) <= 0.01:
                            reasons.append("curvature")
                        print(
                            "[stop-reason]",
                            ",".join(reasons) if reasons else "navigation_or_other",
                            f"phase={caps.get('lane_change_phase')}",
                            f"gate={navigation_planner.last_lane_change_gate_reason}",
                            f"emergency={path.emergency_stop}",
                            f"nav_status={nav.status}",
                            f"nav_barrier={nav.progress_barrier_edge_key}",
                            f"completion={completion_feedback}",
                            f"ctrl_path_points={len(path.waypoints)}",
                        )

                for detection in detections:
                    distance = (
                        f"{detection.distance_m:.1f}m"
                        if (
                            detection.distance_m
                            is not None
                        )
                        else "unknown"
                    )
                    lateral = (
                        (
                            f"[{detection.lateral_bounds_m[0]:.1f},"
                            f" {detection.lateral_bounds_m[1]:.1f}]m"
                        )
                        if detection.lateral_bounds_m is not None
                        else "unknown"
                    )
                    track = str(detection.tracking_id) if detection.tracking_id is not None else "-"
                    print(
                        "  object:",
                        detection.class_name,
                        f"ID={track}",
                        f"conf="
                        f"{detection.confidence:.2f}",
                        f"distance={distance}",
                        f"lateral={lateral}",
                    )

                for condition in traffic_conditions:
                    distance = (
                        f"{condition.distance_m:.1f}m"
                        if condition.distance_m is not None
                        else "unknown"
                    )
                    print(
                        "  sign:",
                        f"type={condition.condition_type}",
                        f"state={condition.state}",
                        f"conf={condition.confidence:.2f}",
                        f"distance={distance}",
                    )

                last_diagnostic_time = (
                    state.timestamp
                )

            profiler.step_end(sim_time_s=float(state.timestamp))

    finally:
        if scoring_trace is not None:
            try:
                scoring_trace.close()
            except OSError as error:
                print(f"Scoring trace could not close cleanly: {error}")
        profiler.close(
            camera_period_ms=camera_period_ms,
            fresh_frames=getattr(perception, "fresh_frames", None),
            reused_steps=getattr(perception, "reused_steps", None),
            object_image_size=OBJECT_DETECTION_IMAGE_SIZE,
            max_perception_age_s=planner_perception_age_s,
        )
        if trace_file is not None:
            trace_file.close()
        if display_initialised:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass


if __name__ == "__main__":
    try:
        main()
    except BaseException:  # record the failure, then fail loudly
        # Webots does not reliably forward a controller traceback when it runs in
        # batch mode. GROUP2_CRASH_LOG is opt-in and is written only on failure, so
        # a launch failure is diagnosable instead of producing an empty world.
        _crash_log = os.environ.get("GROUP2_CRASH_LOG")
        if _crash_log:
            import traceback

            try:
                with open(_crash_log, "a", encoding="utf-8") as _handle:
                    traceback.print_exc(file=_handle)
            except OSError:
                pass
        raise
