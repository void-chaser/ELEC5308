"""Normal vision-navigation demo entry: mode, request schema and fixed channels.

This is the user-facing mode. It reuses the accepted road-only / junction
control chain and the item-5 channels, and it does not enable any test-only
behaviour: no synthetic map reference, no vision-loss injection, no
scene-arrangement supervisor, no timed-green fallback, no left-turn exemption.

The mode argument and the authorisation variable are both required; either one
alone refuses to start. It is mutually exclusive with the three test modes.
"""
from __future__ import annotations

import os
from dataclasses import dataclass

MODE_ARGUMENT = "vision_navigation"
AUTHORISATION_ENV = "GROUP2_VISION_NAV_AUTHORISED"
AUTHORISATION_VALUE = "1"
#: Headless equivalent of one Robot Window action. Same JSON schema and the same
#: handler as the window button; the launcher never needs it.
REQUEST_ENV = "GROUP2_VISION_NAV_REQUEST"
#: Opt-in parking-observation fault injection.  Both variables are required;
#: the normal launcher strips them and records the feature as disabled.
TEST_FAULTS_ENV = "GROUP2_VISION_NAV_TEST_FAULTS"
OCCUPANCY_FAULT_ENV = "GROUP2_VISION_NAV_OCCUPANCY_FAULT"
OCCUPANCY_FAULTS = ("none", "no_scan", "stale", "uncovered",
                    "lost_after_confirm")
#: Test-only override for exploring a plan_executable but not drive-verified
#: destination.  Requires TEST_FAULTS_ENV=1; the normal launcher strips it.
ALLOW_PLAN_ONLY_ENV = "GROUP2_VISION_NAV_ALLOW_PLAN_ONLY"

#: Channels this mode always builds.
#:
#: 'signs' is the real GTSRB classifier on the detector's sign boxes. It is part of the
#: normal entry because a recognised speed limit is a road rule: the planner keeps the
#: confirmed limit and lowers (or, after confirmation, raises) its target. The channel does
#: not enable any other test behaviour, and the same switch also feeds STOP / no-entry
#: classification, which keeps its existing safety rules (see README).
CHANNELS = ("objects", "lidar", "lights", "signs")
DISABLED_FEATURES = (
    "synthetic_map_reference",
    "vision_loss_injection",
    "obstacle_release_stimulus",
    "occupancy_fault_injection",
    "timed_green_fallback",
    "left_turn_signal_exemption",
)

REQUEST_KEYS = ("request_id", "action", "destination_id")
ACTION_NAVIGATE = "navigate"
ACTION_STOP = "stop"

#: Speed profile selector. 'dynamic' is the normal entry: the road limit is the confirmed
#: speed-limit sign (or cruise when none is confirmed) and the route-end boundary is a pure
#: stopping curve. 'capped_5' reproduces the accepted low-speed baseline exactly: the boundary
#: keeps the frozen 5 m/s ceiling and a recognised sign can therefore never raise the target
#: above it. Both profiles keep every other safety cap (curvature, obstacles, signals, STOP,
#: usable visual length, junction approach/traverse).
SPEED_PROFILE_ENV = "GROUP2_VISION_NAV_SPEED_PROFILE"
DEFAULT_SPEED_PROFILE = "dynamic"


@dataclass(frozen=True)
class SpeedProfile:
    """One declared road-limit policy for the normal entry."""

    id: str
    label: str
    #: None: no extra ceiling beyond the geometric stop curve and the planner's own limits.
    road_speed_cap_mps: float | None
    description: str


SPEED_PROFILES: dict[str, SpeedProfile] = {
    "dynamic": SpeedProfile(
        id="dynamic",
        label="Dynamic road limit (recognised speed signs)",
        road_speed_cap_mps=None,
        description=(
            "The confirmed speed-limit sign is the road limit; the target is the minimum of "
            "that limit, curvature, obstacles, signals, STOP, junction actions and the usable "
            "visual stopping length."),
    ),
    "capped_5": SpeedProfile(
        id="capped_5",
        label="Accepted 5 m/s regression profile",
        road_speed_cap_mps=5.0,
        description=(
            "Reproduces the accepted low-speed baseline: the route-end boundary keeps the "
            "frozen 5 m/s ceiling, so no sign can raise the target above 5 m/s."),
    ),
}
SPEED_PROFILE_IDS: tuple[str, ...] = tuple(SPEED_PROFILES)


def resolve_speed_profile(environ=None, default: str | None = None) -> SpeedProfile:
    """Return the declared profile; an unknown id refuses instead of defaulting silently.

    The start profile carries its own declaration, so opening the legacy world directly in
    Webots still selects the low-speed profile even when the launcher did not set the
    variable.  An explicit environment value always wins.
    """
    environ = os.environ if environ is None else environ
    requested = str(environ.get(SPEED_PROFILE_ENV) or default
                    or DEFAULT_SPEED_PROFILE).strip()
    profile = SPEED_PROFILES.get(requested)
    if profile is None:
        raise VisionNavigationConfigError(
            f"{SPEED_PROFILE_ENV} must be one of {sorted(SPEED_PROFILES)}, got {requested!r}")
    return profile


class VisionNavigationConfigError(ValueError):
    """Raised when the normal entry cannot start or a request is malformed."""


def _flag(environ, name: str) -> bool:
    raw = environ.get(name)
    if raw is None:
        return False
    text = str(raw).strip()
    if text not in ("0", "1"):
        raise VisionNavigationConfigError(f"{name} must be 0 or 1, got {raw!r}")
    return text == "1"


def resolve_run_mode(argv, environ=None) -> dict:
    args = list(argv)
    environ = os.environ if environ is None else environ
    vision = MODE_ARGUMENT in args
    road_only = "road_only_test" in args
    junction = "junction_test" in args
    navigation = "navigation_guidance" in args
    error = None
    if vision and environ.get(AUTHORISATION_ENV) != AUTHORISATION_VALUE:
        error = f"{MODE_ARGUMENT} needs {AUTHORISATION_ENV}=1 and the mode argument"
    elif vision and road_only:
        error = "vision_navigation and road_only_test are mutually exclusive"
    elif vision and junction:
        error = "vision_navigation and junction_test are mutually exclusive"
    elif vision and navigation:
        error = "vision_navigation and navigation_guidance are mutually exclusive"
    return {
        "vision_navigation": vision,
        "road_only": road_only,
        "junction": junction,
        "navigation_enabled": navigation and not (vision or road_only or junction),
        "error": error,
        "channels": list(CHANNELS),
        "authorised": bool(
            environ.get(AUTHORISATION_ENV) == AUTHORISATION_VALUE),
    }


def validate_request(payload) -> dict:
    """Validate one navigate/stop request; the UI and the file use this schema."""
    if not isinstance(payload, dict):
        raise VisionNavigationConfigError("request must be a JSON object")
    request_id = payload.get("request_id")
    if not isinstance(request_id, str) or not request_id:
        raise VisionNavigationConfigError("request needs a non-empty request_id")
    action = payload.get("action")
    if action not in (ACTION_NAVIGATE, ACTION_STOP):
        raise VisionNavigationConfigError("action must be navigate or stop")
    destination_id = payload.get("destination_id")
    if action == ACTION_NAVIGATE:
        if not isinstance(destination_id, str) or not destination_id:
            raise VisionNavigationConfigError("navigate needs a destination_id")
    else:
        destination_id = None
    return {
        "request_id": request_id,
        "action": action,
        "destination_id": destination_id,
    }


def planner_options(boundary_cap_fn) -> dict:
    """BasicPlanner keyword arguments for the normal entry.

    The accepted road-only vision validation, stop curve and no-fallback rules
    stay active, and the junction policy is this mode's own runtime.
    """
    return {
        "road_only_vision": True,
        "road_only_max_age_s": 0.2,
        "road_only_stop_decel_mps2": 1.5,
        "road_only_stop_margin_m": 2.0,
        "road_only_control_delay_s": 0.3,
        "road_only_min_forward_m": 10.0,
        "road_only_max_step_m": 0.5,
        "road_only_boundary_cap_fn": boundary_cap_fn,
    }
