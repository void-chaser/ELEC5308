"""Declared start profiles for the normal vision-navigation entry.

A start profile is a *world pose*, not a runtime teleport.  The launcher opens the
profile's derived world; the vehicle is braked there until the operator selects a
destination and presses GO.  The runtime checks at GO that the actual pose is in
the declared profile region and on the declared lane, so a world/profile mismatch
is refused instead of silently planning from the wrong place.

The original city-demo start is the only historical start found in the checked-in
worlds.  `city_default` is a derived world: only the ego translation/rotation
change, and the controller argument is the normal `vision_navigation` chain (not
the old `navigation_guidance` mode).
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path

WEBOTS = Path(__file__).resolve().parents[2]
START_PROFILE_ENV = "GROUP2_VISION_NAV_START_PROFILE"
DEFAULT_PROFILE = "vision_default"


@dataclass(frozen=True)
class StartProfile:
    """One declared starting pose and the world that places the vehicle there."""

    id: str
    label: str
    world: str
    pose: tuple[float, float, float]
    lane_id: str
    road_id: str
    description: str
    derived_from: str | None = None
    #: Road-limit policy used when the launcher does not set an explicit one.
    speed_profile: str = "dynamic"


PROFILES: dict[str, StartProfile] = {
    "vision_default": StartProfile(
        id="vision_default",
        label="Vision entry default start (G_V_C_1_2:F0, y=-300)",
        world="examples/webots_demo/worlds/group2_vision_navigation_b4.wbt",
        pose=(-1.75, -300.0, 1.5707963267948966),
        lane_id="G_V_C_1_2:F0",
        road_id="G_V_C_1_2",
        description=(
            "The accepted normal-entry start: northbound right-hand lane of "
            "G_V_C_1_2, facing +Y. The world is the versioned derived demo world "
            "with the accepted B4 F1 secondary signal head."),
        speed_profile="dynamic",
    ),
    "city_default": StartProfile(
        id="city_default",
        label="Original city-demo start (G_H_2_A_B:F0, x=-301.68)",
        world="examples/webots_demo/worlds/group2_vision_navigation_city_start.wbt",
        pose=(-301.68114796640856, -148.19999999925815, 0.0),
        lane_id="G_H_2_A_B:F0",
        road_id="G_H_2_A_B",
        description=(
            "The original group2_city_demo.wbt ego pose: eastbound right-hand "
            "lane of G_H_2_A_B, facing +X."),
        derived_from="examples/webots_demo/worlds/group2_city_demo_baseline.wbt",
    ),
}

#: Generated exit-selection probes are declared profiles too: their world is
#: produced on demand from the accepted base world by
#: prepare_exit_probe_worlds.py, and the runtime validates the same pose/lane
#: rule as for the two original profiles.
PROBE_CONFIG = WEBOTS / "config" / "junction_exit_selection_v2.json"
#: Acceptance-only configuration override, shared with junction_exit_graph.
#: The normal launcher strips it, so a probe configuration cannot leak into GO.
PROBE_CONFIG_ENV = "GROUP2_EXIT_SELECTION_CONFIG"


def _load_probe_profiles() -> dict[str, StartProfile]:
    rows: dict[str, StartProfile] = {}
    paths = [PROBE_CONFIG]
    override = os.environ.get(PROBE_CONFIG_ENV)
    if override and Path(override) != PROBE_CONFIG:
        paths.append(Path(override))
    probes: list[dict] = []
    for path in paths:
        try:
            config = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        probes.extend(config.get("probes", ()))
    for probe in probes:
        identity = str(probe.get("id") or "")
        pose = probe.get("start_pose")
        if not identity or not isinstance(pose, list) or len(pose) != 3:
            continue
        rows[identity] = StartProfile(
            id=identity,
            label=(f"Exit-selection probe {identity} on "
                   f"{probe.get('start_lane_id')}"),
            world=f"examples/webots_demo/worlds/group2_exit_probe_{identity}.wbt",
            pose=tuple(float(value) for value in pose),
            lane_id=str(probe.get("start_lane_id")),
            road_id=str(probe.get("start_road_id")),
            description=("Generated probe start for the released connector "
                         f"{probe.get('connector_id')}"),
            derived_from="examples/webots_demo/worlds/group2_road_only_test.wbt",
        )
    return rows


#: Generated probes are resolved like a declared profile but are not user-facing
#: start profiles: the accepted "two declared profiles" contract stays intact.
PROBE_PROFILES: dict[str, StartProfile] = _load_probe_profiles()

#: Kept separate from PROFILES so tests can iterate the declared identities.
PROFILE_IDS: tuple[str, ...] = tuple(PROFILES)
PROBE_PROFILE_IDS: tuple[str, ...] = tuple(PROBE_PROFILES)

#: A GO is accepted only when the actual pose is this close to the declared one.
START_POSE_TOLERANCE_M = 2.5
START_HEADING_TOLERANCE_DEG = 15.0


def resolve_profile(environ=None) -> StartProfile:
    """Return the declared (or generated probe) profile, defaulting explicitly."""
    environ = environ or {}
    requested = str(environ.get(START_PROFILE_ENV) or DEFAULT_PROFILE).strip()
    return (PROFILES.get(requested)
            or PROBE_PROFILES.get(requested)
            or PROFILES[DEFAULT_PROFILE])


def profile_speed_profile(profile: StartProfile) -> str:
    """Road-limit policy declared by a start profile."""
    return str(getattr(profile, "speed_profile", "dynamic") or "dynamic")


def requested_profile_id(environ=None) -> str:
    environ = environ or {}
    return str(environ.get(START_PROFILE_ENV) or DEFAULT_PROFILE).strip()


def profile_world(profile: StartProfile) -> Path:
    if getattr(profile, "derived_from", None) and profile.id.startswith("probe_"):
        # Probe worlds are generated per run under the evidence directory.
        return Path(profile.world)
    return WEBOTS / profile.world.replace("examples/webots_demo/", "")


def world_path(profile_id: str) -> Path:
    return profile_world(PROFILES[profile_id])