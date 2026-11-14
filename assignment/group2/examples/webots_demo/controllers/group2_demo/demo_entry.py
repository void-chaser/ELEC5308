"""Native world entry for the normal city demo.

Opening `examples/webots_demo/worlds/group2_city_demo.wbt` in Webots and pressing
Play must be enough: no launcher script and no hand-set environment variable.
The promoted demo world therefore declares

    controller "group2_demo"
    controllerArgs [
      "vision_navigation"
      "demo"
    ]

and this module turns that explicit pair into the formal demo configuration.
The pair is the whole authorisation: a world that carries only
`"vision_navigation"` keeps the previous contract and still needs
`GROUP2_VISION_NAV_AUTHORISED=1`. Nothing here is enabled by a bare mode
argument, and every test-only switch is refused instead of being ignored.

The configuration is not duplicated: the channel names come from
`integration_config`, the mode/authorisation/speed-profile names come from
`vision_navigation_config`, and the start profile comes from
`start_profiles`. `launch_vision_navigation.py` imports the same values, so the
script and a direct open cannot drift apart.
"""
from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

if __package__:
    from . import integration_config, start_profiles, vision_navigation_config
else:
    import integration_config
    import start_profiles
    import vision_navigation_config

#: Controller argument that selects this entry.  It is only honoured together
#: with the normal-entry mode argument.
ENTRY_ARGUMENT = "demo"

WEBOTS = Path(__file__).resolve().parents[2]
#: The world that declares the pair above.  Used to explain the entry in logs.
DEMO_WORLD_NAME = "group2_city_demo.wbt"

#: Declared start pose and road-limit policy of the native entry.  The B4 world
#: starts at the vision_default pose, so a GO is validated against this profile.
START_PROFILE = start_profiles.DEFAULT_PROFILE
SPEED_PROFILE = vision_navigation_config.DEFAULT_SPEED_PROFILE

#: The matcher layout for the promoted world.  It lists TL_B4_W as one logical
#: signal with two physical heads, matching the B4 world the demo was promoted
#: from.  The world's meta declared this file; the promoted world is the same
#: geometry, so the same layout applies.
DEMO_LAYOUT = (
    WEBOTS
    / "controllers"
    / "city_traffic_lights"
    / "traffic_light_positions_vision_navigation.json"
)

LAYOUT_ENV = "CITY_TRAFFIC_LAYOUT"

#: Authorisation and the four accepted channels.  Exactly the same values the
#: launcher used to build, now shared by both entries.
AUTHORISATION_ENVIRONMENT = {
    vision_navigation_config.AUTHORISATION_ENV: vision_navigation_config.AUTHORISATION_VALUE,
}
CHANNEL_ENVIRONMENT = {
    integration_config.OBJECTS_ENV: "1",
    integration_config.LIDAR_ENV: "1",
    integration_config.LIGHTS_ENV: "1",
    integration_config.SIGNS_ENV: "1",
}
ENVIRONMENT = {**AUTHORISATION_ENVIRONMENT, **CHANNEL_ENVIRONMENT}

#: Test-only or diagnostic switches that would change what the demo proves.
#: A non-empty, non-zero value refuses the entry; it is never silently dropped.
FORBIDDEN_ENVIRONMENT = (
    "GROUP2_ROAD_ONLY_AUTHORISED",
    "GROUP2_ROAD_ONLY_VISION_LOSS",
    "GROUP2_ROAD_ONLY_VISION_LOSS_ARM_AFTER_S",
    "GROUP2_ROAD_ONLY_VISION_LOSS_MIN_SPEED_MPS",
    "GROUP2_ROAD_ONLY_VISION_LOSS_MIN_FRONT_M",
    "GROUP2_ROAD_ONLY_REFERENCE",
    "GROUP2_ROAD_ONLY_CALIBRATION",
    "GROUP2_JUNCTION_AUTHORISED",
    "GROUP2_JUNCTION_ROUTE",
    "GROUP2_JUNCTION_REQUEST",
    "GROUP2_JUNCTION_SUPPRESS_VISION_ON_REACQUIRE",
    vision_navigation_config.REQUEST_ENV,
    vision_navigation_config.TEST_FAULTS_ENV,
    vision_navigation_config.OCCUPANCY_FAULT_ENV,
    vision_navigation_config.ALLOW_PLAN_ONLY_ENV,
    "GROUP2_SIM_TIMED_GREEN_FALLBACK",
    "GROUP2_SIM_LEFT_TURN_SIGNAL_EXEMPT",
    "GROUP2_EXIT_SELECTION_CONFIG",
    "CITY_TRAFFIC_CONFIG",
)


class DemoEntryError(RuntimeError):
    """Raised when the explicit demo entry would not run the demo it declares."""


@dataclass(frozen=True)
class DemoEntry:
    """What the native entry actually selected for this process."""

    start_profile: str
    speed_profile: str
    layout: Path
    channels: tuple[str, ...]

    def record(self) -> dict:
        return {
            "entry": ENTRY_ARGUMENT,
            "mode": vision_navigation_config.MODE_ARGUMENT,
            "start_profile": self.start_profile,
            "speed_profile": self.speed_profile,
            "traffic_light_layout": str(self.layout),
            "channels": list(self.channels),
        }


def requested(argv) -> bool:
    """True when the controller arguments carry the explicit demo entry."""
    return ENTRY_ARGUMENT in list(argv)


def activate(argv, environ=None) -> DemoEntry | None:
    """Select the formal demo configuration for an explicit demo entry.

    Called once at controller start-up, before any run mode is resolved.  When
    the entry is absent nothing is changed and None is returned, so legacy and
    test worlds keep their own contract.
    """
    args = list(argv)
    environ = os.environ if environ is None else environ
    if ENTRY_ARGUMENT not in args:
        return None
    if vision_navigation_config.MODE_ARGUMENT not in args:
        raise DemoEntryError(
            f"{ENTRY_ARGUMENT!r} is only valid together with "
            f"{vision_navigation_config.MODE_ARGUMENT!r}")
    for name in FORBIDDEN_ENVIRONMENT:
        value = environ.get(name)
        if value is None:
            continue
        text = str(value).strip()
        if text not in ("", "0"):
            raise DemoEntryError(
                f"the native demo entry never enables the test-only switch {name}")
    if not DEMO_LAYOUT.is_file():
        raise DemoEntryError(f"missing traffic-light layout: {DEMO_LAYOUT}")
    environ.update(ENVIRONMENT)
    # The explicit entry owns its start pose and road-limit policy.  An
    # inherited value cannot make the world and the validated pose disagree.
    environ[start_profiles.START_PROFILE_ENV] = START_PROFILE
    environ[vision_navigation_config.SPEED_PROFILE_ENV] = SPEED_PROFILE
    environ[LAYOUT_ENV] = str(DEMO_LAYOUT)
    entry = DemoEntry(
        start_profile=START_PROFILE,
        speed_profile=SPEED_PROFILE,
        layout=DEMO_LAYOUT,
        channels=tuple(sorted(integration_config.ALL_ENVS)),
    )
    print("[demo-entry] native world entry: "
          f"mode={vision_navigation_config.MODE_ARGUMENT} "
          f"entry={ENTRY_ARGUMENT} start={entry.start_profile} "
          f"speed={entry.speed_profile} layout={entry.layout.name}",
          flush=True)
    print("[demo-entry] configuration:", entry.record(), flush=True)
    return entry
