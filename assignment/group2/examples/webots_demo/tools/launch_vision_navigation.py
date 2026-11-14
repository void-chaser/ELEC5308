"""Launch the normal vision-navigation demo (Webots GUI) with a clean environment.

Usage from the repository root:

    python examples/webots_demo/tools/launch_vision_navigation.py

It builds this child's environment explicitly: the normal-entry switches are
set, every test-only switch known to this repository is removed, and no global
environment variable is modified. Webots then opens the versioned derived demo
world (the accepted B4 F1 secondary signal head included); use the vehicle's
Robot Window to choose a destination and press GO.

The normal entry can also be started without this script:

    File > Open World... -> examples/webots_demo/worlds/group2_city_demo.wbt
    -> Play -> Robot Window -> destination -> GO.

That world declares `controllerArgs ["vision_navigation", "demo"]`, and
`demo_entry.py` resolves the same switches, start pose and speed profile this
launcher builds. Both entries therefore share one configuration.

The script remains useful for batch checks and for the compatibility profiles
(`--speed-profile capped_5`, `--start-profile city_default`). The world's meta
file declares the matcher layout for that world; the promoted demo world has no
meta and uses the demo entry's declared B4 layout. Either way the controller
never falls back to a layout that lacks the extra physical head.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
CONTROLLER = ROOT / "examples/webots_demo/controllers/group2_demo"
if str(CONTROLLER) not in sys.path:
    sys.path.insert(0, str(CONTROLLER))
import demo_entry
import start_profiles
import vision_navigation_config

DEFAULT_WEBOTS = Path("D:/Apps/Webots/msys64/mingw64/bin/webots.exe")

#: Set for this child process only.
#:
#: Signs are part of the normal entry: the real GTSRB classifier reads the detector's sign
#: boxes, and a confirmed speed limit is a road rule the planner applies. The channel switch
#: also keeps the existing STOP / no-entry behaviour, which is unchanged and still covered by
#: its own safety rules (see README "What the normal entry does not do").
#:
#: The values live in demo_entry so the script and a direct open of the promoted
#: world cannot drift apart.
NORMAL_ENVIRONMENT = dict(demo_entry.ENVIRONMENT)

#: Removed from the child so inherited test settings cannot leak in.
STRIPPED_ENVIRONMENT = (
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
    "GROUP2_VISION_NAV_REQUEST",
    "GROUP2_VISION_NAV_TEST_FAULTS",
    "GROUP2_VISION_NAV_OCCUPANCY_FAULT",
    "GROUP2_VISION_NAV_ALLOW_PLAN_ONLY",
    "GROUP2_VISION_NAV_SPEED_PROFILE",
    "CITY_TRAFFIC_CONFIG",
    "GROUP2_SIM_TIMED_GREEN_FALLBACK",
    "GROUP2_SIM_LEFT_TURN_SIGNAL_EXEMPT",
    "ELEC5308_RECORD_DIR",
    "GROUP2_FRAME_TRACE",
    "GROUP2_EXIT_SELECTION_CONFIG",
    "CITY_TRAFFIC_LAYOUT",
    "GROUP2_CAMERA_CAPTURE_DIR",
    "GROUP2_CAMERA_CAPTURE_INTERVAL_S",
)


def world_meta(world: Path) -> dict:
    """Read a derived world's meta, or return an empty record."""
    meta_path = Path(world).with_suffix(".meta.json")
    try:
        return json.loads(meta_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def world_layout(world: Path) -> Path | None:
    """Return the matcher layout for this world.

    A derived world declares its layout in its meta file. The promoted demo world
    (group2_city_demo.wbt) is opened directly instead of being derived, so it has
    no meta; it is the B4 geometry, so the demo entry's B4 layout applies.
    """
    relative = world_meta(world).get("traffic_light_layout")
    if not relative:
        if Path(world).name == demo_entry.DEMO_WORLD_NAME:
            layout = demo_entry.DEMO_LAYOUT.resolve()
            return layout if layout.is_file() else None
        return None
    path = (ROOT / str(relative)).resolve()
    return path if path.is_file() else None


def build_environment(base: dict | None = None, *,
                      world: Path | None = None,
                      speed_profile: str | None = None) -> dict:
    environment = dict(os.environ if base is None else base)
    for name in STRIPPED_ENVIRONMENT:
        environment.pop(name, None)
    environment.update(NORMAL_ENVIRONMENT)
    if speed_profile is not None:
        environment[vision_navigation_config.SPEED_PROFILE_ENV] = speed_profile
    if world is not None:
        layout = world_layout(world)
        if layout is not None:
            # Bound to the world this process opens, never to a test override.
            environment["CITY_TRAFFIC_LAYOUT"] = str(layout)
    return environment


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--webots", default=str(DEFAULT_WEBOTS))
    parser.add_argument("--start-profile", default=start_profiles.DEFAULT_PROFILE,
                        choices=start_profiles.PROFILE_IDS,
                        help="declared starting pose/world profile")
    parser.add_argument("--speed-profile",
                        default=None,
                        choices=vision_navigation_config.SPEED_PROFILE_IDS,
                        help="road-limit policy; defaults to the start profile's declaration")
    parser.add_argument("--world", type=Path, default=None,
                        help="override the world (normally selected by the profile)")
    parser.add_argument("--batch", action="store_true",
                        help="run Webots in batch fast mode (no GUI) for a quick check")
    args = parser.parse_args(argv)
    profile = start_profiles.PROFILES[args.start_profile]
    speed_profile = (args.speed_profile or start_profiles.profile_speed_profile(profile))
    if speed_profile not in vision_navigation_config.SPEED_PROFILES:
        raise SystemExit(f"unknown speed profile {speed_profile!r}")
    world = (Path(args.world) if args.world is not None
             else start_profiles.profile_world(profile)).resolve()
    if not world.is_file():
        raise FileNotFoundError(
            f"{world} is missing; run tools/derive_vision_navigation_world.py first")
    webots = Path(args.webots)
    if not webots.is_file():
        raise FileNotFoundError(f"Webots not found: {webots}")
    command = [str(webots)]
    if args.batch:
        command += ["--batch", "--mode=fast", "--stdout", "--stderr"]
    else:
        # Without an explicit mode the GUI can inherit the saved "pause"
        # preference, leaving the car at t=0 with no controller.  A normal
        # entry always starts in real time; the operator still presses GO.
        command += ["--mode=realtime"]
    command.append(str(world))
    environment = build_environment(world=world, speed_profile=speed_profile)
    environment[start_profiles.START_PROFILE_ENV] = profile.id
    layout = world_layout(world)
    print("[vision-navigation] world:", world)
    print("[vision-navigation] start profile:", profile.id, "-", profile.label)
    print("[vision-navigation] expected lane:", profile.lane_id)
    print("[vision-navigation] speed profile:", speed_profile,
          "-", vision_navigation_config.SPEED_PROFILES[speed_profile].label)
    print("[vision-navigation] signal layout:", layout or "controller default")
    print("[vision-navigation] mode: vision_navigation (real model, obstacles, LiDAR, "
          "lights, speed signs)")
    print("[vision-navigation] choose a destination in the Robot Window and press GO")
    return subprocess.call(command, cwd=str(ROOT), env=environment)


if __name__ == "__main__":
    sys.exit(main())
