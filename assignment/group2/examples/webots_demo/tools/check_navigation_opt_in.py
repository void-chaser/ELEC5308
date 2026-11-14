#!/usr/bin/env python3
"""Verify that waypoint navigation is opt-in and older Webots worlds are safe.

The promoted city demo world is the native vision-navigation entry: it carries
the explicit `"vision_navigation"` + `"demo"` controller arguments and the map
window. The authored grid map is preserved under worlds/legacy/ and keeps the
older `navigation_guidance` opt-in for its own tests. Every other world must
stay on the original planner.

Run from the repository root:
    python examples/webots_demo/tools/check_navigation_opt_in.py
"""

import re
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
CONTROLLER = BASE / "controllers" / "group2_demo" / "group2_demo.py"
CITY = BASE / "worlds" / "group2_city_demo.wbt"
LEGACY = BASE / "worlds" / "group2_city_demo_baseline.wbt"
WORLDS = BASE / "worlds"


def main() -> int:
    issues = []
    source = CONTROLLER.read_text(encoding="utf-8")
    city = CITY.read_text(encoding="utf-8")

    if "resolve_run_mode(sys.argv[1:])" not in source:
        issues.append("group2_demo.py does not gate navigation using controllerArgs")
    if "if navigation_enabled" not in source:
        issues.append("group2_demo.py does not select the original Planner when disabled")
    if "navigation_advisor is not None" not in source:
        issues.append("group2_demo.py must not update navigation in non-navigation worlds")
    if "NavigationPlannerBridge(" not in source:
        issues.append("Planner Bridge must be opt-in with BasicPlanner as the else branch")
    if re.search(r"^\s*navigation_planner\s*=\s*NavigationPlannerBridge\(planner\)",
                 source, re.MULTILINE):
        issues.append("Remove the old unconditional NavigationPlannerBridge assignment")
    if ('"vision_navigation"' not in city or '"demo"' not in city
            or 'window "group2_navigation_map"' not in city):
        issues.append("City Demo must set the native vision_navigation + demo entry and map window")
    if LEGACY.is_file():
        legacy = LEGACY.read_text(encoding="utf-8")
        if "navigation_guidance" not in legacy:
            issues.append("The preserved baseline world must keep its navigation_guidance opt-in")
    # Worlds that intentionally keep the older mode: the preserved baseline, its
    # 25 ms physics-step copy, and the dedicated traffic-light test scene.
    navigation_worlds = {
        CITY,
        LEGACY,
        WORLDS / "group2_city_demo_25ms.wbt",
        WORLDS / "test_traffic_lights.wbt",
    }
    for world in WORLDS.rglob("*.wbt"):
        if world in navigation_worlds:
            continue
        if "navigation_guidance" in world.read_text(encoding="utf-8"):
            issues.append(f"Other world unexpectedly enables navigation: {world.name}")

    if issues:
        print("FAIL: opt-in navigation integration requires attention")
        for issue in issues:
            print(" -", issue)
        return 1
    print("PASS: the city demo is the explicit vision-navigation entry; "
          "the legacy baseline keeps its opt-in; other Webots worlds retain BasicPlanner")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
