#!/usr/bin/env python3
"""Wire read-only NavigationAdvisor into the original Webots demo loop.

Safe/idempotent: verifies expected anchors before editing and saves one backup.
Does not edit the map, Adapter, BasicPlanner, Controller, or other core files.
"""
from __future__ import annotations

import sys
from pathlib import Path

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLERS = WEBOTS / 'controllers' / 'group2_demo'
TARGET = CONTROLLERS / 'group2_demo.py'
BACKUP = CONTROLLERS / 'group2_demo.py.nav_gate_backup'

IMPORT_ANCHOR = 'from group2_autonomy.planning import BasicPlanner\n'
IMPORT_BLOCK = (
    '\nif __package__:\n'
    '    from .navigation_advisor import NavigationAdvisor\n'
    '    from .navigation_planner_bridge import NavigationPlannerBridge\n'
    'else:\n'
    '    from navigation_advisor import NavigationAdvisor\n'
    '    from navigation_planner_bridge import NavigationPlannerBridge\n'
)

ACTIVATION_ANCHOR = '    adapter = WebotsAdapter(driver)\n'
PLANNER_ANCHOR = '    controller = BasicController(\n'
LOOP_ANCHOR = '        while driver.step() != -1:\n'
STEP_ANCHOR = (
    '            ) = run_autonomy_step(\n'
    '                adapter,\n'
    '                perception,\n'
    '                planner,\n'
    '                controller,\n'
    '            )'
)


def main() -> int:
    prerequisites = [
        CONTROLLERS / 'navigation_advisor.py',
        CONTROLLERS / 'navigation_guidance.py',
        CONTROLLERS / 'navigation_route_planner.py',
        CONTROLLERS / 'navigation_planner_bridge.py',
        CONTROLLERS / 'webots_map_bridge.py',
        WEBOTS / 'waypoints' / 'group2_city_navigation_waypoints.json',
        WEBOTS / 'waypoints' / 'grid_destinations.json',
    ]
    absent = [str(p) for p in prerequisites if not p.is_file()]
    if absent:
        print('Missing navigation prerequisites:', *absent, sep='\n - ')
        return 1

    source = TARGET.read_text(encoding='utf-8')
    if 'navigation_planner = NavigationPlannerBridge(planner)' in source:
        print('Already enabled: no changes made.')
        return 0

    anchors = [IMPORT_ANCHOR, ACTIVATION_ANCHOR, PLANNER_ANCHOR,
               LOOP_ANCHOR, STEP_ANCHOR]
    for anchor in anchors:
        count = source.count(anchor)
        if count != 1:
            print(f'Stopped safely: expected one anchor, found {count}: {anchor[:100]!r}')
            return 1

    patched = source.replace(IMPORT_ANCHOR, IMPORT_ANCHOR + IMPORT_BLOCK, 1)
    patched = patched.replace(ACTIVATION_ANCHOR,
                              ACTIVATION_ANCHOR + '    navigation_advisor = NavigationAdvisor(driver)\n', 1)
    patched = patched.replace(PLANNER_ANCHOR,
                              '    navigation_planner = NavigationPlannerBridge(planner)\n\n'
                              + PLANNER_ANCHOR, 1)
    patched = patched.replace(LOOP_ANCHOR, LOOP_ANCHOR + (
        '            # Navigation supplies data; the Planner and Controller drive.\n'
        '            nav_state = adapter.read_vehicle_state()\n'
        '            instruction = navigation_advisor.update(nav_state)\n'
        '            navigation_planner.set_instruction(instruction)\n'), 1)
    patched = patched.replace(STEP_ANCHOR,
                              STEP_ANCHOR.replace('                planner,\n',
                                                  '                navigation_planner,\n'), 1)

    # Verify the generated code before writing any user files.
    compile(patched, str(TARGET), 'exec')
    if not BACKUP.exists():
        BACKUP.write_text(source, encoding='utf-8')
    TARGET.write_text(patched, encoding='utf-8')
    print('Enabled navigation planner gate:', TARGET)
    print('Backup:', BACKUP)
    print('No destination -> Controller applies full brake via empty PlannedPath.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
