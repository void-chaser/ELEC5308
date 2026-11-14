"""Static checks for the city Webots truth radio wiring (no Webots runtime needed)."""
from __future__ import annotations

import re
from pathlib import Path

# The lane-change truth publisher belongs to the preserved baseline world; the
# promoted demo world is the B4 scene and does not carry the test-only supervisor.
WORLD = (Path(__file__).resolve().parents[1] / 'worlds'
         / 'group2_city_demo_baseline.wbt')


def test_city_truth_supervisor_is_registered_with_all_58_parked_cars():
    source = WORLD.read_text(encoding='utf-8')
    match = re.search(r'DEF GRID_LANE_CHANGE_TRUTH_SUPERVISOR Robot\s*\{([\s\S]+)$', source)
    assert match, 'city truth supervisor is missing'
    supervisor = match.group(1)
    assert 'supervisor TRUE' in supervisor
    assert 'controller "lane_change_truth"' in supervisor
    args = re.search(r'controllerArgs\s*\[([^]]+)\]', supervisor)
    assert args, 'missing registered actor list'
    ids = re.findall(r'"(GRID_PARKED_\d{3})"', args.group(1))
    assert ids == [f'GRID_PARKED_{i:03d}' for i in range(1, 59)]
    for vehicle in ids:
        assert re.search(rf'\bDEF\s+{vehicle}\s+\w+', source)
    assert re.search(r'Emitter\s*\{\s*name\s+"lane_change_truth_emitter"\s*channel\s+42', supervisor)


def test_ego_has_corresponding_truth_receiver_without_losing_navigation_or_camera():
    source = WORLD.read_text(encoding='utf-8')
    ego = source.split('DEF EGO_GROUP2_RED_CAR BmwX5 {', 1)[1].split(
        'DEF GRID_LANE_CHANGE_TRUTH_SUPERVISOR Robot {', 1
    )[0]
    assert 'controller "group2_demo"' in ego
    assert '"navigation_guidance"' in ego
    assert 'window "group2_navigation_map"' in ego
    assert re.search(r'Receiver\s*\{\s*name\s+"lane_change_truth_receiver"\s*channel\s+42', ego)
    assert re.search(r'Camera\s*\{[\s\S]*?width\s+1280\s+height\s+720', ego)


def test_truth_channel_not_duplicated():
    source = WORLD.read_text(encoding='utf-8')
    assert source.count('DEF GRID_LANE_CHANGE_TRUTH_SUPERVISOR Robot {') == 1
    assert source.count('name "lane_change_truth_receiver"') == 1
    assert source.count('name "lane_change_truth_emitter"') == 1
