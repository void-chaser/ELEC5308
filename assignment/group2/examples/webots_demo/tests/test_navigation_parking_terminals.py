"""End-to-end route/guidance and stop-envelope checks for bay parking."""
from __future__ import annotations

import copy
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

CONTROLLER = Path(__file__).resolve().parents[1] / 'controllers' / 'group2_demo'
if str(CONTROLLER) not in sys.path:
    sys.path.insert(0, str(CONTROLLER))

from navigation_guidance import make_instruction
from navigation_planner_bridge import NavigationPlannerBridge
from navigation_route_planner import DEST_PATH, GRAPH_PATH, create_route


@pytest.fixture(scope='module')
def city():
    return (json.loads(GRAPH_PATH.read_text(encoding='utf-8')),
            json.loads(DEST_PATH.read_text(encoding='utf-8')))


def _route_from_entry(graph, catalog, destination):
    target = next(d for d in catalog['exits'] + catalog['parking_spaces']
                  if d['id'] == destination)
    entry = graph['waypoints'][target['entry_waypoint_id']]
    state = SimpleNamespace(position=(entry['x'], entry['y']),
                            heading_rad=entry['heading_rad'], speed_mps=0.0)
    route = create_route(graph, catalog,
                         (entry['x'], entry['y'], entry['heading_rad']),
                         destination)
    return route, state


def test_all_twelve_exits_end_inside_available_parking_bays(city):
    graph, catalog = city
    available = {d['id']: d for d in catalog['parking_spaces']
                 if d['status'] == 'available'}
    assert len(catalog['exits']) == 12
    for exit_target in catalog['exits']:
        parking_id = exit_target['parking_space_id']
        bay = available[parking_id]
        assert exit_target['stop_type'] == 'parking_bay'
        assert exit_target['waypoint_id'] == bay['waypoint_id']
        assert exit_target['entry_waypoint_id'] == bay['entry_waypoint_id']
        assert math.hypot(exit_target['x'] - bay['x'],
                          exit_target['y'] - bay['y']) < 0.01

        route, state = _route_from_entry(graph, catalog, exit_target['id'])
        assert route['parking_space_id'] == parking_id
        assert route['goal_id'] == bay['waypoint_id']
        assert route['waypoints'][-1]['kind'] == 'parking_stop'
        assert [edge['type'] for edge in route['edges'][-16:]] == ['park'] * 16
        instruction, _ = make_instruction(route, state)
        assert instruction.status == 'ARRIVAL_APPROACH'
        assert instruction.to_navigation_goal() is not None

        # At the entrance the planner must command bay-entry speed, not
        # the speed of the city road from which it turns.
        path = SimpleNamespace(target_speed_mps=12.0, timestamp=0.0)
        capped = NavigationPlannerBridge._arrival_speed_limit(instruction, path)
        assert 0.0 < capped.target_speed_mps <= 1.6 + 1e-6


def test_direct_parking_destination_uses_same_bay_connector(city):
    graph, catalog = city
    bay = next(d for d in catalog['parking_spaces']
               if d['status'] == 'available' and d.get('waypoint_id'))
    route, state = _route_from_entry(graph, catalog, bay['id'])
    instruction, _ = make_instruction(route, state)
    assert route['parking_space_id'] == bay['id']
    assert route['goal_id'] == bay['waypoint_id']
    assert instruction.status == 'ARRIVAL_APPROACH'
    assert instruction.to_navigation_goal() is not None


@pytest.mark.parametrize('mutation', ['wrong_bay', 'wrong_goal', 'broken_suffix', 'bad_entry'])
def test_forged_or_nonterminal_park_connector_fails_closed(city, mutation):
    graph, catalog = city
    route, state = _route_from_entry(graph, catalog, catalog['exits'][0]['id'])
    broken = copy.deepcopy(route)
    if mutation == 'wrong_bay':
        broken['parking_space_id'] = 'PARK_WRONG'
    elif mutation == 'wrong_goal':
        broken['goal_id'] = 'PARK_WRONG:016'
    elif mutation == 'broken_suffix':
        broken['edges'][-2]['type'] = 'follow'
    else:
        broken['parking_entry_waypoint_id'] = 'ROAD_WRONG'
    instruction, _ = make_instruction(broken, state)
    assert instruction.status == 'ERROR'


def test_parking_arrival_requires_bay_alignment(city):
    graph, catalog = city
    route, _ = _route_from_entry(graph, catalog, catalog['exits'][0]['id'])
    goal = route['waypoints'][-1]
    aligned = SimpleNamespace(position=(goal['x'], goal['y']),
                              heading_rad=goal['heading_rad'], speed_mps=0.0)
    sideways = SimpleNamespace(position=aligned.position,
                               heading_rad=goal['heading_rad'] + math.pi / 2,
                               speed_mps=0.0)
    good, _ = make_instruction(route, aligned, previous_index=len(route['waypoints'])-2)
    bad, _ = make_instruction(route, sideways, previous_index=len(route['waypoints'])-2)
    assert good.status == 'ARRIVED'
    assert bad.status != 'ARRIVED'
