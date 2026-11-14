"""Regression checks for the terminal curbside exit guidance contract."""
from __future__ import annotations

import sys
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import pytest

CONTROLLER = Path(__file__).resolve().parents[1] / 'controllers' / 'group2_demo'
# This file should be copied to examples/webots_demo/tests/ in the real repo.
if str(CONTROLLER) not in sys.path:
    sys.path.insert(0, str(CONTROLLER))

from navigation_guidance import make_instruction


def _route():
    ids = ['ROAD_01', 'EXIT_TEST:APPROACH_01', 'EXIT_TEST:APPROACH_02', 'EXIT_TEST']
    points = [
        {'id': name, 'x': float(5 * idx), 'y': 0.0, 'heading_rad': 0.0,
         'lane_id': 'LANE_A'}
        for idx, name in enumerate(ids)
    ]
    edges = [{'from': a, 'to': b, 'type': 'curbside_pull_over'}
             for a, b in pairwise(ids)]
    return {'destination_id': 'EXIT_TEST', 'goal_id': 'EXIT_TEST',
            'route_epoch': 1, 'waypoints': points, 'edges': edges}


def _state():
    return SimpleNamespace(position=(0.0, 0.0), heading_rad=0.0, speed_mps=0.0)


def test_valid_exit_approach_becomes_navigation_goal():
    instruction, _ = make_instruction(_route(), _state())
    assert instruction.status in ('NAVIGATING', 'ARRIVAL_APPROACH')
    assert len(instruction.local_path_m) >= 2
    assert instruction.to_navigation_goal() is not None


@pytest.mark.parametrize('mutation', ['unknown_type', 'wrong_destination', 'nonterminal'])
def test_unexpected_curbside_shapes_are_rejected(mutation):
    route = _route()
    if mutation == 'unknown_type':
        route['edges'][0]['type'] = 'teleport'
    elif mutation == 'wrong_destination':
        route['goal_id'] = 'SOME_OTHER_EXIT'
    else:
        # A curbside movement outside the terminal suffix is not authorised.
        route['edges'][1]['type'] = 'follow'
    instruction, _ = make_instruction(route, _state())
    assert instruction.status == 'ERROR'
