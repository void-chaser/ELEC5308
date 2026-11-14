"""Pure A* map route planning helpers, separated from the vehicle-driving loop.

This module NEVER drives Webots: no ControlCommand, no Driver.step, no throttle,
steering, brake or setCruisingSpeed calls.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

WEBOTS = Path(__file__).resolve().parents[2]
if __package__:
    from ...tools.plan_waypoint_route import astar, nearest_waypoint
else:
    import sys

    TOOLS = WEBOTS / 'tools'
    if str(TOOLS) not in sys.path:
        sys.path.insert(0, str(TOOLS))
    from plan_waypoint_route import astar, nearest_waypoint

GRAPH_PATH = WEBOTS / 'waypoints' / 'group2_city_navigation_waypoints.json'
DEST_PATH = WEBOTS / 'waypoints' / 'grid_destinations.json'
NAV_RUNTIME_DIR = Path(os.environ.get('LANE_CHANGE_NAV_RUNTIME_DIR',
                                     str(WEBOTS / 'waypoints'))).resolve()
REQUEST_PATH = NAV_RUNTIME_DIR / 'navigation_request.json'
ROUTE_PATH = NAV_RUNTIME_DIR / 'current_route.json'
LANE_CHANGE_NO_GO_M = 20.0
ARRIVAL_TOLERANCE_M = 0.85
# An accepted start must be within the same route tolerance used by guidance.
# Poses farther away are rejected up front, not accepted then marked OFF_ROUTE.
START_SNAP_MAX_M = 5.0
# The legacy navigation_guidance mode still validates its lane-change permission
# map against the authored grid world, which is preserved under worlds/legacy.
WORLD_PATH = WEBOTS / 'worlds' / 'group2_city_demo_baseline.wbt'
POLICY_PATH = WEBOTS / 'worlds' / 'group2_city_demo_baseline.lane_change_policy.json'

if __package__:
    from ...tools.lane_change_map import boundary_record, directed_permission_ranges
else:
    from lane_change_map import boundary_record, directed_permission_ranges

def pose_from_state(state):
    pos = state.position
    if pos is None or len(pos) < 2:
        raise ValueError('WebotsAdapter did not provide XY position')
    x, y = float(pos[0]), float(pos[1])
    yaw = float(state.heading_rad)
    if not all(math.isfinite(v) for v in (x,y,yaw)):
        raise ValueError('Invalid GPS/heading values')
    return x, y, yaw

def read_goal_command(path):
    if not path.exists():
        return None
    request = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(request, dict):
        raise TypeError('navigation_request.json must contain an object')
    rid = request.get('request_id')
    if not isinstance(rid,str) or not rid:
        raise ValueError('navigation_request.json requires a nonempty request_id')
    action = request.get('action','navigate')
    if action not in ('navigate','stop'):
        raise ValueError('action must be navigate or stop')
    return request

def graph_with_safe_lane_changes(graph, min_distance=LANE_CHANGE_NO_GO_M,
                                 *, allow_changes=True):
    """Keep only exact directed crossings approved for their map interval."""
    edges=[]
    removed=0
    for e in graph['edges']:
        if e['type'].startswith('change_'):
            source=graph['waypoints'].get(e.get('from'),{})
            target=graph['waypoints'].get(e.get('to'),{})
            from_lane=e.get('from_lane_id')
            to_lane=e.get('to_lane_id')
            side=e.get('crossing_side')
            rule=boundary_record(graph,from_lane,to_lane,side)
            longitudinal=(rule or {}).get('longitudinal_range_m')
            road_s=source.get('road_s_m')
            try:
                source_s = float(road_s)
            except (TypeError, ValueError):
                source_s = math.nan
            ranges = directed_permission_ranges(rule, source.get('direction'))
            start_range = ranges[0] if ranges is not None else None
            permitted=(allow_changes and rule is not None
                       and e['type']==('change_left' if side=='left' else 'change_right')
                       and side in ('left', 'right')
                       and source.get('lane_id')==from_lane
                       and target.get('lane_id')==to_lane
                       and source.get('road_id')==target.get('road_id')
                       and source.get('direction')==target.get('direction')
                       and from_lane in graph.get('lanes',{})
                       and to_lane in graph.get('lanes',{})
                       and longitudinal is not None
                       and math.isfinite(source_s)
                       and start_range is not None
                       and start_range[0] <= source_s <= start_range[1]
                       and source_s >= min_distance)
            if not permitted:
                removed += 1
                continue
        edges.append(e)
    return {**graph,'edges':edges},removed

def check_maneuvers(graph, edges):
    """Verify turn-entry lanes: left from leftmost, right from rightmost."""
    by_id=graph['waypoints'];lanes=graph['lanes'];verified=[]
    for e in edges:
        kind=e['type']
        if kind not in ('left','right'):
            continue
        p=by_id[e['from']]
        lane_id=p.get('lane_id')
        if lane_id is None:
            continue
        lane=lanes[lane_id]
        idx=lane['lane_index']
        road=graph['roads'][lane['road_id']]
        count=(road['number_of_forward_lanes'] if lane['direction']=='F'
               else road['number_of_lanes']-road['number_of_forward_lanes'])
        expected=0 if kind=='right' else count-1
        if idx != expected:
            raise ValueError(f'Illegal {kind} turn from {lane_id}, expected lane index {expected}')
        verified.append((kind,lane_id))
    return verified

def create_route(graph, catalog, start_pose, destination):
    if graph.get('traffic_side') != 'left':
        raise ValueError('Graph is not left-hand traffic. Regenerate with --traffic-side left.')
    targets={d['id']:d for d in catalog['exits']+catalog['parking_spaces']}
    if destination not in targets:
        raise ValueError('Unknown destination: '+destination)
    target=targets[destination]
    if target.get('status')!='available' or not target.get('waypoint_id'):
        raise ValueError('Unavailable/occupied destination: '+destination)
    # An EXIT now targets a real PARK bay; reject stale/occupied or mismatched
    # linked targets rather than falling back to a curbside terminal.
    linked_parking_id = target.get('parking_space_id')
    if linked_parking_id is not None:
        bay = targets.get(linked_parking_id) if isinstance(linked_parking_id, str) else None
        if (not isinstance(linked_parking_id, str)
                or not linked_parking_id.startswith('PARK_')
                or bay is None or bay.get('status') != 'available'
                or bay.get('waypoint_id') != target['waypoint_id']
                or bay.get('entry_waypoint_id') != target.get('entry_waypoint_id')
                or bay.get('road_id') != target.get('road_id')):
            raise ValueError('Mapped destination parking bay is unavailable or inconsistent')
    x,y,yaw=start_pose
    start=nearest_waypoint(graph,x,y,math.degrees(yaw),max_snap=START_SNAP_MAX_M)
    no_change_graph,all_candidate_edges=graph_with_safe_lane_changes(graph,allow_changes=False)
    map_graph,map_rejected_edges=graph_with_safe_lane_changes(graph)
    try:
        ids,edges,seconds=astar(no_change_graph,start,target['waypoint_id'])
        route_uses_lane_change=False
    except ValueError:
        try:
            ids,edges,seconds=astar(map_graph,start,target['waypoint_id'])
        except ValueError:
            if graph.get('lane_change_map', {}).get('valid') is True:
                raise ValueError(
                    'No route exists using map-approved, completable lane-change edges.'
                )
            # Preserve a typed candidate route for the bridge to approach and
            # hold before; never allow its change edge into the control path.
            ids,edges,seconds=astar(graph,start,target['waypoint_id'])
        route_uses_lane_change=any(e['type'].startswith('change_') for e in edges)
    verified=check_maneuvers(graph,edges)
    route={
      'destination_id':destination,'start_id':start,'goal_id':target['waypoint_id'],
      'estimated_travel_time_s':round(seconds,2),'traffic_side':'left',
      'lane_change_edges_excluded_from_no_change_route':all_candidate_edges,
      'lane_change_edges_rejected_by_map':map_rejected_edges,
      'route_uses_lane_change_edge':route_uses_lane_change,
      'lane_change_map_valid':graph.get('lane_change_map',{}).get('valid') is True,
      'turn_entry_lanes_checked':len(verified),
      'waypoints':[graph['waypoints'][wid] for wid in ids], 'edges':edges,
      'arrival_tolerance_m':ARRIVAL_TOLERANCE_M,
      'parking_space_id': target.get('parking_space_id') or (
          destination if destination.startswith('PARK_') else None),
      'parking_entry_waypoint_id': (target.get('entry_waypoint_id')
                                   if target['waypoint_id'].startswith('PARK_') else None),
      'stop_box_length_m':8.0 if destination.startswith('EXIT_') else None,
      'warning':'Experimental simulator route; live obstacle avoidance must be provided by the main perception/planning system.',
    }
    return route


def create_required_edge_route(graph, start_pose, from_waypoint_id,
                               to_waypoint_id, goal_waypoint_id):
    """Build a test-only route through one map-authorized change edge.

    This shapes navigation geometry only. It does not create an observation,
    bypass the bridge, or request BasicPlanner execution. The exact edge must
    already exist in the validated city graph and pass the same map permission
    filter used by ordinary routes.
    """
    if graph.get('lane_change_map', {}).get('valid') is not True:
        raise ValueError('lane-change map is not validated')
    points = graph.get('waypoints', {})
    if any(item not in points for item in
           (from_waypoint_id, to_waypoint_id, goal_waypoint_id)):
        raise ValueError('required route waypoint is absent from the city graph')
    x, y, yaw = start_pose
    start_id = nearest_waypoint(
        graph, float(x), float(y), math.degrees(float(yaw)),
        max_snap=START_SNAP_MAX_M,
    )
    no_change_graph, _ = graph_with_safe_lane_changes(graph, allow_changes=False)
    permitted_graph, _ = graph_with_safe_lane_changes(graph, allow_changes=True)
    required = next((edge for edge in permitted_graph['edges']
                    if edge.get('from') == from_waypoint_id
                    and edge.get('to') == to_waypoint_id
                    and edge.get('type', '').startswith('change_')),
                   None)
    if required is None:
        raise ValueError('requested lane-change edge is not map-authorized')
    source = points[from_waypoint_id]
    target = points[to_waypoint_id]
    goal = points[goal_waypoint_id]
    direction = source.get('direction')
    ahead_of_target = (
        goal.get('road_s_m', -math.inf) > target.get('road_s_m', math.inf)
        if direction == 'F'
        else goal.get('road_s_m', math.inf) < target.get('road_s_m', -math.inf)
    )
    if (direction not in ('F', 'B')
            or source.get('lane_id') != required.get('from_lane_id')
            or target.get('lane_id') != required.get('to_lane_id')
            or source.get('road_id') != target.get('road_id')
            or source.get('direction') != target.get('direction')
            or goal.get('lane_id') != target.get('lane_id')
            or goal.get('road_id') != target.get('road_id')
            or goal.get('direction') != target.get('direction')
            or not ahead_of_target):
        raise ValueError('required route does not stay on the declared road/lane')

    prefix_ids, prefix_edges, prefix_seconds = astar(
        no_change_graph, start_id, from_waypoint_id
    )
    suffix_ids, suffix_edges, suffix_seconds = astar(
        no_change_graph, to_waypoint_id, goal_waypoint_id
    )
    waypoint_ids = prefix_ids + suffix_ids
    route_edges = prefix_edges + [required] + suffix_edges
    if len(route_edges) != len(waypoint_ids) - 1:
        raise ValueError('test route edge/waypoint sequence is inconsistent')
    verified = check_maneuvers(graph, route_edges)
    return {
        'destination_id': f'ISSUE22_GOAL:{goal_waypoint_id}',
        'start_id': start_id,
        'goal_id': goal_waypoint_id,
        'estimated_travel_time_s': round(prefix_seconds + suffix_seconds, 2),
        'traffic_side': graph.get('traffic_side', 'left'),
        'lane_change_edges_excluded_from_no_change_route': None,
        'lane_change_edges_rejected_by_map': None,
        'route_uses_lane_change_edge': True,
        'lane_change_map_valid': True,
        'turn_entry_lanes_checked': len(verified),
        'waypoints': [points[waypoint_id] for waypoint_id in waypoint_ids],
        'edges': route_edges,
        'arrival_tolerance_m': ARRIVAL_TOLERANCE_M,
        'stop_box_length_m': None,
        'request_mode': 'issue22_test_required_edge',
        'warning': 'Test-only route shape; ordinary lane-change observation and planner gates remain active.',
    }


def create_required_edges_route(graph, start_pose, required_edges, goal_waypoint_id):
    """Build one route through multiple required edges in their declared order."""
    if not isinstance(required_edges, (list, tuple)) or len(required_edges) < 2:
        raise ValueError('multi-edge route requires at least two required edges')
    if any(not isinstance(edge, dict)
           or set(edge) != {'from_waypoint_id', 'to_waypoint_id'}
           or not all(isinstance(edge.get(key), str) and edge[key]
                      for key in ('from_waypoint_id', 'to_waypoint_id'))
           for edge in required_edges):
        raise ValueError('required lane-change edge list is malformed')
    edge_pairs = [(edge['from_waypoint_id'], edge['to_waypoint_id'])
                  for edge in required_edges]
    if len(set(edge_pairs)) != len(edge_pairs):
        raise ValueError('required lane-change edge list contains duplicates')
    if graph.get('lane_change_map', {}).get('valid') is not True:
        raise ValueError('lane-change map is not validated')
    points = graph.get('waypoints', {})
    if not isinstance(goal_waypoint_id, str) or goal_waypoint_id not in points:
        raise ValueError('required route goal waypoint is absent from the city graph')
    if any(edge[key] not in points for edge in required_edges
           for key in ('from_waypoint_id', 'to_waypoint_id')):
        raise ValueError('required route waypoint is absent from the city graph')

    no_change_graph, _ = graph_with_safe_lane_changes(graph, allow_changes=False)
    permitted_graph, _ = graph_with_safe_lane_changes(graph, allow_changes=True)
    resolved = []
    for edge_spec in required_edges:
        edge = next((candidate for candidate in permitted_graph['edges']
                     if candidate.get('from') == edge_spec['from_waypoint_id']
                     and candidate.get('to') == edge_spec['to_waypoint_id']
                     and candidate.get('type') in ('change_left', 'change_right')),
                    None)
        if edge is None:
            raise ValueError('requested lane-change edge is not map-authorized')
        source = points[edge_spec['from_waypoint_id']]
        target = points[edge_spec['to_waypoint_id']]
        side = 'left' if edge['type'] == 'change_left' else 'right'
        if (source.get('lane_id') != edge.get('from_lane_id')
                or target.get('lane_id') != edge.get('to_lane_id')
                or source.get('road_id') != target.get('road_id')
                or source.get('direction') not in ('F', 'B')
                or source.get('direction') != target.get('direction')
                or edge.get('crossing_side') != side):
            raise ValueError('required edge lane, direction, or side disagrees with map')
        resolved.append(edge)

    final_target = points[required_edges[-1]['to_waypoint_id']]
    goal = points[goal_waypoint_id]
    direction = final_target.get('direction')
    ahead = (goal.get('road_s_m', -math.inf) > final_target.get('road_s_m', math.inf)
             if direction == 'F' else
             goal.get('road_s_m', math.inf) < final_target.get('road_s_m', -math.inf))
    if (direction not in ('F', 'B')
            or goal.get('lane_id') != final_target.get('lane_id')
            or goal.get('road_id') != final_target.get('road_id')
            or goal.get('direction') != direction or not ahead):
        raise ValueError('required route goal does not follow the final change edge')

    x, y, yaw = start_pose
    start_id = nearest_waypoint(
        graph, float(x), float(y), math.degrees(float(yaw)),
        max_snap=START_SNAP_MAX_M,
    )
    waypoint_ids = [start_id]
    route_edges = []
    total_seconds = 0.0
    cursor = start_id
    for edge_spec, required in zip(required_edges, resolved):
        segment_ids, segment_edges, seconds = astar(
            no_change_graph, cursor, edge_spec['from_waypoint_id']
        )
        if not segment_ids or waypoint_ids[-1] != segment_ids[0]:
            raise ValueError('A* segment does not join the requested edge sequence')
        waypoint_ids.extend(segment_ids[1:])
        route_edges.extend(segment_edges)
        route_edges.append(required)
        waypoint_ids.append(edge_spec['to_waypoint_id'])
        cursor = edge_spec['to_waypoint_id']
        total_seconds += seconds
    suffix_ids, suffix_edges, seconds = astar(no_change_graph, cursor, goal_waypoint_id)
    if not suffix_ids or waypoint_ids[-1] != suffix_ids[0]:
        raise ValueError('A* suffix does not join the requested route goal')
    waypoint_ids.extend(suffix_ids[1:])
    route_edges.extend(suffix_edges)
    total_seconds += seconds
    if len(route_edges) != len(waypoint_ids) - 1:
        raise ValueError('multi-edge route has inconsistent edge and waypoint counts')
    verified = check_maneuvers(graph, route_edges)
    expected = [(edge['from'], edge['to'], edge['type']) for edge in resolved]
    actual = [(edge.get('from'), edge.get('to'), edge.get('type')) for edge in route_edges]
    positions = [actual.index(edge) for edge in expected if edge in actual]
    if len(positions) != len(expected) or positions != sorted(positions):
        raise ValueError('required lane-change edges are not in the declared order')
    return {
        'destination_id': f'ISSUE22_GOAL:{goal_waypoint_id}',
        'start_id': start_id,
        'goal_id': goal_waypoint_id,
        'estimated_travel_time_s': round(total_seconds, 2),
        'traffic_side': graph.get('traffic_side', 'left'),
        'lane_change_edges_excluded_from_no_change_route': None,
        'lane_change_edges_rejected_by_map': None,
        'route_uses_lane_change_edge': True,
        'lane_change_map_valid': True,
        'turn_entry_lanes_checked': len(verified),
        'waypoints': [points[waypoint_id] for waypoint_id in waypoint_ids],
        'edges': route_edges,
        'arrival_tolerance_m': ARRIVAL_TOLERANCE_M,
        'stop_box_length_m': None,
        'request_mode': 'issue22_test_required_edges',
        'required_lane_change_edges': [dict(edge) for edge in required_edges],
        'warning': 'Test-only ordered route; ordinary lane-change observation and planner gates remain active.',
    }
