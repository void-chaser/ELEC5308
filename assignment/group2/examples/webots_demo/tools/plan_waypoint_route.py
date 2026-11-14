#!/usr/bin/env python3
"""Simple global A* planner consuming generate_webots_waypoints.py output.

This is a route reference for integrating with Group2 BasicPlanner, not a
replacement for collision avoidance, traffic-light handling or local control.
"""
from __future__ import annotations

import argparse
import heapq
import json
import math
from collections import defaultdict
from pathlib import Path

from route_cost_model import RouteCostModel


def load_graph(file):
    return json.loads(Path(file).read_text(encoding='utf-8'))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def nearest_waypoint(graph,x,y,heading_deg=None,max_snap=40.0):
    """Snap to closest on-road waypoint, optionally rejecting wrong-way lanes."""
    best=(float('inf'),None)
    desired=math.radians(heading_deg) if heading_deg is not None else None
    for wid,wp in graph['waypoints'].items():
        if wp['road_id'] is None:
            continue  # do not begin on synthetic junction connectors
        d=math.hypot(wp['x']-x,wp['y']-y)
        if d>max_snap:
            continue
        if desired is not None and abs(wrap(wp['heading_rad']-desired))>math.radians(65):
            continue
        score=d + (2.0*abs(wrap(wp['heading_rad']-desired)) if desired is not None else 0)
        if score<best[0]:
            best=(score,wid)
    if best[1] is None:
        raise ValueError('No compatible road waypoint within snap radius (try passing heading)')
    return best[1]


def astar(graph,start_id,goal_id,lane_change_penalty_seconds=3.0,cost_model=None):
    """Minimise estimated travel time with the versioned speed model.

    The cost is seconds: each edge is divided by the speed the vehicle can
    actually hold there (road cap, or the connector's curvature cap) and a
    connector-exit reacquire term is added once per connector.  The heuristic
    uses the model's fastest speed, so it stays admissible.
    """
    points=graph['waypoints']
    if start_id not in points or goal_id not in points:
        raise KeyError('Unknown start or goal waypoint ID')
    model=cost_model if cost_model is not None else RouteCostModel.from_graph(graph)
    adjacency=defaultdict(list)
    for edge in graph['edges']:
        adjacency[edge['from']].append(edge)
    max_speed=max(model.max_speed_mps,1e-6)
    gx,gy=points[goal_id]['x'],points[goal_id]['y']
    def heuristic(u):
        p=points[u]
        return math.hypot(p['x']-gx,p['y']-gy)/max_speed

    queue=[(heuristic(start_id),0,start_id)]
    dist={start_id:0.0}
    predecessor={}
    edge_used={}
    while queue:
        _,cost,u=heapq.heappop(queue)
        if cost>dist[u]+1e-9:
            continue
        if u==goal_id:
            path=[u]
            while u in predecessor:
                u=predecessor[u]
                path.append(u)
            path.reverse()
            return path,[edge_used[w] for w in path[1:]],cost
        for ed in adjacency.get(u,[]):
            v=ed['to']
            a,b=points[u],points[v]
            length=math.hypot(a['x']-b['x'],a['y']-b['y'])
            penalty=lane_change_penalty_seconds if ed['type'].startswith('change_') else 0.
            # Travel time from the shared cost model.  A caller may still attach
            # a documented preference penalty; it never removes an edge, it only
            # breaks ties between legal routes.
            extra=(model.edge_time_s(ed,length)+penalty
                   +float(ed.get('route_penalty_s', 0.0) or 0.0))
            cand=cost+extra
            if cand<dist.get(v,float('inf')):
                dist[v]=cand
                predecessor[v]=u
                edge_used[v]=ed
                heapq.heappush(queue,(cand+heuristic(v),cand,v))
    raise ValueError(f'No route from {start_id} to {goal_id}')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('graph',type=Path,help='Generated JSON graph')
    p.add_argument('--start',nargs=2,type=float,metavar=('X','Y'))
    p.add_argument('--goal',nargs=2,type=float,metavar=('X','Y'))
    p.add_argument('--start-heading',type=float,help='degrees, 0 east, 90 north')
    p.add_argument('--goal-heading',type=float,help='degrees, 0 east, 90 north')
    p.add_argument('--start-id',type=str,help='for tests: exact waypoint identifier')
    p.add_argument('--goal-id',type=str,help='for tests: exact waypoint identifier')
    p.add_argument('-o','--output',type=Path,default=Path('planned_route.json'))
    args=p.parse_args()
    graph=load_graph(args.graph)
    if not args.start_id and not args.start or not args.goal_id and not args.goal:
        p.error('supply --start/--goal XY or --start-id/--goal-id')
    start=args.start_id or nearest_waypoint(graph,*args.start,args.start_heading)
    goal=args.goal_id or nearest_waypoint(graph,*args.goal,args.goal_heading)
    route,connections,seconds=astar(graph,start,goal)
    data={
        'start_id':start,'goal_id':goal,'estimated_travel_time_s':round(seconds,2),
        'turns':[{'junction':e.get('junction_id'),'maneuver':e['type']}
                 for i,e in enumerate(connections)
                 if e['type'] in ('right','left','straight') and
                 (i==0 or connections[i-1]['type']!=e['type'] or
                  connections[i-1].get('junction_id')!=e.get('junction_id'))],
        'waypoints':[
            {k:graph['waypoints'][wid][k] for k in
             ('id','x','y','z','heading_rad','kind','speed_mps','lane_id','junction_id','maneuver')}
            for wid in route
        ],
        'edges':connections
    }
    args.output.write_text(json.dumps(data,indent=2),encoding='utf-8')
    print('Start:',start,'Goal:',goal)
    print('Waypoints:',len(route),'Estimated time (rough):',round(seconds,1),'s')
    print('Junction movements:',data['turns'])
    print('Written:',args.output)

if __name__=='__main__':
    main()
