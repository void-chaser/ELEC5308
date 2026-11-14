#!/usr/bin/env python3
"""Generate a directed, lane-level waypoint graph from a Webots .wbt world.

Supported: Webots Road/Crossroad PROTO at the world level, straight and
polyline curved Road.wayPoints, bidirectional / one-way lanes, junction
connections, multiple right-turn destinations and candidate lane changes.

No third-party dependencies; reads scene text without launching Webots.
Roads inside transformed parent nodes require world-space coordinates first.
"""
from __future__ import annotations

import argparse
import json
import math
import re
from collections import Counter, defaultdict
from itertools import tee
from pathlib import Path

from lane_change_map import (
    POLICY_SCHEMA_VERSION,
    attach_policy,
    policy_path_for_world,
    sha256_file,
)


def pairwise(iterable):
    """Yield consecutive pairs, compatible with Python 3.9+."""
    first, second = tee(iterable)
    next(second, None)
    return zip(first, second)


FLOAT = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
FLOAT_RE = re.compile(FLOAT)
NODE_RE = re.compile(r"(?m)^\s*(?:DEF\s+[a-zA-Z0-9_]+\s+)?(Road|Crossroad)\s*\{")


def read_field(body, key, default=None):
    m = re.search(r"(?m)^\s*" + re.escape(key) + r"\s+(\"[^\"]*\"|[^\s\[\]{}]+)", body)
    if not m:
        return default
    return m.group(1).strip('"')


def read_numbers(body, key, count=None):
    m = re.search(r"(?m)^\s*" + re.escape(key) + r"\s+([^\n]+)", body)
    if m is None:
        return None
    vals = [float(v) for v in FLOAT_RE.findall(m.group(1))]
    return vals[:count] if count else vals


def read_array(body, key):
    m = re.search(r"(?m)^\s*" + re.escape(key) + r"\s*\[", body)
    if m is None:
        return None
    start = m.end()
    level = 1
    p = start
    while p < len(body) and level:
        if body[p] == '[':
            level += 1
        elif body[p] == ']':
            level -= 1
        p += 1
    if level:
        raise ValueError('Unclosed array: ' + key)
    return body[start:p-1]


def extract_nodes(text):
    """Skip giant mesh nodes; only examine Road/Crossroad declaration bodies."""
    for m in NODE_RE.finditer(text):
        level, quote, escaped = 1, False, False
        p = m.end()
        while p < len(text) and level:
            c = text[p]
            if quote:
                if escaped:
                    escaped = False
                elif c == '\\':
                    escaped = True
                elif c == '"':
                    quote = False
            elif c == '"':
                quote = True
            elif c == '{':
                level += 1
            elif c == '}':
                level -= 1
            p += 1
        if level:
            raise ValueError('Unclosed node near character ' + str(m.start()))
        yield m.group(1), text[m.end():p-1]


def rotate_3d_xy(x, y, z, rotation):
    """Webots axis-angle node rotation; returns transformed local position."""
    if rotation is None:
        return x, y, z
    ax, ay, az, angle = rotation
    norm = math.sqrt(ax*ax + ay*ay + az*az)
    if norm < 1e-10 or abs(angle) < 1e-10:
        return x, y, z
    ax, ay, az = ax/norm, ay/norm, az/norm
    c, s = math.cos(angle), math.sin(angle)
    dot = ax*x + ay*y + az*z
    return (x*c + (ay*z-az*y)*s + ax*dot*(1-c),
            y*c + (az*x-ax*z)*s + ay*dot*(1-c),
            z*c + (ax*y-ay*x)*s + az*dot*(1-c))


def distance(a,b):
    return math.hypot(b[0]-a[0], b[1]-a[1])


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def heading(a,b):
    return math.atan2(b[1]-a[1], b[0]-a[0])


def remove_duplicates(coords):
    clean=[]
    for p in coords:
        if not clean or distance(p,clean[-1])>1e-6:
            clean.append(p)
    return clean


def resample_line(pts, step):
    """Evenly space samples (including exact endpoints), interpolating 3D."""
    pts=remove_duplicates(pts)
    if len(pts)<2:
        raise ValueError('Road has fewer than two distinct points')
    lengths=[distance(a,b) for a,b in pairwise(pts)]
    total=sum(lengths)
    n=max(1, math.ceil(total/step))
    out=[]
    seg, used=0, 0.0
    for i in range(n+1):
        s=i*total/n
        while seg < len(lengths)-1 and used+lengths[seg] < s-1e-9:
            used += lengths[seg]
            seg += 1
        t=max(0, min(1, (s-used)/max(lengths[seg],1e-12)))
        out.append(tuple(pts[seg][j]+t*(pts[seg+1][j]-pts[seg][j]) for j in range(3)))
    return out


def parse_world(world_path):
    text=Path(world_path).read_text(encoding='utf-8')
    roads, junctions={},{}
    unnamed_road_count=0
    for typ, body in extract_nodes(text):
        ident=read_field(body,'id')
        if not ident and typ=='Road':
            unnamed_road_count += 1
            ident=f'AUTO_ROAD_{unnamed_road_count:04d}'
        if not ident:
            continue
        origin=read_numbers(body,'translation',3) or [0.,0.,0.]
        if typ=='Crossroad':
            conn=read_array(body,'connectedRoadIDs') or ''
            junctions[ident]={
                'id':ident, 'x':origin[0], 'y':origin[1],
                'connected_road_ids':re.findall(r'"([^\"]+)"',conn)
            }
            continue
        coords_text=read_array(body,'wayPoints')
        if coords_text is None:
            raise ValueError(f'Road {ident}: missing wayPoints')
        nums=[float(x) for x in FLOAT_RE.findall(coords_text)]
        if len(nums)%3!=0:
            raise ValueError(f'Road {ident}: wayPoints should contain xyz triples')
        rotation=read_numbers(body,'rotation',4)
        coords=[]
        for i in range(0,len(nums),3):
            v=rotate_3d_xy(*nums[i:i+3],rotation)
            coords.append(tuple(v[k]+origin[k] for k in range(3)))
        subdivisions=int(read_field(body,'splineSubdivision','0'))
        if subdivisions>0:
            raise NotImplementedError(
                f'Road {ident}: splineSubdivision={subdivisions} is not yet supported. '
                'Export sampled road centerline wayPoints with splineSubdivision 0 to align accurately.'
            )
        n_lanes=int(read_field(body,'numberOfLanes','2'))
        n_forward=int(read_field(body,'numberOfForwardLanes','1'))
        width=float(read_field(body,'width',str(3.5*n_lanes)))
        if not 0<=n_forward<=n_lanes or n_lanes<1 or width<=0:
            raise ValueError(f'Road {ident}: invalid lane count / width')
        roads[ident]={
            'id':ident, 'name':read_field(body,'name',ident),
            'start_junction':read_field(body,'startJunction',''),
            'end_junction':read_field(body,'endJunction',''),
            'number_of_lanes':n_lanes, 'number_of_forward_lanes':n_forward,
            'width_m':width, 'speed_mps':float(read_field(body,'speedLimit','13.88888889')),
            'centerline':coords,
        }
    if not roads:
        raise ValueError('No Road nodes with id found in WBT world')
    return roads, junctions


def lane_polyline(center, n_lanes, n_forward, index, direction, width, traffic_side):
    """Lane index 0 = rightmost in the travel direction, not road-local side."""
    lane_width=width/n_lanes
    # Compute lateral displacement in the original Road tangent coordinates.
    # Lane index 0 ALWAYS means the rightmost lane in the travel direction,
    # including left-hand traffic (where the rightmost forward lane is inner).
    if direction=='F':
        lateral=(-width/2+lane_width*(index+.5) if traffic_side=='right'
                 else lane_width*(index+.5))
    else:
        lateral=(width/2-lane_width*(index+.5) if traffic_side=='right'
                 else -lane_width*(index+.5))
    path=center if direction=='F' else list(reversed(center))
    out=[]
    for i,p in enumerate(path):
        if i==0: a,b=path[0],path[1]
        elif i==len(path)-1: a,b=path[-2],path[-1]
        else: a,b=path[i-1],path[i+1]
        d=max(distance(a,b),1e-12)
        left=(- (b[1]-a[1])/d,(b[0]-a[0])/d)
        # left vector corresponds to travel, not original Road
        oriented_lateral=lateral if direction=='F' else -lateral
        out.append((p[0]+left[0]*oriented_lateral,p[1]+left[1]*oriented_lateral,p[2]))
    return out


def get_node_kind(points,i):
    if i==0 or i==len(points)-1:
        return 'straight'
    change=abs(norm_angle(heading(points[i],points[i+1])-
                          heading(points[i-1],points[i])))
    return 'curve' if change>math.radians(0.3) else 'straight'


def cubic_curve(start,heading_start,end,heading_end,spacing):
    d=distance(start,end)
    handle=min(35.,d*.52)
    p1=(start[0]+math.cos(heading_start)*handle,
        start[1]+math.sin(heading_start)*handle,start[2])
    p2=(end[0]-math.cos(heading_end)*handle,
        end[1]-math.sin(heading_end)*handle,end[2])
    def bez(t):
        u=1-t
        return tuple(u**3*start[k]+3*u*u*t*p1[k]+3*u*t*t*p2[k]+t**3*end[k]
                     for k in range(3))
    raw=[bez(i/40) for i in range(41)]
    return resample_line(raw,spacing)


def load_turn_rules(filename):
    if not filename:
        return []
    obj=json.loads(Path(filename).read_text(encoding='utf-8'))
    rules=obj.get('rules',[])
    if not isinstance(rules,list):
        raise TypeError('turn rules JSON must contain a "rules" array')
    return rules


EXPERIMENTAL_CONNECTOR_KEYS=('junction','from_road','from_lane','maneuver','to_road','to_lane')


def load_experimental_connectors(source):
    """Load an explicit, reviewable allow-list of lane-change-free junction connectors.

    Each entry names exactly one junction, entry road and lane, maneuver, exit road
    and lane. Nothing is wildcarded: an entry that omits any key is rejected. The
    list relaxes the hard-coded maneuver filters only for the listed candidates.
    Every other candidate keeps the base behaviour, and the usual U-turn and
    turn-rule checks still apply to listed candidates.
    """
    if not source:
        return []
    if isinstance(source,(str,Path)):
        obj=json.loads(Path(source).read_text(encoding='utf-8'))
        entries=obj.get('connectors') if isinstance(obj,dict) else obj
    else:
        entries=source
    if not isinstance(entries,list):
        raise TypeError('experimental connectors must be a JSON array or {"connectors": [...]}')
    checked=[]
    for index,entry in enumerate(entries):
        if not isinstance(entry,dict):
            raise TypeError(f'experimental connector {index} must be an object')
        unknown=set(entry)-set(EXPERIMENTAL_CONNECTOR_KEYS)-{'rationale'}
        if unknown:
            raise ValueError(f'experimental connector {index} has unknown keys {sorted(unknown)}')
        missing=[k for k in EXPERIMENTAL_CONNECTOR_KEYS if k not in entry]
        if missing:
            raise ValueError(f'experimental connector {index} must name {missing}; wildcards are not allowed')
        if entry['maneuver'] not in ('straight','left','right'):
            raise ValueError(f'experimental connector {index} maneuver must be straight, left or right')
        if isinstance(entry['from_lane'],bool) or not isinstance(entry['from_lane'],int):
            raise TypeError(f'experimental connector {index} from_lane must be an integer')
        if isinstance(entry['to_lane'],bool) or not isinstance(entry['to_lane'],int):
            raise TypeError(f'experimental connector {index} to_lane must be an integer')
        checked.append(entry)
    return checked


def experimental_match(connectors,junction,src,dst,maneuver):
    """Return the allow-list entry that names exactly this candidate, or None."""
    for entry in connectors:
        if (entry['junction']==junction and entry['from_road']==src['road_id']
                and entry['from_lane']==src['lane_index'] and entry['maneuver']==maneuver
                and entry['to_road']==dst['road_id'] and entry['to_lane']==dst['lane_index']):
            return entry
    return None


def allowed_turn(rules,junction,src,dst,maneuver):
    """Optional explicit permissions override candidates (last matching rule wins)."""
    allowed=True
    actual={'junction':junction,'from_road':src['road_id'],'to_road':dst['road_id'],
            'from_lane':src['lane_index'],'to_lane':dst['lane_index'],
            'maneuver':maneuver}
    for rule in rules:
        if all(k not in rule or rule[k]==actual[k] for k in actual):
            allowed=bool(rule.get('allow',True))
    return allowed


def generate(roads,junctions,step=5.0,traffic_side='right',lane_change_lookahead=2,
             turn_step=3.0,turn_rules=None,turn_speed_mps=5.56,straight_junction_speed_mps=8.33,
             *,source_world_sha256=None,lane_policy=None,lane_policy_file=None,
             experimental_connectors=None):
    if step<=0 or turn_step<=0:
        raise ValueError('step lengths must be positive')
    rules=turn_rules or []
    experimental=load_experimental_connectors(experimental_connectors)
    nodes,edges={},[]
    lane_tracks={}
    incoming=defaultdict(list)
    outgoing=defaultdict(list)

    def add_edge(a,b,kind,speed,**extra):
        edge={'from':a,'to':b,'type':kind,'speed_mps':round(float(speed),4)}
        edge.update(extra)
        edges.append(edge)

    for road_id,road in roads.items():
        center=resample_line(road['centerline'],step)
        n=road['number_of_lanes']
        nf=road['number_of_forward_lanes']
        road['length_m']=round(sum(distance(a,b) for a,b in pairwise(center)),3)
        road['lane_ids']=[]
        for direction,num in (('F',nf),('B',n-nf)):
            for lane_index in range(num):
                lane_id=f'{road_id}:{direction}{lane_index}'
                pts=lane_polyline(center,n,nf,lane_index,direction,road['width_m'],traffic_side)
                ids=[]
                road_s=0.0
                lane_length=sum(distance(a,b) for a,b in pairwise(pts))
                for i,p in enumerate(pts):
                    if i>0:
                        road_s += distance(pts[i-1],p)
                    if i==0: a,b=pts[0],pts[1]
                    elif i==len(pts)-1: a,b=pts[-2],pts[-1]
                    else: a,b=pts[i-1],pts[i+1]
                    yaw=heading(a,b)
                    nid=f'{lane_id}:{i:05d}'
                    nodes[nid]={
                        'id':nid,'x':round(p[0],4),'y':round(p[1],4),'z':round(p[2],4),
                        'heading_rad':round(yaw,6),
                        'heading_deg':round(math.degrees(yaw),3),
                        'kind':get_node_kind(pts,i),
                        'road_id':road_id,'lane_id':lane_id,
                        'lane_index':lane_index,'direction':direction,
                        'speed_mps':road['speed_mps'],
                        'speed_kmh':round(road['speed_mps']*3.6,2),
                        'road_s_m':round(road_s if direction=='F' else lane_length-road_s,4),
                        'junction_id':None,'maneuver':None
                    }
                    ids.append(nid)
                    if i>0:
                        add_edge(ids[i-1],nid,'follow',road['speed_mps'])
                lane_tracks[(road_id,direction,lane_index)]=ids
                road['lane_ids'].append(lane_id)
                start=road['start_junction'] if direction=='F' else road['end_junction']
                end=road['end_junction'] if direction=='F' else road['start_junction']
                if start:
                    outgoing[start].append({'road_id':road_id,'direction':direction,
                                            'lane_index':lane_index,'lane_count':num,
                                            'id':ids[0]})
                if end:
                    incoming[end].append({'road_id':road_id,'direction':direction,
                                          'lane_index':lane_index,'lane_count':num,
                                          'id':ids[-1]})
        # candidate lane changes, not hard lane permissions: 2 points ahead,
        # never in the start/end portion of the road (close to junctions).
        for direction,num in (('F',nf),('B',n-nf)):
            for lane_index in range(num):
                ids=lane_tracks[(road_id,direction,lane_index)]
                for adj_index in (lane_index-1,lane_index+1):
                    if adj_index<0 or adj_index>=num:
                        continue
                    adj=lane_tracks[(road_id,direction,adj_index)]
                    margin=max(2,lane_change_lookahead)
                    for i in range(margin,len(ids)-margin-lane_change_lookahead):
                        destination_i=i+lane_change_lookahead
                        edge_type=('change_left' if adj_index>lane_index else 'change_right')
                        # lane index 0 = outer right, so a greater index is left
                        add_edge(ids[i],adj[destination_i],edge_type,
                                 road['speed_mps'],candidate=True,
                                 from_lane_id=f'{road_id}:{direction}{lane_index}',
                                 to_lane_id=f'{road_id}:{direction}{adj_index}',
                                 crossing_side='left' if adj_index>lane_index else 'right')

    junction_count=0
    turn_counts=Counter()
    for jid in sorted(set(incoming)|set(outgoing)):
        if jid not in junctions:
            # Fail loudly: connections without a declared junction are suspect.
            raise ValueError(f'Road refers to missing Crossroad: {jid}')
        joint_roads=set(junctions[jid]['connected_road_ids'])
        sources=[x for x in incoming[jid] if not joint_roads or x['road_id'] in joint_roads]
        targets=[x for x in outgoing[jid] if not joint_roads or x['road_id'] in joint_roads]
        for src in sources:
            s=nodes[src['id']]
            a=s['heading_rad']
            for dst in targets:
                if src['road_id']==dst['road_id']:
                    continue
                e=nodes[dst['id']]
                angle=norm_angle(e['heading_rad']-a)
                if abs(angle)>math.radians(150):
                    continue  # No U-turn by default
                if abs(angle)<math.radians(35):
                    maneuver='straight'
                else:
                    maneuver='right' if angle<0 else 'left'
                # Explicit experimental allow-list: names one exact candidate. It restores
                # only that candidate past the base filters below; nothing else is relaxed.
                experiment=experimental_match(experimental,jid,src,dst,maneuver)
                if experiment is None:
                    if maneuver=='straight':
                        # map same relative lane to nearest existing lane
                        expected=(src['lane_index']+.5)*dst['lane_count']/src['lane_count']-.5
                        if dst['lane_index'] != max(0,min(dst['lane_count']-1,round(expected))):
                            continue
                    elif maneuver=='right':
                        # default: outermost right incoming lane can turn into any
                        # target lane, to support selectable target lanes at junctions
                        if src['lane_index']!=0:
                            continue
                    else:
                        # leftmost approach => leftmost target, avoid broad crossing
                        if src['lane_index']!=src['lane_count']-1 or dst['lane_index']!=dst['lane_count']-1:
                            continue
                if not allowed_turn(rules,jid,src,dst,maneuver):
                    continue
                start=(s['x'],s['y'],s['z'])
                end=(e['x'],e['y'],e['z'])
                curved=cubic_curve(start,a,end,e['heading_rad'],turn_step)
                junction_count+=1
                turn_counts[maneuver]+=1
                connector_id=f'{jid}:C{junction_count:05d}'
                speed=min(s['speed_mps'],e['speed_mps'],
                          straight_junction_speed_mps if maneuver=='straight' else turn_speed_mps)
                prev=src['id']
                for k,p in enumerate(curved[1:-1],1):
                    before=curved[k-1]
                    after=curved[k+1]
                    nid=f'{connector_id}:{k:04d}'
                    nodes[nid]={
                        'id':nid,'x':round(p[0],4),'y':round(p[1],4),'z':round(p[2],4),
                        'heading_rad':round(heading(before,after),6),
                        'heading_deg':round(math.degrees(heading(before,after)),3),
                        'kind':'straight' if maneuver=='straight' else 'curve',
                        'road_id':None,'lane_id':None,'lane_index':None,
                        'direction':None,'speed_mps':round(speed,4),
                        'speed_kmh':round(speed*3.6,2),
                        'junction_id':jid,'maneuver':maneuver,
                        'from_lane_id':s['lane_id'],'to_lane_id':e['lane_id']
                    }
                    add_edge(prev,nid,maneuver,speed,junction_id=jid,
                             from_lane_id=s['lane_id'],to_lane_id=e['lane_id'],
                             **({'experimental_rule':experiment.get('rationale', 'explicit_allow_list')} if experiment else {}))
                    prev=nid
                add_edge(prev,dst['id'],maneuver,speed,junction_id=jid,
                         from_lane_id=s['lane_id'],to_lane_id=e['lane_id'],
                         **({'experimental_rule':experiment.get('rationale', 'explicit_allow_list')} if experiment else {}))
    # Expose per-lane tracks for indexing, neighbour queries and lane guidance.
    lanes={}
    for (rid,direction,idx),ids in lane_tracks.items():
        r=roads[rid]
        count=(r['number_of_forward_lanes'] if direction=='F'
               else r['number_of_lanes']-r['number_of_forward_lanes'])
        lanes[f'{rid}:{direction}{idx}']={
            'road_id':rid,'direction':direction,'lane_index':idx,
            'speed_mps':r['speed_mps'],
            'waypoint_ids':ids,
            'adjacent_left_lane':f'{rid}:{direction}{idx+1}' if idx+1<count else None,
            'adjacent_right_lane':f'{rid}:{direction}{idx-1}' if idx>0 else None,
            'from_junction':r['start_junction'] if direction=='F' else r['end_junction'],
            'to_junction':r['end_junction'] if direction=='F' else r['start_junction']
        }
    for node in nodes.values():
        node['type']=(node['maneuver']+'_turn' if node['maneuver'] in ('left','right')
                      else 'junction_straight' if node['maneuver']=='straight'
                      else node['kind'])
    # compact successor and predecessor arrays for direct use in a planner
    for node in nodes.values():
        node['next']=[]
        node['previous']=[]
    for ed in edges:
        nodes[ed['from']]['next'].append(ed['to'])
        nodes[ed['to']]['previous'].append(ed['from'])
    # serialize without gigantic detailed raw centerline, but preserve it in roads
    summary={
        'roads':len(roads),'junctions':len(junctions),
        'lane_tracks':len(lane_tracks),'waypoints':len(nodes),
        'edges':len(edges),'intersection_connectors':junction_count,
        'intersection_maneuvers':dict(turn_counts),
        'edge_types':dict(Counter(e['type'] for e in edges)),
        'waypoint_kinds':dict(Counter(n['kind'] for n in nodes.values()))
    }
    graph={'schema_version':1,'coordinate_system':'Webots world XY in metres, yaw from +X counterclockwise',
            'traffic_side':traffic_side,'waypoint_spacing_m':step,
            'junction_policy':'candidate movements; check lane markings, traffic lights and safety before execution',
            'summary':summary,'roads':roads,'junctions':junctions,'lanes':lanes,
            'waypoints':nodes,'edges':edges,
            'source_world_sha256':None,
            'lane_boundaries':[],
            'lane_change_map':{'schema_version':POLICY_SCHEMA_VERSION,'valid':False,
                               'reason':'policy_not_supplied','boundary_count':0}}
    if lane_policy is not None and lane_policy_file is not None:
        graph['source_world_sha256']=source_world_sha256
        attach_policy(graph,lane_policy,lane_policy_file)
    elif source_world_sha256 is not None:
        graph['source_world_sha256']=source_world_sha256
    return graph


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('world',type=Path,help='Webots .wbt path')
    p.add_argument('-o','--output',type=Path,help='JSON output path (default: worldname_waypoints.json)')
    p.add_argument('--spacing',type=float,default=5.,help='road waypoint spacing in metres')
    p.add_argument('--turn-spacing',type=float,default=3.,help='intersection connector spacing in metres')
    p.add_argument('--traffic-side',choices=['right','left'],default='right',help='which side of a two-way Road carries forward lanes')
    p.add_argument('--turn-rules',type=Path,help='optional explicit junction permission overrides JSON')
    p.add_argument('--experimental-connectors',type=Path,
                   help='explicit allow-list of exact junction connectors to restore (JSON); not a wildcard')
    p.add_argument('--turn-speed',type=float,default=5.56,help='max left/right speed (m/s)')
    p.add_argument('--straight-junction-speed',type=float,default=8.33,help='max junction straight speed (m/s)')
    p.add_argument('--lane-change-policy',type=Path,
                   help='versioned policy JSON; defaults to <world>.lane_change_policy.json')
    p.add_argument('--destination-graph-template',type=Path,
                   help='merge checked destination connectors when road geometry is unchanged')
    args=p.parse_args()
    roads,junctions=parse_world(args.world)
    policy_path=args.lane_change_policy or policy_path_for_world(args.world)
    try:
        lane_policy=json.loads(policy_path.read_text(encoding='utf-8'))
    except (OSError,ValueError,TypeError):
        lane_policy=None
    world_hash=sha256_file(args.world)
    graph=generate(roads,junctions,args.spacing,args.traffic_side,
                   turn_step=args.turn_spacing,turn_rules=load_turn_rules(args.turn_rules),
                   turn_speed_mps=args.turn_speed,
                   straight_junction_speed_mps=args.straight_junction_speed,
                   source_world_sha256=world_hash,
                   lane_policy=lane_policy,
                   lane_policy_file=policy_path if lane_policy is not None else None,
                   experimental_connectors=load_experimental_connectors(args.experimental_connectors))
    if args.destination_graph_template is not None:
        from merge_navigation_destinations import merge_navigation_destinations
        template=json.loads(args.destination_graph_template.read_text(encoding='utf-8'))
        graph=merge_navigation_destinations(graph,template)
    output=args.output or args.world.with_name(args.world.stem+'_waypoints.json')
    output.parent.mkdir(parents=True,exist_ok=True)
    with output.open('w',encoding='utf-8') as f:
        json.dump(graph,f,indent=2,ensure_ascii=False)
        f.write('\n')
    print(json.dumps(graph['summary'],indent=2,ensure_ascii=False))
    print('Written:',output)

if __name__=='__main__':
    main()
