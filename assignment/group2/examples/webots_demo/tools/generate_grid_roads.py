#!/usr/bin/env python3
"""Generate Webots A-E / 1-5 road-only and intersection-refined worlds.

Follows the previous Group 2 City Demo approach: Road/Crossroad nodes provide topology,
while flat custom meshes supply asphalt and road markings (Road.road FALSE).
Road surface includes lane direction arrows and speed-limit roundels.
Includes roadside parking bays, static cars and working traffic lights in Stage 2.

Run from repository root:
  python examples/webots_demo/tools/generate_grid_roads.py

This makes two worlds: stage1 road layout and stage2 optimized junction geometry.
Edit VERTICAL_LANES and HORIZONTAL_LANES to change the network; speed limits follow lane count.
"""
from __future__ import annotations

import argparse
import json
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass
from itertools import tee
from math import atan2, cos, hypot, pi, sin
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from authored_city_mesh import MANIFEST as CITY_MESH_MANIFEST
from authored_city_mesh import apply_authored_city_mesh
from lane_change_map import build_policy, policy_path_for_world


def pairwise(iterable):
    """Yield consecutive pairs, compatible with Python 3.9+."""
    first, second = tee(iterable)
    next(second, None)
    return zip(first, second)


LANE_WIDTH = 3.5
TRAFFIC_SIDE = "left"  # Australia: vehicles keep to the left
GRID_STEP = 150.0  # longer blocks: 150 m between grid points (previously 80 m)
JUNCTION_REACH = 23.0
CORNER_RADIUS = 5.4

# Match the "TRUE_TRANSVERSE_ZEBRA_CROSSWALKS" marking style in the
# previous city-world reference.  Each bar runs ALONG the road for 3.9 m;
# the bars are repeated ACROSS the full road width, with visible asphalt
# gaps.  Wide roads automatically receive more bars than narrow roads.
ZEBRA_LENGTH_M = 3.90      # long axis of each stripe, along the road
ZEBRA_BAR_WIDTH_M = 0.82   # width of stripe across the road
ZEBRA_GAP_M = 0.55         # lateral gap between neighbouring stripes
ZEBRA_EDGE_MARGIN_M = 0.35
ZEBRA_SETBACK_M = 2.70     # between intersection arm end and zebra near edge
STOP_LINE_GAP_M = 2.30    # clear asphalt between crossing and stop line
STOP_LINE_WIDTH_M = 0.52

# Numbers are lanes PER DIRECTION; every road is two-way.
# From bottom to top: 1->2, 2->3, 3->4, 4->5.
VERTICAL_LANES = {
    'B': [1, 2, 3, 2],
    'C': [2, 3, 4, 3],
    'D': [3, 4, 3, 2],
}
# From left to right: A->B, B->C, C->D, D->E.
HORIZONTAL_LANES = {
    2: [2, 3, 4, 3],
    3: [3, 2, 1, 2],
    4: [4, 3, 2, 1],
}
SPEED_BY_LANES = {1: 30, 2: 50, 3: 60, 4: 80}

# Taken from the supplied city map's principal road surface colours.
ASPHALT = '0.145 0.16 0.185'
WHITE = '0.94 0.95 0.92'
YELLOW = '0.96 0.74 0.12'
CONCRETE = '0.51 0.54 0.54'
CURB = '0.73 0.75 0.72'

# Road top is ~0.02 m. Sidewalk and curb have actual vertical side meshes.
SIDEWALK_Z = 0.158    # about 14 cm above the road
CURB_Z = 0.171        # curb lip 1.3 cm above the sidewalk
CURB_WIDTH = 0.24
CURB_BOTTOM_Z = 0.021
ROAD_LINE_INSET = 0.20
SIDEWALK_WIDTH = 4.20
CORNER_SAMPLES = 48
ARROW_DISTANCE_TO_JUNCTION = 18.0
# Align each speed roundel with the arrow painted in the opposite-direction
# lane group. This is a longitudinal alignment, not a change of lane or
# texture orientation. For a segment of length L, the opposite arrow sits
# L - ARROW_DISTANCE_TO_JUNCTION back from this direction's approach end.
SPEED_ALIGNMENT_OFFSET_M = 0.0

# Parking pull-outs occupy the shoulder outside the driving lanes.
PARKING_DEPTH_M = 3.50
PARKING_SETBACK_M = 24.0
PARKING_TAPER_M = 7.0
PARKING_BAY_LENGTH_M = 8.25
PARKING_BAY_LINE_WIDTH_M = 0.12
PARKED_CARS_PER_POCKET = 2
VEHICLE_PROTOS = ('ToyotaPriusSimple', 'TeslaModel3Simple',
                  'CitroenCZeroSimple', 'LincolnMKZSimple',
                  'RangeRoverSportSVRSimple')
CAR_COLORS = ('0.75 0.15 0.18', '0.15 0.35 0.62', '0.81 0.83 0.84',
              '0.21 0.24 0.29', '0.19 0.47 0.36', '0.72 0.68 0.48')


def fmt(n):
    return f'{n:.5f}'.rstrip('0').rstrip('.') if isinstance(n, float) else str(n)


def grid_xy(col, row):
    return (GRID_STEP * ('ABCDE'.index(col) - 2), GRID_STEP * (row - 3))


@dataclass
class RoadData:
    id: str
    start: tuple[float, float]
    end: tuple[float, float]
    start_junction: str
    end_junction: str
    lanes_each_way: int
    speed_kmh: int
    axis: str

    @property
    def width(self):
        return 2 * self.lanes_each_way * LANE_WIDTH

    @property
    def vector(self):
        dx, dy = self.end[0]-self.start[0], self.end[1]-self.start[1]
        length = hypot(dx,dy)
        return dx/length,dy/length



def build_roads():
    roads = []
    connected = {f'G_{c}{r}': [] for c in 'BCD' for r in (2,3,4)}
    for c in 'BCD':
        for row in range(1,5):
            a,b = grid_xy(c,row),grid_xy(c,row+1)
            j0 = f'G_{c}{row}' if row in (2,3,4) else ''
            j1 = f'G_{c}{row+1}' if row+1 in (2,3,4) else ''
            r = RoadData(f'G_V_{c}_{row}_{row+1}',a,b,j0,j1,
                         VERTICAL_LANES[c][row-1],SPEED_BY_LANES[VERTICAL_LANES[c][row-1]],'V')
            roads.append(r)
            for j in (j0,j1):
                if j: connected[j].append(r.id)
    for row in (2,3,4):
        for i in range(4):
            c0,c1 = 'ABCDE'[i:i+2]
            a,b = grid_xy(c0,row),grid_xy(c1,row)
            j0 = f'G_{c0}{row}' if c0 in 'BCD' else ''
            j1 = f'G_{c1}{row}' if c1 in 'BCD' else ''
            r = RoadData(f'G_H_{row}_{c0}_{c1}',a,b,j0,j1,
                         HORIZONTAL_LANES[row][i],SPEED_BY_LANES[HORIZONTAL_LANES[row][i]],'H')
            roads.append(r)
            for j in (j0,j1):
                if j: connected[j].append(r.id)
    return roads, connected


class Mesh:
    """Material-batched 2-D polygons, output as Webots-compatible IndexedFaceSet."""
    def __init__(self):
        self.parking_cars=[]
        self.parking_bays=[]
        self.layers=defaultdict(list)
        self.wall_layers=defaultdict(list)
        self.closed_surface_counts=defaultdict(int)
        self.speed_decals=[]
        self.bottom_layers=defaultdict(list)

    def polygon(self, name, xy, z):
        if len(xy)<3:return
        xy = list(xy)
        area=sum(xy[i][0]*xy[(i+1)%len(xy)][1] - xy[(i+1)%len(xy)][0]*xy[i][1]
                 for i in range(len(xy)))
        if abs(area)<1e-8: return
        if area<0:xy.reverse()
        self.layers[name].append((xy,z))

    def rectangle(self, name, a, b, width, z):
        dx,dy=b[0]-a[0],b[1]-a[1]
        length=hypot(dx,dy)
        if length<1e-6:return
        ux,uy=dx/length,dy/length
        nx,ny=-uy*width/2,ux*width/2
        self.polygon(name,[(a[0]+nx,a[1]+ny),(b[0]+nx,b[1]+ny),
                           (b[0]-nx,b[1]-ny),(a[0]-nx,a[1]-ny)],z)

    def wall(self, name, a, b, z_bottom, z_top, outward=None):
        # Orient the face towards the outside of the sidewalk/curb strip.
        if hypot(b[0]-a[0], b[1]-a[1]) < 1e-7:
            return
        reverse=False
        if outward is not None:
            nx,ny = b[1]-a[1], a[0]-b[0]
            reverse = nx*outward[0]+ny*outward[1] < 0
        self.wall_layers[name].append((a,b,z_bottom,z_top,reverse))

    def ribbon(self, name, path, width, z):
        """Draw a continuous stroked polyline using shared mitered joints.

        One single band avoids tiny gaps where separately drawn rectangles meet.
        """
        if len(path) < 2:
            return
        normals=[]
        for a,b in pairwise(path):
            vx,vy=b[0]-a[0],b[1]-a[1]
            length=hypot(vx,vy)
            normals.append((-vy/length,vx/length))
        left=[];right=[]
        for i,pt in enumerate(path):
            if i==0:
                nx,ny=normals[0]
                miter=width/2
            elif i==len(path)-1:
                nx,ny=normals[-1]
                miter=width/2
            else:
                ax,ay=normals[i-1];bx,by=normals[i]
                hx,hy=ax+bx,ay+by
                h=hypot(hx,hy)
                nx,ny=(hx/h,hy/h) if h>1e-8 else (bx,by)
                dot=max(.5,nx*bx+ny*by)
                miter=width/(2*dot)
            left.append((pt[0]+nx*miter,pt[1]+ny*miter))
            right.append((pt[0]-nx*miter,pt[1]-ny*miter))
        # Use quads per segment, sharing the EXACT vertices at each joint.
        # This also avoids concave polygon fan-triangulation artifacts.
        for i in range(len(path)-1):
            self.polygon(name,[left[i],right[i],right[i+1],left[i+1]],z)

    def sealed_strip(self, name, inner, outer, bottom, top):
        # Full top, bottom, inward/outward vertical walls and terminal caps.
        assert len(inner)==len(outer) and len(inner)>=2
        for i in range(len(inner)-1):
            i0,i1=inner[i],inner[i+1]
            o0,o1=outer[i],outer[i+1]
            self.polygon(name,[i0,i1,o1,o0],top)
            self.bottom_layers[name].append((i0,i1,o1,o0,bottom))
            vec=((i0[0]+i1[0]-o0[0]-o1[0])/2,
                 (i0[1]+i1[1]-o0[1]-o1[1])/2)
            self.wall(name,i0,i1,bottom,top,outward=vec)
            self.wall(name,o0,o1,bottom,top,outward=(-vec[0],-vec[1]))
            self.closed_surface_counts[name]+=1
        self.wall(name,inner[0],outer[0],bottom,top,
                  outward=(inner[0][0]-inner[1][0],inner[0][1]-inner[1][1]))
        self.wall(name,inner[-1],outer[-1],bottom,top,
                  outward=(inner[-1][0]-inner[-2][0],inner[-1][1]-inner[-2][1]))

    def render(self):
        codes={'asphalt':ASPHALT,'yellow':YELLOW,'white':WHITE,
               'concrete':CONCRETE,'curb':CURB,'zebra':WHITE, 'label':'0.12 0.18 0.17',
               'arrows':WHITE, 'parking_lines':WHITE}
        nodes=[]
        for layer,polygons in self.layers.items():
            points=[]; faces=[]
            for poly,z in polygons:
                start=len(points)
                points.extend((x,y,z) for x,y in poly)
                for j in range(1,len(poly)-1): faces.append((start,start+j,start+j+1))
            coords=',\n        '.join(' '.join(fmt(v) for v in xyz) for xyz in points)
            inds=', '.join(f'{a} {b} {c} -1' for a,b,c in faces)
            nodes.append(f'''DEF GRID_{layer.upper()} Shape {{
  appearance PBRAppearance {{ baseColor {codes[layer]} roughness 0.92 metalness 0 {'emissiveColor 0.18 0.18 0.18' if layer == 'zebra' else ''} }}
  geometry IndexedFaceSet {{
    coord Coordinate {{ point [
        {coords}
    ] }}
    coordIndex [ {inds} ]
    solid FALSE
  }}
  castShadows FALSE
}}''')
        for layer,walls in self.wall_layers.items():
            vertices=[];tris=[]
            for a,b,zlow,zhigh,reverse in walls:
                start=len(vertices)
                vertices.extend([(a[0],a[1],zlow),(b[0],b[1],zlow),
                                 (b[0],b[1],zhigh),(a[0],a[1],zhigh)])
                if reverse:
                    tris.extend([(start,start+2,start+1),(start,start+3,start+2)])
                else:
                    tris.extend([(start,start+1,start+2),(start,start+2,start+3)])
            coords=',\n        '.join(' '.join(fmt(n) for n in xyz) for xyz in vertices)
            inds=', '.join(f'{a} {b} {c} -1' for a,b,c in tris)
            nodes.append(f'''DEF GRID_{layer.upper()}_VERTICAL Shape {{
  appearance PBRAppearance {{ baseColor {codes[layer]} roughness 0.92 metalness 0 }}
  geometry IndexedFaceSet {{
    coord Coordinate {{ point [
        {coords}
    ] }}
    coordIndex [ {inds} ]
    solid FALSE
  }}
  castShadows TRUE
}}''')
        # Bottom caps face the ground, closing each individual 3D strip.
        for layer, quads in self.bottom_layers.items():
            verts=[]; tris=[]
            for a,b,c,d,z in quads:
                n=len(verts)
                verts.extend([(p[0],p[1],z) for p in (a,b,c,d)])
                area=sum(q[0]*r[1]-r[0]*q[1] for q,r in
                         zip((a,b,c,d),(b,c,d,a)))
                if area>=0:
                    tris.extend([(n,n+2,n+1),(n,n+3,n+2)])
                else:
                    tris.extend([(n,n+1,n+2),(n,n+2,n+3)])
            coords=',\n        '.join(' '.join(fmt(q) for q in v) for v in verts)
            inds=', '.join(f'{a} {b} {c} -1' for a,b,c in tris)
            nodes.append(f'''DEF GRID_{layer.upper()}_BOTTOM Shape {{
  appearance PBRAppearance {{ baseColor {codes[layer]} roughness 0.92 metalness 0 }}
  geometry IndexedFaceSet {{
    coord Coordinate {{ point [ {coords} ] }}
    coordIndex [ {inds} ]
    solid FALSE
  }}
  castShadows FALSE
}}''')
        nodes.extend(render_speed_decals(self.speed_decals))
        return '\n'.join(nodes)


def segment_ends(r):
    ux,uy=r.vector
    aa=JUNCTION_REACH if r.start_junction else 0.0
    bb=JUNCTION_REACH if r.end_junction else 0.0
    start=(r.start[0]+ux*aa,r.start[1]+uy*aa)
    end=(r.end[0]-ux*bb,r.end[1]-uy*bb)
    return start,end



def parking_sides(index):
    """Alternating curbside parking, with pockets on both sides in some blocks."""
    primary = -1 if index % 2 == 0 else 1
    return (primary,-primary) if index % 5 == 0 else (primary,)


def parking_profile(length):
    start = PARKING_SETBACK_M
    stop = length - PARKING_SETBACK_M
    if stop - start < 3 * PARKING_BAY_LENGTH_M:
        return None
    return ([0., start-PARKING_TAPER_M,start,stop,
             stop+PARKING_TAPER_M,length],
            [0.,0.,PARKING_DEPTH_M,PARKING_DEPTH_M,0.,0.])


def add_parking_stalls(mesh, road, index, side, a, u, perp, start, stop):
    usable=stop-start
    count=max(3,int(usable/PARKING_BAY_LENGTH_M))
    spacing=usable/count
    half=road.width/2
    def pos(t,lateral):
        return (a[0]+u[0]*t+perp[0]*lateral,
                a[1]+u[1]*t+perp[1]*lateral)
    for k in range(count+1):
        t=start+k*spacing
        line_start=pos(t,side*(half+.14))
        line_end=pos(t,side*(half+PARKING_DEPTH_M-.20))
        mesh.rectangle('parking_lines',line_start,line_end,
                       PARKING_BAY_LINE_WIDTH_M,.073)
    mesh.parking_bays.append((road.id,side,count))
    indices=list(dict.fromkeys([1,count-2,count//2]))[:PARKED_CARS_PER_POCKET]
    for k,slot in enumerate(indices):
        x,y=pos(start+(slot+.5)*spacing,side*(half+PARKING_DEPTH_M/2))
        yaw=atan2(u[1],u[0])+(pi if side<0 else 0)
        model=VEHICLE_PROTOS[(index*7+k*3+(side>0))%len(VEHICLE_PROTOS)]
        color=CAR_COLORS[(index+k*2+(2 if side>0 else 0))%len(CAR_COLORS)]
        mesh.parking_cars.append((road.id,side,slot,x,y,yaw,model,color))


def render_parked_cars(cars):
    """Match the stationary Simple vehicle PROTOs used in the original city-world reference."""
    result=[]
    for n,(road_id,side,slot,x,y,yaw,model,color) in enumerate(cars,1):
        result.append(f"""DEF GRID_PARKED_{n:03d} {model} {{
  translation {fmt(x)} {fmt(y)} 0.4
  rotation 0 0 1 {fmt(yaw)}
  color {color}
  name \"parked_grid_{n:03d}\"
}}""")
    return '\n'.join(result)

def road_meshes(mesh, roads, optimized):
    for road_index,r in enumerate(roads):
        a,b=segment_ends(r)
        # Stage 1: draw the road body across the intersections as a first pass.
        # Stage 2: keep the body trimmed at junction edges, then use junction patches.
        surface_a,surface_b=(a,b) if optimized else (r.start,r.end)
        mesh.rectangle('asphalt',surface_a,surface_b,r.width,0.021)
        # Sidewalks/kerbs run alongside the road and meet the junction corner
        # pads.  Drawing them only in the refined stage makes it easy to see
        # the road-only geometry before junction detailing is introduced.
        if optimized:
            # Curbs and sidewalks follow a shared lateral profile, shifted
            # outwards around inset parking pockets. The profile returns to
            # zero at both road ends, so it joins the junction corner exactly.
            ux0,uy0=r.vector
            perp=(-uy0,ux0)
            length=hypot(b[0]-a[0],b[1]-a[1])
            for side in (-1,1):
                pocket=parking_profile(length) if side in parking_sides(road_index) else None
                stations,depths = pocket if pocket else ([0.,length],[0.,0.])
                def shifted(d, a=a, ux0=ux0, uy0=uy0, perp=perp, side=side, r=r, stations=stations, depths=depths):
                    return [(a[0]+ux0*t+perp[0]*side*(r.width/2+offset+d),
                             a[1]+uy0*t+perp[1]*side*(r.width/2+offset+d))
                            for t,offset in zip(stations,depths)]
                if pocket:
                    # Flat asphalt stall area with short tapered entry/exit.
                    def pt(t,depth, a=a, ux0=ux0, uy0=uy0, perp=perp, side=side, r=r):
                        return (a[0]+ux0*t+perp[0]*side*(r.width/2+depth),
                                a[1]+uy0*t+perp[1]*side*(r.width/2+depth))
                    for j in range(len(stations)-1):
                        t0,t1=stations[j:j+2]
                        d0,d1=depths[j:j+2]
                        if max(d0,d1)>0:
                            mesh.polygon('asphalt',[pt(t0,0),pt(t1,0),
                                                    pt(t1,d1),pt(t0,d0)],.025)
                    add_parking_stalls(mesh,r,road_index,side,a,(ux0,uy0),
                                      perp,stations[2],stations[3])
                mesh.sealed_strip('curb',shifted(0),shifted(CURB_WIDTH),
                                  CURB_BOTTOM_Z,CURB_Z)
                mesh.sealed_strip('concrete',shifted(CURB_WIDTH),
                                  shifted(CURB_WIDTH+SIDEWALK_WIDTH),
                                  CURB_BOTTOM_Z,SIDEWALK_Z)
        ux,uy=r.vector
        nx,ny=-uy,ux
        # Keep double-yellow centre lines out of the zebra crossing itself.
        # This avoids visually cutting the white stripes in half. At other
        # parts of the road, retain the same solid-yellow style as the city.
        inner_len=hypot(b[0]-a[0],b[1]-a[1])
        centre_sections=[(0.0,inner_len)]
        if optimized:
            cutouts=[]
            near=ZEBRA_SETBACK_M-.15
            far=ZEBRA_SETBACK_M+ZEBRA_LENGTH_M+.15
            if r.start_junction:cutouts.append((near,far))
            if r.end_junction:cutouts.append((inner_len-far,inner_len-near))
            for cut_a,cut_b in cutouts:
                remaining=[]
                for seg_a,seg_b in centre_sections:
                    if cut_a>seg_a:remaining.append((seg_a,min(cut_a,seg_b)))
                    if cut_b<seg_b:remaining.append((max(cut_b,seg_a),seg_b))
                centre_sections=[(aa,bb) for aa,bb in remaining if bb-aa>.2]
        for offset in (-.22,.22):
            for first,last in centre_sections:
                start=(a[0]+ux*first+nx*offset,a[1]+uy*first+ny*offset)
                end=(a[0]+ux*last+nx*offset,a[1]+uy*last+ny*offset)
                mesh.rectangle('yellow',start,end,.13,.046)
        for side in (-1,1):
            offset=side*(r.width/2-.2)
            mesh.rectangle('white',(a[0]+nx*offset,a[1]+ny*offset),
                           (b[0]+nx*offset,b[1]+ny*offset),.14,.045)
        # Same double-yellow centre / dashed-white lanes as the reference world.
        inner_len=hypot(b[0]-a[0],b[1]-a[1])
        for direction in (-1,1):
            for k in range(1,r.lanes_each_way):
                lateral=direction*k*LANE_WIDTH
                for offset in range(3,int(inner_len)-2,10):
                    length=min(4.0,inner_len-offset-2)
                    if length<=0: continue
                    p0=(a[0]+ux*offset+nx*lateral,a[1]+uy*offset+ny*lateral)
                    p1=(p0[0]+ux*length,p0[1]+uy*length)
                    mesh.rectangle('white',p0,p1,.15,.045)


def junction_meshes(mesh,roads,conn):
    by_id={r.id:r for r in roads}
    # Each junction is four approach arms at the REAL width of the connected road.
    # Curved corner infills replace the old fixed-size square intersection slab.
    for j,road_ids in conn.items():
        c,row=j[2],int(j[3])
        x,y=grid_xy(c,row)
        half={'E':None,'W':None,'N':None,'S':None}
        for rid in road_ids:
            r=by_id[rid]
            at_start=(r.start_junction==j)
            # Direction away from junction, independent of forward lane direction.
            u=r.vector
            dx,dy=(u if at_start else (-u[0],-u[1]))
            direction='E' if dx>.5 else 'W' if dx<-.5 else 'N' if dy>.5 else 'S'
            half[direction]=r.width/2
            p=(x+dx*JUNCTION_REACH,y+dy*JUNCTION_REACH)
            mesh.rectangle('asphalt',(x,y),p,r.width,.023)
            # Zebra crossing: follow the provided city demo's TRUE_TRANSVERSE
            # marking pattern, rather than drawing many full-width stop lines.
            # Bars are 3.90 m long ALONG the road and repeat laterally; for
            # 1/2/3/4 lanes per direction this gives 5/10/15/20 stripes.
            ux,uy=dx,dy
            px,py=-uy,ux
            available=r.width-2*ZEBRA_EDGE_MARGIN_M
            count=max(1,int((available+ZEBRA_GAP_M+1e-8)//
                            (ZEBRA_BAR_WIDTH_M+ZEBRA_GAP_M)))
            occupied=count*ZEBRA_BAR_WIDTH_M+(count-1)*ZEBRA_GAP_M
            near=JUNCTION_REACH+ZEBRA_SETBACK_M
            far=near+ZEBRA_LENGTH_M
            middle=(near+far)/2
            for n in range(count):
                lateral=-occupied/2 + ZEBRA_BAR_WIDTH_M/2 + n*(ZEBRA_BAR_WIDTH_M+ZEBRA_GAP_M)
                cx=x+ux*middle+px*lateral
                cy=y+uy*middle+py*lateral
                start=(cx-ux*ZEBRA_LENGTH_M/2,cy-uy*ZEBRA_LENGTH_M/2)
                end=(cx+ux*ZEBRA_LENGTH_M/2,cy+uy*ZEBRA_LENGTH_M/2)
                mesh.rectangle('zebra',start,end,ZEBRA_BAR_WIDTH_M,.088)
            # Separate stop line (only on the INBOUND lanes); it stays clear
            # of the zebra crossing and is never repeated over both directions.
            d=far+STOP_LINE_GAP_M+STOP_LINE_WIDTH_M/2
            sx,sy=x+ux*d,y+uy*d
            # Australian left-hand traffic: inbound (-u) travels on -perp(u).
            start=(sx-px*.38,sy-py*.38)
            end=(sx-px*(r.width/2-.38),sy-py*(r.width/2-.38))
            mesh.rectangle('white',start,end,STOP_LINE_WIDTH_M,.078)
        # Four mirrored corners use the exact same geometry in local (+x,+y)
        # coordinates. No independently shifted curb / sidewalk vertices.
        for sx,sy,vert,horiz in ((1,1,'N','E'),(-1,1,'N','W'),
                                 (-1,-1,'S','W'),(1,-1,'S','E')):
            vh = half[vert] or 0.0    # north/south road half-width (X extent)
            hh = half[horiz] or 0.0   # east/west road half-width (Y extent)
            if vh <= 0 or hh <= 0:
                continue
            radius = min(CORNER_RADIUS, JUNCTION_REACH-max(vh,hh)-1.0)
            if radius <= CURB_WIDTH+SIDEWALK_WIDTH+0.1:
                raise ValueError(f'{j}: corner radius {radius} too small for the sidewalk. '
                                 'Increase JUNCTION_REACH or CORNER_RADIUS.')

            def point(xx, yy, x=x, y=y, sx=sx, sy=sy):
                return (x+sx*xx, y+sy*yy)

            def quad(layer, v, z):
                mesh.polygon(layer, [point(*q) for q in v], z)

            center_x, center_y = vh+radius, hh+radius
            angles = [pi+pi/2*i/CORNER_SAMPLES for i in range(CORNER_SAMPLES+1)]
            def arc_at(rad, center_x=center_x, center_y=center_y, angles=angles, point=point):
                return [point(center_x+rad*cos(t),center_y+rad*sin(t)) for t in angles]

            edge_arc = arc_at(radius)
            curb_outer_arc = arc_at(radius-CURB_WIDTH)
            walk_outer_arc = arc_at(radius-CURB_WIDTH-SIDEWALK_WIDTH)

            # Asphalt infill beside the arcs; concave sidewalk polygons are
            # NEVER triangle-fanned (that was making green/overlapping holes).
            mesh.polygon('asphalt',[point(vh,hh), *edge_arc], .024)

            def band(layer, first, second, height):
                # Each annular quad has consistent matching endpoints, in all
                # four corners, regardless of mirrored axis direction.
                for i in range(CORNER_SAMPLES):
                    mesh.polygon(layer,[first[i],first[i+1],second[i+1],second[i]],height)

            # Closed 3D solids on all four mirrored corners.
            mesh.sealed_strip('curb',edge_arc,curb_outer_arc,
                              CURB_BOTTOM_Z,CURB_Z)
            mesh.sealed_strip('concrete',curb_outer_arc,walk_outer_arc,
                              CURB_BOTTOM_Z,SIDEWALK_Z)

            # Add straight tangent segments inside the junction. They meet the
            # external road segments at exactly JUNCTION_REACH on both axes.
            tangent_north = hh+radius
            tangent_east = vh+radius
            def strip_from_offsets(layer, axis, begin, finish, first, last, height):
                if axis == 'north':
                    quad(layer,[(first,begin),(last,begin),
                                (last,finish),(first,finish)],height)
                else:
                    quad(layer,[(begin,first),(finish,first),
                                (finish,last),(begin,last)],height)

            def straight_wall(layer, axis, distance, begin, finish, lo, hi):
                if axis == 'north':
                    aa,bb=point(distance,begin),point(distance,finish)
                else:
                    aa,bb=point(begin,distance),point(finish,distance)
                mesh.wall(layer,aa,bb,lo,hi)

            for axis,begin,finish,edge in (
                ('north',tangent_north,JUNCTION_REACH,vh),
                ('east',tangent_east,JUNCTION_REACH,hh)):
                def boundary(dist, axis=axis, begin=begin, finish=finish, point=point):
                    if axis=='north':
                        return [point(dist,begin),point(dist,finish)]
                    return [point(begin,dist),point(finish,dist)]
                mesh.sealed_strip('curb',boundary(edge),
                                  boundary(edge+CURB_WIDTH),CURB_BOTTOM_Z,CURB_Z)
                mesh.sealed_strip('concrete',boundary(edge+CURB_WIDTH),
                                  boundary(edge+CURB_WIDTH+SIDEWALK_WIDTH),
                                  CURB_BOTTOM_Z,SIDEWALK_Z)

            # Road-side WHITE edge line: straight tangent -> circular bend ->
            # straight tangent, mirrored identically at all four corners.
            # Ends overlap the road segment's white stripe by 0.4m.
            white_arc = arc_at(radius+ROAD_LINE_INSET)
            north_end=point(vh-ROAD_LINE_INSET, JUNCTION_REACH+0.40)
            east_end=point(JUNCTION_REACH+0.40,hh-ROAD_LINE_INSET)
            mesh.ribbon('white',[north_end,*white_arc,east_end],.14,.052)






def render_speed_decals(decals):
    # Reuse the city-demo 2.55 x 4.35 m elongated texture plane.
    # Local +Y is the vehicle's travel direction.
    nodes=[]
    for idx,(speed,x,y,angle) in enumerate(decals):
        if idx == 0:
            geom = '''DEF GRID_SPEED_TEXTURE_QUAD IndexedFaceSet {
        coord Coordinate { point [
          -1.275 -2.175 0
           1.275 -2.175 0
           1.275  2.175 0
          -1.275  2.175 0
        ] }
        texCoord TextureCoordinate { point [0 0, 1 0, 1 1, 0 1] }
        coordIndex [0 1 2 -1, 0 2 3 -1]
        texCoordIndex [0 1 2 -1, 0 2 3 -1]
        solid FALSE
      }'''
        else:
            geom = 'USE GRID_SPEED_TEXTURE_QUAD'
        nodes.append(f'''DEF GRID_SPEED_DECAL_{idx+1:03d} Pose {{
  translation {fmt(x)} {fmt(y)} 0.090
  rotation 0 0 1 {fmt(angle)}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColorMap ImageTexture {{ url [ "../textures/speed_{speed}_road.png" ] }}
        roughness 1
        metalness 0
      }}
      geometry {geom}
      castShadows FALSE
    }}
  ]
}}''')
    return nodes



def road_markings(mesh, roads):
    """White turning arrows and red-circle speed markers per travel lane.

    Australian left-hand traffic: forward lanes run on the left side of the
    Road's forward vector. Lane 0 is rightmost (inner near center), the last
    lane index is outer left. Right turns use inner lanes; left turns outer.
    """
    counts=Counter()
    for road in roads:
        a,b=segment_ends(road)
        ux,uy=road.vector
        length=hypot(b[0]-a[0],b[1]-a[1])
        if length < 2*ARROW_DISTANCE_TO_JUNCTION + 10:
            continue
        for forward in (True,False):
            # The forward direction is along Road.wayPoints, backward is reverse.
            travel=(ux,uy) if forward else (-ux,-uy)
            left=(-travel[1],travel[0])
            road_end=b if forward else a
            has_junction=bool(road.end_junction if forward else road.start_junction)
            for lane in range(road.lanes_each_way):
                # Lane 0 = rightmost *within* each direction: near centre in LHT.
                # Each travel direction occupies the LEFT half of the road.
                sign_base=(lane+.5)*LANE_WIDTH
                base=(road_end[0]+left[0]*sign_base,
                      road_end[1]+left[1]*sign_base)
                def at(distance, base=base, travel=travel):
                    return (base[0]-travel[0]*distance,base[1]-travel[1]*distance)
                def transform(center, right, along, travel=travel):
                    # local (+right,+forward)
                    return (center[0]+travel[1]*right+travel[0]*along,
                            center[1]-travel[0]*right+travel[1]*along)
                def poly(layer, center, coords, z):
                    mesh.polygon(layer,[transform(center,rx,fy) for rx,fy in coords],z)
                if has_junction:
                    c=at(ARROW_DISTANCE_TO_JUNCTION)
                    # Straight arrow: stem plus pointed head.
                    poly('arrows',c,[(-.19,-2.2),(.19,-2.2),(.19,.62),(-.19,.62)],.081)
                    poly('arrows',c,[(-.82,.62),(.82,.62),(0,1.85)],.081)
                    # Split off a left/right branch only where lane turn candidates
                    # exist; arrows intentionally never point into wrong-way lanes.
                    if lane==0:
                        poly('arrows',c,[(0,-.1),(1.12,-.1),(1.12,.26),(0,.26)],.082)
                        poly('arrows',c,[(.82,-.58),(1.68,.08),(.82,.72)],.082)
                    if lane==road.lanes_each_way-1:
                        poly('arrows',c,[(0,-.1),(-1.12,-.1),(-1.12,.26),(0,.26)],.082)
                        poly('arrows',c,[(-.82,-.58),(-1.68,.08),(-.82,.72)],.082)
                    counts['arrows']+=1
                # Ground PNG, centered in the correct travel-direction lane.
                # Place the speed marker level with the arrow in the opposing
                # lanes, near the far end of the same road segment.
                # This also works on boundary segments without a junction at
                # their far end (aligns to the would-be opposing arrow).
                speed_distance = length - ARROW_DISTANCE_TO_JUNCTION + SPEED_ALIGNMENT_OFFSET_M
                c=at(speed_distance)
                angle=atan2(travel[1],travel[0])-pi/2
                mesh.speed_decals.append((road.speed_kmh,c[0],c[1],angle))
                counts['speed_markers']+=1
    return counts


# 5x7 map-label glyphs built as valid IndexedFaceSet polygons.  Webots has
# no VRML `Text` geometry node; using one triggers "Skipped unknown Text node".
GLYPHS = {
    'A': ('01110','10001','10001','11111','10001','10001','10001'),
    'B': ('11110','10001','10001','11110','10001','10001','11110'),
    'C': ('01111','10000','10000','10000','10000','10000','01111'),
    'D': ('11110','10001','10001','10001','10001','10001','11110'),
    'E': ('11111','10000','10000','11110','10000','10000','11111'),
    '1': ('00100','01100','00100','00100','00100','00100','01110'),
    '2': ('01110','10001','00001','00010','00100','01000','11111'),
    '3': ('11110','00001','00001','01110','00001','00001','11110'),
    '4': ('10010','10010','10010','11111','00010','00010','00010'),
    '5': ('11111','10000','10000','11110','00001','00001','11110'),
}


def paint_map_labels(mesh):
    """Add map coordinates as ground meshes, readable without external PROTOs."""
    unit=1.35
    def glyph(ch,x,y):
        rows=GLYPHS[ch]
        for r,bits in enumerate(rows):
            for c,bit in enumerate(bits):
                if bit!='1':continue
                px=x+(c-2)*unit
                py=y+(3-r)*unit
                half=unit*.41
                mesh.polygon('label',[(px-half,py-half),(px+half,py-half),
                                      (px+half,py+half),(px-half,py+half)],.093)
    for ch in 'ABCDE':
        glyph(ch,grid_xy(ch,1)[0],grid_xy(ch,1)[1]-33.)
    for row in range(1,6):
        glyph(str(row),grid_xy('A',row)[0]-33.,grid_xy('A',row)[1])


def road_nodes(roads, conn):
    nodes=[]
    for j,ids in conn.items():
        cx,cy=grid_xy(j[2],int(j[3]))
        ids_string='\n'.join(f'    "{r}"' for r in ids)
        nodes.append(f'''Crossroad {{
  translation {fmt(cx)} {fmt(cy)} 0.012
  name "Grid junction {j[2:]}"
  id "{j}"
  shape []
  connectedRoadIDs [
{ids_string}
  ]
}}''')
    for r in roads:
        a,b=segment_ends(r)
        nodes.append(f'''Road {{
  translation {fmt(a[0])} {fmt(a[1])} 0.016
  name "Grid {r.id} ({r.lanes_each_way} each direction / {r.speed_kmh} km/h)"
  id "{r.id}"
  startJunction "{r.start_junction}"
  endJunction "{r.end_junction}"
  width {fmt(r.width)}
  numberOfLanes {r.lanes_each_way*2}
  numberOfForwardLanes {r.lanes_each_way}
  speedLimit {r.speed_kmh/3.6:.9f}
  lines []
  road FALSE
  rightBorder FALSE
  leftBorder FALSE
  wayPoints [
    0 0 0
    {fmt(b[0]-a[0])} {fmt(b[1]-a[1])} 0
  ]
  splineSubdivision 0
}}''')
    return '\n'.join(nodes)



# Signal heads use the same arrangement as the previous city-world reference:
# 4.5 m pole; vertically stacked red/yellow/green spheres in a black housing.
# Each junction receives one signal for each inbound approach. Lights face
# *outward* along the approach, toward an incoming driver.
# Poles sit in the mid-depth of the rounded sidewalk corner, in front of
# stopped traffic rather than immediately beside the zebra crossing.
TRAFFIC_LIGHT_CORNER_INSET_M = 2.05   # distance into sidewalk from asphalt edge
EGO_START_XY = (-301.68, -148.2)  # actual city world: G_H_2_A_B eastbound lane
EGO_START_HEADING_RAD = 0.0


def traffic_light_sites(roads, conn):
    """Place an inbound-facing signal on its LEFT-hand sidewalk corner.

    Incoming traffic from E sees the SE pole; from N sees NE; from W sees NW;
    from S sees SW.  The pole is inward of the curved curb on the pedestrian
    pad, and remains ahead of the crosswalk/stop line.
    """
    by_id = {road.id: road for road in roads}
    sites = []
    # Incoming drivers are on the left: use the LEFT-side corner relative
    # to incoming driving direction, clear of the junction/zebra crossing.
    corner_for_arm = {'E': (1, -1), 'N': (1, 1),
                      'W': (-1, 1), 'S': (-1, -1)}
    for junction in sorted(conn):
        x, y = grid_xy(junction[2], int(junction[3]))
        half = {}
        arms = {}
        for road_id in conn[junction]:
            road = by_id[road_id]
            u = road.vector
            dx, dy = u if road.start_junction == junction else (-u[0], -u[1])
            arm = ('E' if dx > 0.5 else 'W' if dx < -0.5 else
                   'N' if dy > 0.5 else 'S')
            arms[arm] = (road, dx, dy)
            half[arm] = road.width/2
        for arm, (road, dx, dy) in arms.items():
            sx, sy = corner_for_arm[arm]
            vh = half['N' if sy > 0 else 'S']   # x extent of vertical road
            hh = half['E' if sx > 0 else 'W']   # y extent of horizontal road
            radius = min(CORNER_RADIUS, JUNCTION_REACH-max(vh,hh)-1.0)
            if radius <= CURB_WIDTH + TRAFFIC_LIGHT_CORNER_INSET_M:
                raise ValueError(f'Not enough room at {junction} corner {arm}')
            # 45 degrees along the fillet: exactly between its two tangents.
            # Inward to pedestrian pavement, NOT outward into the asphalt.
            offset = (radius - TRAFFIC_LIGHT_CORNER_INSET_M) / (2**0.5)
            local_x = vh + radius - offset
            local_y = hh + radius - offset
            light_id = f'TL_{junction[2:]}_{arm}'
            sites.append({
                'id': light_id, 'junction': junction, 'arm': arm,
                'road_id': road.id,
                'x': round(x + sx*local_x, 5),
                'y': round(y + sy*local_y, 5),
                'z': SIDEWALK_Z,
                'heading_rad': round(atan2(dy, dx), 8),
                'placement': 'rounded_sidewalk_corner',
                'approach': 'north_south' if arm in 'NS' else 'east_west',
                'lanes_each_direction': road.lanes_each_way,
                'speed_kmh': road.speed_kmh,
            })
    return sites


def render_traffic_signals(sites):
    # Return one Robot containing every independently controlled LED.
    def appearance(color, rough=0.7, metallic=0.05):
        return (f'PBRAppearance {{ baseColor {color} '
                f'roughness {rough} metalness {metallic} }}')

    parts = []
    for site in sites:
        lamp_id = site['id']
        face = []
        for color, z, rgb in (
            ('red', 0.57, '1 0.06 0.035'),
            ('yellow', 0.0, '1 0.62 0.02'),
            ('green', -0.57, '0.05 0.95 0.1'),
        ):
            face.append(f'''Pose {{
  translation 0.251 0 {fmt(z)}
  children [
    LED {{
      name "{lamp_id}_{color}"
      color [ {rgb} ]
      children [ Shape {{
        appearance {appearance('0.03 0.03 0.03',0.3,0)}
        geometry Sphere {{ radius 0.205 }}
      }} ]
    }}
  ]
}}''')
        parts.append(f'''DEF GRID_SIGNAL_{lamp_id} Solid {{
  translation {fmt(site['x'])} {fmt(site['y'])} {fmt(site['z'])}
  children [
    Pose {{
      translation 0 0 2.25
      children [ Shape {{
        appearance {appearance('0.32 0.34 0.36', 0.65, 0.35)}
        geometry Box {{ size 0.2 0.2 4.5 }}
      }} ]
    }}
    Pose {{
      translation 0 0 4.25
      rotation 0 0 1 {fmt(site['heading_rad'])}
      children [
        Shape {{
          appearance {appearance('0.045 0.05 0.06', 0.82, 0.02)}
          geometry Box {{ size 0.43 0.65 1.82 }}
        }}
        {' '.join(face)}
      ]
    }}
  ]
  name "traffic_light_{lamp_id}"
  model "TrafficLight_1pole_1housing_3LED"
}}''')
    return '''DEF GRID_TRAFFIC_SIGNALS Robot {
  children [
''' + '\n'.join(parts) + '''
  ]
  name "grid_traffic_signal_system"
  controller "city_traffic_lights"
}
'''


def write_traffic_light_config(out_dir, sites):
    """Write layout used by the ORIGINAL city_traffic_lights.py controller."""
    path = out_dir / 'traffic_light_positions.json'
    path.parent.mkdir(parents=True, exist_ok=True)
    junctions=[]
    grouped={}
    for site in sites:
        grouped.setdefault(site['junction'], []).append(site)
    for i, (junction, signals) in enumerate(sorted(grouped.items())):
        center=grid_xy(junction[2],int(junction[3]))
        junctions.append({
            'id':junction, 'index':i,'center':list(center),
            'offset_s':(i%3)*4.0,
            'signals':[{
                'name_prefix':s['id'],
                'axis':'NS' if s['arm'] in 'NS' else 'EW',
                'approach':s['arm'],
                'road_id':s['road_id'],
                'position':[s['x'],s['y'],s['z']],
                'facing_rad':s['heading_rad'],
                # Generated worlds place one head per approach. A world that
                # gains a second physical head must be re-inventoried with
                # tools/extract_traffic_light_layout.py; the checked-in
                # production layout is regression-tested against its world.
                'heads':[{
                    'head_id':s['id'],
                    'node_name':'traffic_light_'+s['id'],
                    'position':[s['x'],s['y'],s['z']],
                    'facing_rad':s['heading_rad'],
                    'role':'primary',
                }],
            } for s in signals]
        })
    path.write_text(json.dumps({
        'schema':'grid-compatible-v1',
        'controller':'city_traffic_lights',
        'traffic_side':'left-hand',
        'junctions':junctions,
    },indent=2)+'\n',encoding='utf-8')
    return path


def render_ego_vehicle():
    """Red BmwX5 and its sensors/controller, copied from the previous City Demo.

    The world is only placing the vehicle, not adding a navigation input system.
    """
    return r'''
DEF EGO_GROUP2_RED_CAR BmwX5 {
  translation -301.68 -148.2 0.65
  rotation 0 0 1 0
  color 0.88 0.05 0.06
  controller "group2_demo"
  controllerArgs [ "navigation_guidance" ]
  window "group2_navigation_map"
  sensorsSlotFront [
    SickLms291 {
      translation 0.06 0 0
    }
  ]
  sensorsSlotTop [
    Camera {
      translation 0.72 0 -0.05
      children [
        Pose {
          translation -0.05 0 0
          rotation 0 -1 0 1.5708
          children [
            Shape {
              appearance PBRAppearance {
                baseColor 0.8 0.8 0.8
                roughness 1
                metalness 0
              }
              geometry Cylinder {
                height 0.1
                radius 0.04
              }
            }
          ]
        }
      ]
      fieldOfView 1
      width 320
      height 180
    }
  ]
  sensorsSlotCenter [
    InertialUnit {
      name "imu"
    }
    GPS {
    }
    Gyro {
    }
    Display {
      width 200
      height 150
    }
    Receiver {
      name "lane_change_truth_receiver"
      channel 42
    }
  ]
}
'''


def render_lane_change_truth_supervisor(parked_cars):
    """Add an explicitly simulation-only, all-actor truth publisher."""
    actor_defs = [f"GRID_PARKED_{i:03d}" for i in range(1, len(parked_cars) + 1)]
    args = "\n".join(f'    "{actor}"' for actor in actor_defs)
    return f'''DEF GRID_LANE_CHANGE_TRUTH_SUPERVISOR Robot {{
  translation 0 0 0.2
  name "grid_lane_change_truth_supervisor"
  supervisor TRUE
  controller "lane_change_truth"
  controllerArgs [
{args}
  ]
  children [
    Emitter {{
      name "lane_change_truth_emitter"
      channel 42
      range -1
      baudRate -1
    }}
  ]
}}
'''


def world_text(stage, roads, conn):
    mesh=Mesh()
    optimized=(stage=='intersections')
    road_meshes(mesh,roads,optimized)
    if optimized:
        junction_meshes(mesh,roads,conn)
        road_markings(mesh,roads)
    paint_map_labels(mesh)
    phase='Stage 2 - Refined intersections' if optimized else 'Stage 1 - Road geometry'
    head=f'''#VRML_SIM R2025a utf8
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/road/protos/Road.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/road/protos/Crossroad.proto"
IMPORTABLE EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/vehicles/protos/toyota/ToyotaPriusSimple.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/vehicles/protos/tesla/TeslaModel3Simple.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/vehicles/protos/citroen/CitroenCZeroSimple.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/vehicles/protos/lincoln/LincolnMKZSimple.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/vehicles/protos/range_rover/RangeRoverSportSVRSimple.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/vehicles/protos/bmw/BmwX5.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/devices/sick/protos/SickLms291.proto"

WorldInfo {{
  title "Group 2 A-E / 1-5 Grid - {phase}"
  ERP 0.6
  basicTimeStep 10
  lineScale 3
  contactProperties [
    ContactProperties {{
      coulombFriction [ 8 ]
      softCFM 1e-05
      bumpSound ""
      rollSound ""
      slideSound ""
    }}
  ]
}}
Viewpoint {{
  position 0 0 1050
  orientation 0 0 1 0
  fieldOfView 0.85
  near 0.1
  description "A-E / 1-5 road overview"
}}
Background {{ skyColor [ 0.55 0.73 0.9 ] }}
DirectionalLight {{ ambientIntensity 0.7 direction -0.5 -0.7 -1 }}
# Same ground height/contact strategy as the previous City Demo.
DEF GRID_GROUND Solid {{
  translation 0 0 -0.12
  children [ Shape {{
    appearance PBRAppearance {{ baseColor 0.21 0.31 0.26 roughness 1 metalness 0 }}
    geometry Box {{ size {fmt(4*GRID_STEP+130)} {fmt(4*GRID_STEP+130)} 0.22 }}
  }} ]
  locked TRUE
}}
DEF GRID_COLLISION_PLANE Solid {{
  translation 0 0 0.014
  children [ Shape {{
    appearance PBRAppearance {{ baseColor 0.21 0.31 0.26 roughness 1 metalness 0 }}
    geometry DEF GRID_PLANE Plane {{ size {fmt(4*GRID_STEP+130)} {fmt(4*GRID_STEP+130)} }}
  }} ]
  boundingObject USE GRID_PLANE
  locked TRUE
}}
'''
    generated_world = (head+road_nodes(roads,conn)+'\n'+mesh.render()+'\n'
            +render_parked_cars(mesh.parking_cars)+'\n'
            # Upright speed signs removed by request; road PNG speed roundels remain.
            +'\n'
            +(render_traffic_signals(traffic_light_sites(roads,conn)) if optimized else '')+'\n'
            +(render_ego_vehicle() if optimized else '')+'\n'
            +(render_lane_change_truth_supervisor(mesh.parking_cars) if optimized else '')+'\n'
            +'\n')
    return apply_authored_city_mesh(generated_world) if optimized else generated_world

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage',choices=('roads','intersections','both'),default='both')
    parser.add_argument('--output-dir',type=Path,default=Path(__file__).resolve().parents[1]/'worlds')
    args=parser.parse_args()
    roads,conn=build_roads()
    args.output_dir.mkdir(parents=True,exist_ok=True)
    stages=['roads','intersections'] if args.stage=='both' else [args.stage]
    for stage in stages:
        name='group2_grid_roads_stage1.wbt' if stage=='roads' else 'group2_city_demo.wbt'
        target=args.output_dir/name
        worlds = Path(__file__).resolve().parents[1] / 'worlds'
        protected = {path.resolve() for path in (
            worlds / 'group2_city_demo.wbt',
            worlds / 'group2_city_demo_baseline.wbt',
        )}
        if stage == 'intersections' and CITY_MESH_MANIFEST.is_file() and target.resolve() in protected:
            raise RuntimeError(
                'This city world is manually edited; refusing to overwrite it. The authored '
                'grid map is preserved at worlds/group2_city_demo_baseline.wbt and the promoted '
                'demo world (worlds/group2_city_demo.wbt) derives from it.')
        target.write_text(world_text(stage,roads,conn),encoding='utf-8')
        print(f'{stage}: {target} ({target.stat().st_size} bytes)')
        if stage == 'intersections':
            actor_mesh = Mesh()
            road_meshes(actor_mesh, roads, True)
            actor_ids = [f'GRID_PARKED_{i:03d}'
                         for i in range(1, len(actor_mesh.parking_cars) + 1)]
            policy_path = policy_path_for_world(target)
            policy_path.write_text(json.dumps(
                build_policy(roads, target, actor_ids), indent=2
            ) + '\n', encoding='utf-8')
            print(f'lane-change policy: {policy_path} ({len(actor_ids)} actors)')
    print('Roads:',len(roads),'Crossroads:',len(conn))
    print('Lanes each direction:',dict(sorted(Counter(r.lanes_each_way for r in roads).items())))
    print('Speed limits km/h:',dict(sorted(Counter(r.speed_kmh for r in roads).items())))
    audit=Mesh();road_meshes(audit,roads,True);road_markings(audit,roads)
    print('Parking bays:',sum(v[2] for v in audit.parking_bays),'parked cars:',len(audit.parking_cars))
    print('Speed decals:',len(audit.speed_decals),'expected:',2*sum(r.lanes_each_way for r in roads))
    signals=traffic_light_sites(roads,conn)
    signal_file=write_traffic_light_config(Path(__file__).resolve().parents[1]/'controllers'/'city_traffic_lights',signals)
    print('Traffic-light heads:',len(signals),'configuration:',signal_file)


if __name__=='__main__':
    main()
