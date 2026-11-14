#!/usr/bin/env python3
"""Visual inspection: display lanes, direction arrows and an optional A* route.

Optional dependency: pip install matplotlib
"""
import argparse
import json
import math
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('graph',type=Path)
    p.add_argument('--route',type=Path,help='optional planned_route.json')
    p.add_argument('--junction',help='zoom around a Crossroad id, e.g. J_0_0')
    p.add_argument('--radius',type=float,default=90.)
    p.add_argument('--output',type=Path,default=Path('waypoints_preview.png'))
    args=p.parse_args()
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    graph=json.loads(args.graph.read_text(encoding='utf-8'))
    fig,ax=plt.subplots(figsize=(10,9))
    for r in graph['roads'].values():
        a=r['centerline']
        ax.plot([p[0] for p in a],[p[1] for p in a],color='0.84',lw=4,zorder=1)
    for lane in graph['lanes'].values():
        pts=[graph['waypoints'][wid] for wid in lane['waypoint_ids']]
        ax.plot([p['x'] for p in pts],[p['y'] for p in pts],
                color='#3373ae' if lane['direction']=='F' else '#c18c37',
                lw=.6,zorder=2)
        if args.junction:
            for pt in pts[::max(1,len(pts)//18)]:
                ax.arrow(pt['x'],pt['y'],1.8*math.cos(pt['heading_rad']),
                         1.8*math.sin(pt['heading_rad']),
                         color='#2b5a88' if lane['direction']=='F' else '#9a7129',
                         head_width=.55,length_includes_head=True,zorder=4)
    if args.route:
        route=json.loads(args.route.read_text(encoding='utf-8'))
        ps=route['waypoints']
        ax.plot([p['x'] for p in ps],[p['y'] for p in ps],
                color='#c92342',lw=2.5,zorder=8,label='A* route')
        ax.scatter([ps[0]['x'],ps[-1]['x']],[ps[0]['y'],ps[-1]['y']],
                   color=['#12874a','#bd2436'],s=60,zorder=10)
        ax.legend(loc='upper right')
    if args.junction:
        j=graph['junctions'][args.junction]
        ax.scatter([j['x']],[j['y']],color='black',s=15,zorder=6)
        ax.set_xlim(j['x']-args.radius,j['x']+args.radius)
        ax.set_ylim(j['y']-args.radius,j['y']+args.radius)
        ax.set_title('Waypoint directions and A* route at '+args.junction)
    else:
        ax.set_title('Group 2 Webots lane-level waypoint network')
    ax.set_aspect('equal',adjustable='box')
    ax.set_xlabel('World X (m)')
    ax.set_ylabel('World Y (m)')
    ax.grid(alpha=.12)
    fig.tight_layout()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(args.output,dpi=155)
    print('Preview:',args.output)

if __name__=='__main__':
    main()
