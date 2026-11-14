#!/usr/bin/env python3
"""Plot the overall navigation route on top of the full waypoint map.

Usage:
  python plot_navigation_route.py GRAPH_JSON ROUTE_JSON --output route_overview.png

Optional dependency:
  pip install matplotlib
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path


def load_json(path: Path):
    return json.loads(path.read_text(encoding='utf-8'))


def route_bounds(route_points):
    xs = [p['x'] for p in route_points]
    ys = [p['y'] for p in route_points]
    return min(xs), max(xs), min(ys), max(ys)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('graph', type=Path, help='Waypoint graph JSON from generate_webots_waypoints.py')
    parser.add_argument('route', type=Path, help='Route JSON from plan_waypoint_route.py')
    parser.add_argument('--output', type=Path, default=Path('navigation_route_overview.png'))
    parser.add_argument('--crop', action='store_true', help='Crop to the route extent instead of showing the full map')
    parser.add_argument('--margin', type=float, default=35.0, help='Crop margin in metres when --crop is used')
    parser.add_argument('--annotate-turns', action='store_true', help='Label junction turn maneuvers on the plot')
    args = parser.parse_args()

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    graph = load_json(args.graph)
    route = load_json(args.route)

    fig, ax = plt.subplots(figsize=(11, 10))

    # Background roads.
    for road in graph['roads'].values():
        pts = road['centerline']
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color='0.86', lw=4.2, zorder=1)

    # Lane polylines in a faint style, so the chosen route stands out clearly.
    for lane in graph['lanes'].values():
        pts = [graph['waypoints'][wid] for wid in lane['waypoint_ids']]
        if len(pts) < 2:
            continue
        ax.plot([p['x'] for p in pts], [p['y'] for p in pts], color='0.65', lw=0.45, alpha=0.45, zorder=2)

    route_points = route['waypoints']
    if len(route_points) < 2:
        raise ValueError('Route must contain at least two waypoints')

    # Route polyline.
    rx = [p['x'] for p in route_points]
    ry = [p['y'] for p in route_points]
    ax.plot(rx, ry, color='#d11f45', lw=2.9, zorder=9, label='planned route')

    # Small arrows along the route to show the travel direction.
    step = max(1, len(route_points) // 28)
    for pt in route_points[::step]:
        arrow_len = 2.2
        ax.arrow(
            pt['x'], pt['y'],
            arrow_len * math.cos(pt['heading_rad']),
            arrow_len * math.sin(pt['heading_rad']),
            color='#ab1738',
            head_width=0.75,
            length_includes_head=True,
            zorder=10,
        )

    # Start/end markers.
    start = route_points[0]
    end = route_points[-1]
    ax.scatter([start['x']], [start['y']], s=82, color='#14864c', zorder=12, label='start')
    ax.scatter([end['x']], [end['y']], s=82, color='#2457c5', zorder=12, label='goal')
    ax.text(start['x'], start['y'], ' START', fontsize=8, zorder=13)
    ax.text(end['x'], end['y'], ' GOAL', fontsize=8, zorder=13)

    # Turn/junction markers.
    turn_edges = []
    for edge in route.get('edges', []):
        if edge['type'] in ('left', 'right', 'straight'):
            turn_edges.append(edge)

    labeled = set()
    for edge in turn_edges:
        to_id = edge['to']
        if to_id not in graph['waypoints']:
            continue
        wp = graph['waypoints'][to_id]
        key = (edge.get('junction_id'), edge['type'])
        if key in labeled:
            continue
        labeled.add(key)
        ax.scatter([wp['x']], [wp['y']], s=34, color='black', zorder=11)
        if args.annotate_turns:
            text = edge['type'].upper()
            if edge.get('junction_id'):
                text += f"\n{edge['junction_id']}"
            ax.text(wp['x'] + 2.0, wp['y'] + 2.0, text, fontsize=7, zorder=12)

    title = f"Navigation route overview ({len(route_points)} waypoints, ~{route.get('estimated_travel_time_s', '?')} s)"
    ax.set_title(title)
    ax.set_xlabel('World X (m)')
    ax.set_ylabel('World Y (m)')
    ax.set_aspect('equal', adjustable='box')
    ax.grid(alpha=0.12)
    ax.legend(loc='upper right')

    if args.crop:
        xmin, xmax, ymin, ymax = route_bounds(route_points)
        ax.set_xlim(xmin - args.margin, xmax + args.margin)
        ax.set_ylim(ymin - args.margin, ymax + args.margin)

    fig.tight_layout()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=165)
    print('Overview saved to:', args.output)


if __name__ == '__main__':
    main()
