"""Two-way interface between BMW's Webots Robot Window and waypoint navigation.

The custom window is docked INSIDE Webots, not a Matplotlib or OS window.
No external HTTP/local web server is required by the Python controller.
"""
from __future__ import annotations

import json
import math
from typing import Any


class WebotsMapBridge:
    """Message adapter for the Webots Robot.wwiSendText/wwiReceiveText API."""

    def __init__(self, driver: Any, graph: dict, catalog: dict):
        self.driver = driver
        self.catalog = catalog
        self._available = hasattr(driver, 'wwiSendText') and hasattr(driver, 'wwiReceiveText')
        self._last_pose_at = -1e10
        self._current_mode = 'IDLE'
        self._current_detail = {}
        self._current_route = None
        self._last_pose = None
        self._map = self._make_map(graph, catalog)
        if not self._available:
            print('[navigation-map] WWI API unavailable in this Driver; embedded map cannot communicate.')

    @staticmethod
    def _make_map(graph: dict, catalog: dict) -> dict:
        roads = []
        for road in graph['roads'].values():
            roads.append({
                'id': road['id'],
                'width': round(float(road['width_m']), 2),
                'points': [[round(p[0], 2), round(p[1], 2)] for p in road['centerline']],
            })
        # Sparse polyline per travel lane: gives the viewer genuine driving-lane
        # alignment without sending the full 11k-waypoint A* graph to Chromium.
        lines = []
        points = graph['waypoints']
        for lane in graph['lanes'].values():
            ids = lane['waypoint_ids']
            if not ids:
                continue
            step = max(1, math.ceil(len(ids) / 35))
            sample = list(ids[::step])
            if sample[-1] != ids[-1]:
                sample.append(ids[-1])
            lines.append([[round(points[k]['x'], 2), round(points[k]['y'], 2)] for k in sample])
        exits = [WebotsMapBridge._destination_payload(d, 'road')
                 for d in catalog.get('exits', [])]
        parking = [WebotsMapBridge._destination_payload(d, 'parking')
                   for d in catalog.get('parking_spaces', [])]
        original = [WebotsMapBridge._destination_payload(d, 'parking')
                    for d in catalog.get('original_exits', [])]
        return {'kind': 'map', 'roads': roads, 'lanes': lines,
                'exits': exits, 'parking': parking,
                'original_exits': original,
                'destinations': exits + parking + original,
                'profile': catalog.get('profile'),
                'traffic_side': graph.get('traffic_side', 'left')}

    @staticmethod
    def _destination_payload(item: dict, default_kind: str) -> dict:
        """One destination as the Robot Window needs it.

        The catalog, the bridge and the window share one contract.  A missing
        `available` field is derived from the legacy navigation-guidance
        `status` field; an explicit boolean is never overridden.  The label and
        the type survive the bridge, and an unavailable destination carries the
        specific reason so "occupied", "blocked approach", "not validated" and
        "available" are not collapsed into one flag.
        """
        available = item.get('available')
        if not isinstance(available, bool):
            available = item.get('status') == 'available'
        reason = item.get('reason')
        if reason is None:
            reason = 'available' if available else str(item.get('status') or 'unavailable')
        return {
            'id': str(item['id']),
            'label': str(item.get('label') or item['id']),
            'kind': str(item.get('kind') or default_kind),
            'group': str(item.get('group') or default_kind),
            'exit_number': item.get('exit_number'),
            'main_index': item.get('main_index'),
            'parking_space_id': item.get('parking_space_id'),
            'x': float(item['x']),
            'y': float(item['y']),
            'available': bool(available),
            'status': str(item.get('status') or ('available' if available else 'unavailable')),
            'reason': str(reason),
        }

    def _send(self, payload: dict) -> None:
        if not self._available:
            return
        try:
            self.driver.wwiSendText(json.dumps(payload, separators=(',', ':')))
        except (RuntimeError, OSError, TypeError, AttributeError) as e:
            # Keep the driving controller alive even when the UI is closed.
            self._available = False
            print('[navigation-map] Webots window communication unavailable:', e)

    def _send_snapshot(self):
        self._send(self._map)
        self._send({'kind': 'status', 'status': self._current_mode, **self._current_detail})
        if self._current_route is not None:
            self.publish_route(self._current_route)
        if self._last_pose is not None:
            self._send(self._last_pose)

    def poll(self) -> list[dict]:
        """Collect user commands sent from within the Webots robot window."""
        if not self._available:
            return []
        result = []
        try:
            for _ in range(30):
                raw = self.driver.wwiReceiveText()
                if not raw:
                    break
                try:
                    msg = json.loads(raw)
                except (ValueError, TypeError):
                    continue
                if not isinstance(msg, dict):
                    continue
                action = msg.get('action')
                if action == 'hello':
                    self._send_snapshot()
                elif action == 'stop':
                    result.append({'action': 'stop', 'destination_id': None})
                elif action == 'navigate':
                    dest = msg.get('destination_id')
                    if isinstance(dest, str) and dest:
                        result.append({'action': 'navigate', 'destination_id': dest})
        except (RuntimeError, OSError, TypeError, AttributeError) as e:
            self._available = False
            print('[navigation-map] Cannot read UI commands:', e)
        return result

    def publish_status(self, mode: str, **details) -> None:
        self._current_mode = mode
        self._current_detail = details
        self._send({'kind': 'status', 'status': mode, **details})

    def publish_route(self, route: dict | None) -> None:
        self._current_route = route
        if route is None:
            self._send({'kind': 'route', 'destination_id': None, 'points': []})
            return
        coords = [[round(float(p['x']), 2), round(float(p['y']), 2)] for p in route['waypoints']]
        self._send({'kind': 'route', 'destination_id': route['destination_id'],
                    'kind_detail': route.get('kind'),
                    'parking_space_id': route.get('parking_space_id'),
                    'points': coords,
                    'estimated_travel_time_s': route.get('estimated_travel_time_s')})

    def publish_pose(self, state, mode: str) -> None:
        try:
            at = float(state.timestamp)
            if at - self._last_pose_at < 0.25:
                return
            self._last_pose_at = at
            pos = state.position
            self._last_pose = {
                'kind': 'pose', 'x': round(float(pos[0]), 3),
                'y': round(float(pos[1]), 3), 'heading_rad': round(float(state.heading_rad), 5),
                'speed_mps': round(float(state.speed_mps), 3), 'sim_time_s': round(at, 2),
                'status': mode,
            }
            self._send(self._last_pose)
        except (ValueError, TypeError, IndexError, AttributeError) as e:
            print('[navigation-map] Invalid vehicle pose:', e)
