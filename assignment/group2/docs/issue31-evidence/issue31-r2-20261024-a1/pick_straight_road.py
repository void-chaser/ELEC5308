"""Pick a straight road segment for the phase 2 8 m/s approach scenario.

Selection rule (fixed before looking at the result, see PHASE2_PREREGISTRATION.md):

1. a run of consecutive *follow* edges on one lane, at least 60 m long, with no
   lane-change edge (change_left / change_right) and no junction waypoint
   inside it;
2. BasicPlanner._speed_from_path_curvature over the run's waypoints returns at
   least 8 m/s, so the camera curvature cap cannot be what limits the approach;
3. no traffic signal or stop sign on or near the run: the nearest element must
   be more than NEAR_M metres from every waypoint of the run.

The script reports every candidate and the one it selected, so the choice can be
checked rather than trusted.
"""

from __future__ import annotations

import json
import math
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

from group2_autonomy.planning.basic_planner import BasicPlanner  # noqa: E402

GRAPH = ROOT / "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json"
WORLD = ROOT / "examples/webots_demo/worlds/group2_city_demo.wbt"
OUT = pathlib.Path(__file__).resolve().parent / "straight_road_candidates.json"

RUN_LENGTH_M = 60.0
NEAR_M = 25.0
MIN_CURVATURE_MPS = 8.0
CRUISE_MPS = 25.0


def load_graph() -> dict:
    return json.loads(GRAPH.read_text(encoding="utf-8"))


def traffic_elements() -> list[dict]:
    text = WORLD.read_text(encoding="utf-8", errors="replace")
    elements = []
    pattern = re.compile(
        r"DEF\s+(?:GRID_SIGNAL|traffic_light|stop_sign|TIMED_STOP)\w*\s+Solid\s*\{\s*"
        r"translation\s+(-?[0-9.]+)\s+(-?[0-9.]+)",
        re.IGNORECASE,
    )
    for match in pattern.finditer(text):
        elements.append({"x": float(match.group(1)), "y": float(match.group(2))})
    return elements


def run_candidates(graph: dict) -> list[dict]:
    waypoints = graph["waypoints"]
    lane_ids = graph["lanes"]
    edge_type = {(edge["from"], edge["to"]): edge["type"] for edge in graph["edges"]}
    elements = traffic_elements()
    planner = BasicPlanner(cruise_speed_mps=CRUISE_MPS)

    candidates = []
    for lane_id, lane in lane_ids.items():
        ids = lane.get("waypoint_ids") or []
        runs = []
        current = [ids[0]] if ids else []
        for first, second in zip(ids, ids[1:]):
            kind = edge_type.get((first, second))
            blocked = kind != "follow" or bool(waypoints[second].get("junction_id"))
            if blocked:
                if len(current) >= 2:
                    runs.append(current)
                current = [second] if not waypoints[second].get("junction_id") else []
            else:
                current.append(second)
        if len(current) >= 2:
            runs.append(current)

        for run in runs:
            points = [(float(waypoints[item]["x"]), float(waypoints[item]["y"]))
                      for item in run]
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                         for a, b in zip(points, points[1:]))
            if length < RUN_LENGTH_M:
                continue
            # Longest usable prefix, then trim to the 60 m window that starts at
            # the run start (the ego starts at rest there).
            prefix = [points[0]]
            travelled = 0.0
            for a, b in zip(points, points[1:]):
                travelled += math.hypot(b[0] - a[0], b[1] - a[1])
                prefix.append(b)
                if travelled >= RUN_LENGTH_M:
                    break
            cap = planner._speed_from_path_curvature(tuple(prefix))
            nearest = None
            for element in elements:
                for point in prefix:
                    distance = math.hypot(element["x"] - point[0], element["y"] - point[1])
                    if nearest is None or distance < nearest["distance_m"]:
                        nearest = {"x": element["x"], "y": element["y"],
                                   "distance_m": distance}
            candidates.append({
                "lane_id": lane_id,
                "road_id": lane.get("road_id"),
                "direction": lane.get("direction"),
                "start_waypoint": run[0],
                "end_waypoint_of_window": None,
                "run_length_m": round(length, 2),
                "window_length_m": round(travelled, 2),
                "window_waypoints": len(prefix),
                "start_xy": list(prefix[0]),
                "end_xy": list(prefix[-1]),
                "curvature_mps": round(float(cap), 4),
                "nearest_traffic_element_m": None if nearest is None
                else round(nearest["distance_m"], 2),
                "nearest_traffic_element_xy": None if nearest is None
                else [nearest["x"], nearest["y"]],
                "passes_curvature": float(cap) >= MIN_CURVATURE_MPS,
                "passes_traffic_clearance": nearest is None
                or nearest["distance_m"] > NEAR_M,
            })
    candidates.sort(key=lambda item: (
        not item["passes_curvature"],
        not item["passes_traffic_clearance"],
        -item["run_length_m"],
    ))
    return candidates


def main() -> int:
    graph = load_graph()
    candidates = run_candidates(graph)
    passing = [item for item in candidates
               if item["passes_curvature"] and item["passes_traffic_clearance"]]
    report = {
        "rule": {
            "run_length_m": RUN_LENGTH_M,
            "near_m": NEAR_M,
            "min_curvature_mps": MIN_CURVATURE_MPS,
            "cruise_mps": CRUISE_MPS,
        },
        "traffic_elements_found": len(traffic_elements()),
        "candidates_considered": len(candidates),
        "candidates_passing": len(passing),
        "selected": passing[0] if passing else None,
        "candidates": candidates[:40],
    }
    OUT.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps({key: report[key] for key in
                      ("traffic_elements_found", "candidates_considered",
                       "candidates_passing", "selected")}, indent=2, sort_keys=True))
    return 0 if passing else 1


if __name__ == "__main__":
    raise SystemExit(main())
