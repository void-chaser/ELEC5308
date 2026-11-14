"""Measure coverage from the vehicle's real trajectory, not from the plan.

The previous matrix counted a lane as covered because it appeared in the
planned route, and counted a connector as passed because the log had latched
its id.  Neither says the car actually drove there.  This module uses the
recorded pose stream:

* a frame is assigned to a lane only when its position is within the lane half
  band plus a small tolerance AND its heading agrees with the lane direction.
  Two lanes inside that band make the frame ambiguous; zero lanes make it
  off-lane.  Ambiguous frames are reported, never guessed.
* a lane counts as driven when the projections cover at least MIN_LANE_SPAN_M
  of its centreline and at least MIN_LANE_SAMPLES fresh frames are on it.
* a junction connector counts as passed when the route station advances through
  the whole declared entry..exit window in one continuous pass with a bounded
  lateral error.  The logged connector id is reported alongside, never used as
  proof.

The module is pure geometry; it reads no Webots and writes nothing.
"""
from __future__ import annotations

import itertools
import math
from collections.abc import Iterable
from typing import Any

#: Lane half band (1.75 m) plus the widest pose tolerance accepted elsewhere in
#: the pipeline.  A neighbouring lane is 3.5 m away, so this can never accept
#: the adjacent lane.
LANE_ACCEPT_M = 1.75 + 0.20
HEADING_ACCEPT_DEG = 25.0
MIN_LANE_SPAN_M = 10.0
MIN_LANE_SAMPLES = 5
#: Connector traversal tolerances.
CONNECTOR_LATERAL_M = 2.0
CONNECTOR_MIN_SAMPLES = 5
CONNECTOR_SPAN_FRACTION = 0.90
#: A revisit (the same junction twice) is separated by much more than this.
REVISIT_GAP_S = 3.0
#: Exit-lane reacquire window after the connector exit.
EXIT_WINDOW_M = 15.0
EXIT_LANE_FRACTION = 0.60
GRID_CELL_M = 10.0
JUNCTION_RADIUS_M = 23.0


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def lane_points(graph: dict[str, Any], lane_id: str) -> list[tuple[float, float]]:
    lane = graph["lanes"][lane_id]
    return [(graph["waypoints"][node]["x"], graph["waypoints"][node]["y"])
            for node in lane["waypoint_ids"]]


def project(points: list[tuple[float, float]], x: float, y: float):
    """Nearest point on a polyline: (distance, station, tangent heading, lateral)."""
    best = None
    station = 0.0
    for (ax, ay), (bx, by) in itertools.pairwise(points):
        dx, dy = bx - ax, by - ay
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            continue
        t = ((x - ax) * dx + (y - ay) * dy) / (length * length)
        clamped = max(0.0, min(1.0, t))
        px, py = ax + clamped * dx, ay + clamped * dy
        distance = math.hypot(x - px, y - py)
        if best is None or distance < best[0]:
            lateral = (dx * (y - py) - dy * (x - px)) / length
            best = (distance, station + clamped * length, math.atan2(dy, dx), lateral)
        station += length
    return best


class LaneIndex:
    """Coarse spatial index so 24k frames do not scan 124 lanes each."""

    def __init__(self, graph: dict[str, Any]) -> None:
        self.graph = graph
        self.cells: dict[tuple[int, int], set[str]] = {}
        self.points: dict[str, list[tuple[float, float]]] = {}
        for lane_id in graph["lanes"]:
            points = lane_points(graph, lane_id)
            if len(points) < 2:
                continue
            self.points[lane_id] = points
            for cell in {(math.floor(x / GRID_CELL_M),
                          math.floor(y / GRID_CELL_M)) for x, y in points}:
                self.cells.setdefault(cell, set()).add(lane_id)

    def candidates(self, x: float, y: float) -> set[str]:
        cx = math.floor(x / GRID_CELL_M)
        cy = math.floor(y / GRID_CELL_M)
        found = set()
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                found |= self.cells.get((cx + dx, cy + dy), set())
        return found


class RouteIndex:
    """Same idea on the plan polyline: project a pose onto nearby segments only."""

    def __init__(self, plan: Any) -> None:
        self.points = list(plan.route_world)
        self.stations = list(plan.route_stations_m)
        self.cells: dict[tuple[int, int], set[int]] = {}
        for index, (a, b) in enumerate(itertools.pairwise(self.points)):
            for x, y in (a, b):
                cell = (math.floor(x / GRID_CELL_M), math.floor(y / GRID_CELL_M))
                self.cells.setdefault(cell, set()).add(index)

    def project(self, x: float, y: float):
        cx = math.floor(x / GRID_CELL_M)
        cy = math.floor(y / GRID_CELL_M)
        segments = set()
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                segments |= self.cells.get((cx + dx, cy + dy), set())
        if not segments:
            return None
        best = None
        for index in segments:
            ax, ay = self.points[index]
            bx, by = self.points[index + 1]
            dx, dy = bx - ax, by - ay
            length_sq = dx * dx + dy * dy
            if length_sq <= 1e-12:
                continue
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
            px, py = ax + t * dx, ay + t * dy
            distance = math.hypot(x - px, y - py)
            if best is None or distance < best[0]:
                length = math.sqrt(length_sq)
                lateral = (dx * (y - py) - dy * (x - px)) / length
                station = self.stations[index] + t * length
                best = (distance, station, lateral)
        return best


def assign_lane(index: LaneIndex, x: float, y: float, heading: float) -> dict[str, Any]:
    """Return the unique lane this pose is on, or why it is not decidable."""
    matches = []
    for lane_id in index.candidates(x, y):
        projected = project(index.points[lane_id], x, y)
        if projected is None:
            continue
        distance, station, tangent, lateral = projected
        if distance > LANE_ACCEPT_M:
            continue
        if abs(_wrap(heading - tangent)) > math.radians(HEADING_ACCEPT_DEG):
            continue
        matches.append({"lane_id": lane_id, "station_m": station,
                        "lateral_m": lateral, "distance_m": distance})
    if not matches:
        return {"lane_id": None, "reason": "off_lane"}
    if len(matches) > 1:
        matches.sort(key=lambda item: item["distance_m"])
        if matches[0]["distance_m"] + 0.05 < matches[1]["distance_m"]:
            return {**matches[0], "reason": "accepted"}
        return {"lane_id": None, "reason": "ambiguous",
                "candidates": sorted(item["lane_id"] for item in matches)}
    return {**matches[0], "reason": "accepted"}


def _in_junction(graph: dict[str, Any], x: float, y: float) -> str | None:
    for junction_id, junction in graph.get("junctions", {}).items():
        if math.hypot(x - float(junction["x"]), y - float(junction["y"])) <= JUNCTION_RADIUS_M:
            return junction_id
    return None


def lane_coverage(graph: dict[str, Any], poses: list[dict[str, Any]],
                  index: LaneIndex | None = None) -> dict[str, Any]:
    """Per-lane driven spans from the real poses."""
    index = index or LaneIndex(graph)
    spans: dict[str, dict[str, float]] = {}
    ambiguous = 0
    off_lane = 0
    off_lane_junction = 0
    ambiguous_samples = []
    for pose in poses:
        x, y = float(pose["x"]), float(pose["y"])
        assigned = assign_lane(index, x, y, float(pose["heading_rad"]))
        if assigned["lane_id"] is None:
            if assigned["reason"] == "ambiguous":
                ambiguous += 1
                if len(ambiguous_samples) < 5:
                    ambiguous_samples.append({
                        "t": pose.get("t"), "x": round(x, 2), "y": round(y, 2),
                        "candidates": assigned.get("candidates", [])})
            else:
                off_lane += 1
                if _in_junction(graph, x, y) is not None:
                    off_lane_junction += 1
            continue
        span = spans.setdefault(assigned["lane_id"],
                                {"min": math.inf, "max": -math.inf, "samples": 0,
                                 "max_lateral": 0.0})
        span["min"] = min(span["min"], assigned["station_m"])
        span["max"] = max(span["max"], assigned["station_m"])
        span["samples"] += 1
        span["max_lateral"] = max(span["max_lateral"], abs(assigned["lateral_m"]))

    driven = {}
    unverified = {}
    for lane_id, span in spans.items():
        covered = span["max"] - span["min"]
        if covered >= MIN_LANE_SPAN_M and span["samples"] >= MIN_LANE_SAMPLES:
            driven[lane_id] = {
                "samples": span["samples"],
                "covered_m": round(covered, 1),
                "max_lateral_m": round(span["max_lateral"], 3),
            }
        else:
            unverified[lane_id] = {
                "reason": "span_too_short",
                "samples": span["samples"],
                "covered_m": round(covered, 1),
            }
    return {
        "driven": driven,
        "unverified": unverified,
        "ambiguous_frames": ambiguous,
        "off_lane_frames": off_lane,
        "off_lane_junction_frames": off_lane_junction,
        "ambiguous_samples": ambiguous_samples,
    }


def _windows(samples: list[tuple[float, float]]) -> list[list[tuple[float, float]]]:
    """Split time-ordered (t, station) samples into contiguous visits."""
    runs: list[list[tuple[float, float]]] = []
    for sample in samples:
        if runs and sample[0] - runs[-1][-1][0] <= REVISIT_GAP_S:
            runs[-1].append(sample)
        else:
            runs.append([sample])
    return runs


def connector_passages(plan: Any, projections: list[tuple[float, float, float]]
                       ) -> list[dict[str, Any]]:
    """Per declared connector: did the real trajectory cross the whole window?

    projections are (t, station, lateral) in time order.  A connector pass is one
    contiguous visit whose station span covers the window and never steps back.
    """
    records = []
    for segment in plan.segments:
        samples = [(t, station) for t, station, lateral in projections
                   if abs(lateral) <= CONNECTOR_LATERAL_M
                   and segment.entry_station_m - 1.0 <= station <= segment.exit_station_m]
        length = max(segment.exit_station_m - segment.entry_station_m, 1e-6)
        best = {"span": 0.0, "samples": 0, "monotone": False, "complete": False}
        for run in _windows(samples):
            if len(run) < CONNECTOR_MIN_SAMPLES:
                continue
            span = run[-1][1] - run[0][1]
            monotone = all(b[1] + 0.5 >= a[1] for a, b in itertools.pairwise(run))
            if span > best["span"]:
                best = {"span": span, "samples": len(run), "monotone": monotone,
                        "complete": span >= CONNECTOR_SPAN_FRACTION * length}
        reasons = []
        if best["samples"] < CONNECTOR_MIN_SAMPLES:
            reasons.append("too_few_pose_samples")
        if not best["complete"]:
            reasons.append("station_span_incomplete")
        if not best["monotone"]:
            reasons.append("station_not_monotone")
        records.append({
            "junction": segment.junction_id,
            "connector": segment.connector_id,
            "action": segment.action,
            "entry": segment.entry_lane_id,
            "exit": segment.exit_lane_id,
            "samples": best["samples"],
            "window_length_m": round(length, 2),
            "station_span_m": round(best["span"], 2),
            "monotone": best["monotone"],
            "passed": not reasons,
            "reasons": reasons,
        })
    return records


def exit_lane_handover(graph: dict[str, Any], plan: Any,
                       poses: list[dict[str, Any]],
                       projections: list[tuple[float, float, float]],
                       index: LaneIndex | None = None) -> list[dict[str, Any]]:
    """After each connector, is the car actually on the declared exit lane?"""
    index = index or LaneIndex(graph)
    records = []
    for segment in plan.segments:
        on_lane = 0
        total = 0
        for pose, (t, station, lateral) in zip(poses, projections):
            if not (segment.exit_station_m
                    <= station <= segment.exit_station_m + EXIT_WINDOW_M):
                continue
            total += 1
            assigned = assign_lane(index, float(pose["x"]), float(pose["y"]),
                                   float(pose["heading_rad"]))
            if assigned["lane_id"] == segment.exit_lane_id:
                on_lane += 1
        fraction = (on_lane / total) if total else 0.0
        records.append({
            "junction": segment.junction_id,
            "connector": segment.connector_id,
            "exit_lane": segment.exit_lane_id,
            "frames": total,
            "on_exit_lane": on_lane,
            "fraction": round(fraction, 3),
            "passed": total >= 3 and fraction >= EXIT_LANE_FRACTION,
        })
    return records


def analyse(graph: dict[str, Any], plan: Any, poses: Iterable[dict[str, Any]],
            planned_lanes: Iterable[str],
            logged_connectors: Iterable[str] = ()) -> dict[str, Any]:
    """Plan coverage and actual trajectory coverage, side by side.

    planned_lanes may include a parking lane, which is not a travel lane in
    graph["lanes"]; those are reported separately rather than counted as missed.
    """
    poses = list(poses)
    index = LaneIndex(graph)
    route = RouteIndex(plan)
    projections = []
    no_projection = 0
    for pose in poses:
        projected = route.project(float(pose["x"]), float(pose["y"]))
        if projected is None:
            no_projection += 1
            projections.append((float(pose.get("t", 0.0)), -1.0, math.inf))
            continue
        projections.append((float(pose.get("t", 0.0)), projected[1], projected[2]))

    known_lanes = set(graph["lanes"])
    requested = sorted({lane for lane in planned_lanes if lane})
    planned = [lane for lane in requested if lane in known_lanes]
    non_travel = [lane for lane in requested if lane not in known_lanes]
    actual = lane_coverage(graph, poses, index)
    segments = connector_passages(plan, projections)
    handover = exit_lane_handover(graph, plan, poses, projections, index)
    logged = set(logged_connectors)
    for record in segments:
        record["logged_connector_id"] = record["connector"] in logged
    return {
        "planned_lanes": planned,
        "non_travel_planned_lanes": non_travel,
        "driven_lanes": sorted(actual["driven"]),
        "unverified_lanes": actual["unverified"],
        "lane_detail": actual["driven"],
        "ambiguous_frames": actual["ambiguous_frames"],
        "off_lane_frames": actual["off_lane_frames"],
        "off_lane_junction_frames": actual["off_lane_junction_frames"],
        "ambiguous_samples": actual["ambiguous_samples"],
        "frames_without_route_projection": no_projection,
        "segments": segments,
        "handover": handover,
        "planned_lane_count": len(planned),
        "driven_lane_count": len(actual["driven"]),
        "all_planned_lanes_driven": all(
            lane in actual["driven"] for lane in planned),
        "all_segments_passed": all(item["passed"] for item in segments),
        "all_segments_logged": all(item["logged_connector_id"] for item in segments),
        "all_handovers_passed": all(item["passed"] for item in handover),
    }
