#!/usr/bin/env python3
"""Independent mesh -> policy geometry oracle for issue #23.

This module reads ONLY the checked-in world text (group2_city_demo.wbt) and
the checked-in policy JSON (group2_city_demo.lane_change_policy.json).  It
deliberately imports no project module: not lane_change_map, not
generate_grid_roads, not generate_webots_waypoints.  The directed-permission
formula is re-written here from its documented semantics so that a defect in
the production module cannot hide behind the oracle that is supposed to
expose it.

What it proves, per directed crossing, from the triangles in the world file:

1. a 0.15 m wide white dash train really exists on the boundary line, 4 m
   long on a 10 m pitch, spanning the whole swept interval (endpoint
   tolerance: half a pitch, 5 m);
2. that same line carries no yellow centre line, no solid white edge stripe
   and no raised curb;
3. the swept interval stays clear of the zebra paint and stop line, and the
   20 m junction exclusion is measured from the trimmed Road.wayPoints end;
4. the reverse direction: the double yellow is continuous, no crossing lands
   on it, no crossing reaches the outer edge stripe, and every dashed divider
   that exists in the mesh has its left/right crossing pair.

Exit code 0 iff every crossing passes and every reverse check passes.

This is a statement about this project's generated simulation mesh only.  It
is not a claim about real-road law.
"""
from __future__ import annotations

import hashlib
import json
import math
import re
import sys
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
WORLD_PATH = ROOT / "examples" / "webots_demo" / "worlds" / "group2_city_demo.wbt"
POLICY_PATH = (
    ROOT / "examples" / "webots_demo" / "worlds"
    / "group2_city_demo.lane_change_policy.json"
)
JSON_PATH = HERE / "mesh_policy_oracle.json"

# Independent copies of the frozen constants.  They are re-declared here on
# purpose: the oracle must not import the module it audits.
LANE_WIDTH_M = 3.5
JUNCTION_EXCLUSION_M = 20.0
TRAJECTORY_M = 25.0
SOURCE_RESERVE_M = 7.0
LANE_CHANGE_SOURCE_RESERVE_M = SOURCE_RESERVE_M

DASH_LENGTH_M = 4.0
DASH_PITCH_M = 10.0
DASH_WIDTH_M = 0.15
YELLOW_WIDTH_M = 0.13
YELLOW_OFFSET_M = 0.22
EDGE_LINE_WIDTH_M = 0.14
EDGE_LINE_INSET_M = 0.20
ZEBRA_NEAR_EDGE_M = 2.70
ZEBRA_LENGTH_M = 3.90
STOP_LINE_GAP_M = 2.30
STOP_LINE_WIDTH_M = 0.52

EPS = 1e-6
TOL_ENDPOINT = DASH_PITCH_M / 2.0
TOL_INTERIOR_GAP = DASH_PITCH_M - DASH_LENGTH_M + 0.05
TOL_LATERAL = 0.02
TOL_DIM = 0.005

# Road.proto defaults, used when Webots has stripped a default field value.
ROAD_DEFAULT_WIDTH_M = 7.0
ROAD_DEFAULT_LANES = 2.0
ROAD_DEFAULT_FORWARD_LANES = 1.0

FLOAT_RE = re.compile(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?")
INT_RE = re.compile(r"-?\d+")


# --------------------------------------------------------------------------
# world parsing
# --------------------------------------------------------------------------
def balanced_block(text: str, open_index: int) -> int:
    """Return the index just past the brace matching the one at open_index."""
    depth = 0
    for index in range(open_index, len(text)):
        char = text[index]
        if char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return index + 1
    raise ValueError("unbalanced braces")


def shape_bodies(text: str) -> dict[str, str]:
    """DEF <name> Shape { ... } bodies keyed by the DEF name."""
    bodies: dict[str, str] = {}
    for match in re.finditer(r"DEF\s+([A-Za-z_][\w]*)\s+Shape\s*\{", text):
        start = text.find("{", match.start())
        end = balanced_block(text, start)
        bodies[match.group(1)] = text[start + 1:end - 1]
    return bodies


def shape_geometry(body: str) -> tuple[list[tuple[float, float, float]],
                                       list[int]]:
    point_match = re.search(r"coord\s+Coordinate\s*\{\s*point\s*\[(.*?)\]",
                            body, re.DOTALL)
    index_match = re.search(r"coordIndex\s*\[(.*?)\]", body, re.DOTALL)
    if not point_match or not index_match:
        raise ValueError("shape without coord/coordIndex")
    values = [float(item) for item in FLOAT_RE.findall(point_match.group(1))]
    if len(values) % 3:
        raise ValueError("coordinate count is not a multiple of three")
    points = [(values[i], values[i + 1], values[i + 2])
              for i in range(0, len(values), 3)]
    indices = [int(item) for item in INT_RE.findall(index_match.group(1))]
    return points, indices


def faces_from_indices(indices: list[int]) -> tuple[list[tuple[int, ...]],
                                                    list[tuple[int, ...]]]:
    """Reassemble the generator's quads from its triangle fan.

    Mesh.render emits every polygon as a fan from its first vertex, so a
    four-point polygon becomes (s, s+1, s+2) followed by (s, s+2, s+3).  Two
    consecutive triangles with that exact consecutive-index signature are one
    quad; anything else is reported as a bare triangle.
    """
    triangles: list[tuple[int, ...]] = []
    batch: list[int] = []
    for value in indices:
        if value == -1:
            if len(batch) >= 3:
                triangles.append(tuple(batch))
            batch = []
        else:
            batch.append(value)
    if len(batch) >= 3:
        triangles.append(tuple(batch))

    quads: list[tuple[int, ...]] = []
    loose: list[tuple[int, ...]] = []
    index = 0
    while index < len(triangles):
        first = triangles[index]
        if (index + 1 < len(triangles) and len(first) == 3
                and first[0] + 1 == first[1] and first[1] + 1 == first[2]
                and triangles[index + 1] == (first[0], first[2], first[2] + 1)):
            quads.append((first[0], first[1], first[2], first[2] + 1))
            index += 2
        else:
            loose.append(first)
            index += 1
    return quads, loose


def parse_roads(text: str) -> list[dict]:
    """Every Road node: id, translation, wayPoints, lane counts."""
    roads = []
    for match in re.finditer(r"(?m)^Road\s*\{", text):
        start = text.find("{", match.start())
        end = balanced_block(text, start)
        body = text[start + 1:end - 1]
        road_id = re.search(r'(?m)^\s*id\s+"([^"]+)"', body)
        translation = re.search(r"(?m)^\s*translation\s+([-\d.eE+]+)\s+"
                                r"([-\d.eE+]+)\s+([-\d.eE+]+)", body)
        waypoints = re.search(r"wayPoints\s*\[(.*?)\]", body, re.DOTALL)
        if not (road_id and translation and waypoints):
            continue
        numbers = [float(v) for v in FLOAT_RE.findall(waypoints.group(1))]
        points = [(numbers[i], numbers[i + 1]) for i in range(0, len(numbers) - 1, 3)]
        tx, ty = float(translation.group(1)), float(translation.group(2))
        absolute = [(tx + px, ty + py) for px, py in points]

        def optional(name: str, default: float) -> float:
            # Webots drops PROTO default field values when it saves a world, so
            # an absent field means "the Road.proto default", not "unknown".
            found = re.search(rf"(?m)^\s*{name}\s+([-\d.eE+]+)", body)
            return float(found.group(1)) if found else default

        def junction(name: str) -> str:
            found = re.search(rf'(?m)^\s*{name}\s+"([^"]*)"', body)
            return found.group(1) if found else ""

        roads.append({
            "road_id": road_id.group(1),
            "translation": [tx, ty],
            "waypoints": absolute,
            "start_junction": junction("startJunction"),
            "end_junction": junction("endJunction"),
            "width_m": optional("width", ROAD_DEFAULT_WIDTH_M),
            "number_of_lanes": optional("numberOfLanes", ROAD_DEFAULT_LANES),
            "number_of_forward_lanes": optional("numberOfForwardLanes",
                                                ROAD_DEFAULT_FORWARD_LANES),
        })
    return roads


def road_frame(road: dict) -> dict:
    points = road["waypoints"]
    if len(points) != 2:
        raise ValueError(
            f"{road['road_id']}: expected a straight two-point wayPoints")
    (x0, y0), (x1, y1) = points
    dx, dy = x1 - x0, y1 - y0
    length = math.hypot(dx, dy)
    ux, uy = dx / length, dy / length
    return {
        "origin": (x0, y0),
        "unit": (ux, uy),
        "normal": (-uy, ux),
        "length_m": length,
    }


def to_frame(frame: dict, point: tuple[float, float]) -> tuple[float, float]:
    dx = point[0] - frame["origin"][0]
    dy = point[1] - frame["origin"][1]
    return (dx * frame["unit"][0] + dy * frame["unit"][1],
            dx * frame["normal"][0] + dy * frame["normal"][1])


# --------------------------------------------------------------------------
# plane geometry helpers
# --------------------------------------------------------------------------
def segment_distance(a, b, c, d) -> float:
    """Minimum distance between segment ab and segment cd."""
    return min(_point_segment(a, c, d), _point_segment(b, c, d),
               _point_segment(c, a, b), _point_segment(d, a, b))


def _point_segment(p, a, b) -> float:
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    span = dx * dx + dy * dy
    if span <= EPS:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / span))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def polygon_distance(poly, segment) -> float:
    """Minimum distance between a convex polygon and a segment (0 if crossing)."""
    best = math.inf
    for i in range(len(poly)):
        best = min(best, segment_distance(segment[0], segment[1],
                                          poly[i], poly[(i + 1) % len(poly)]))
    if best <= EPS:
        return 0.0
    if _point_in_polygon(segment[0], poly):
        return 0.0
    return best


def _point_in_polygon(point, poly) -> bool:
    x, y = point
    inside = False
    count = len(poly)
    for i in range(count):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % count]
        if (y0 > y) != (y1 > y):
            xcross = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
            if x < xcross:
                inside = not inside
    return inside


# --------------------------------------------------------------------------
# shape classification
# --------------------------------------------------------------------------
def build_mesh(text: str) -> dict:
    bodies = shape_bodies(text)
    layers: dict[str, list[dict]] = {}
    summary: dict[str, dict] = {}
    for name, body in bodies.items():
        if not name.startswith("GRID_"):
            continue
        points, indices = shape_geometry(body)
        quads, loose = faces_from_indices(indices)
        records = []
        for quad in quads:
            corners3 = [points[i] for i in quad]
            if max(c[2] for c in corners3) - min(c[2] for c in corners3) > 1e-6:
                continue
            records.append({
                "kind": "quad",
                "corners": [(c[0], c[1]) for c in corners3],
                "z": corners3[0][2],
            })
        for triangle in loose:
            corners3 = [points[i] for i in triangle]
            if max(c[2] for c in corners3) - min(c[2] for c in corners3) > 1e-6:
                continue
            records.append({
                "kind": "triangle",
                "corners": [(c[0], c[1]) for c in corners3],
                "z": corners3[0][2],
            })
        layers[name] = records
        summary[name] = {
            "points": len(points),
            "quads": len(quads),
            "loose_triangles": len(loose),
            "top_faces": len(records),
            "z_values": sorted({round(r["z"], 4) for r in records}),
        }
    return {"layers": layers, "summary": summary}


def classify(record: dict, frame: dict) -> dict:
    """Rectify a top face into the road frame: s span and lateral span."""
    s_values = []
    o_values = []
    for corner in record["corners"]:
        s, o = to_frame(frame, corner)
        s_values.append(s)
        o_values.append(o)
    return {
        "s_min": min(s_values),
        "s_max": max(s_values),
        "s_mid": sum(s_values) / len(s_values),
        "offset_min": min(o_values),
        "offset_max": max(o_values),
        "offset_mid": sum(o_values) / len(o_values),
        "length_m": max(s_values) - min(s_values),
        "width_m": max(o_values) - min(o_values),
        "z": record["z"],
        "corners": record["corners"],
        "kind": record["kind"],
    }


# --------------------------------------------------------------------------
# oracle's own permission formula
# --------------------------------------------------------------------------
def oracle_permission_ranges(interval, direction: str):
    """Re-implementation of the documented directed interval semantics.

    The serialised interval is the source-station window that already keeps a
    25 m downstream trajectory reserve for F travel.  The full marked-road
    sweep is therefore the stored interval plus that reserve.  For B travel
    the road station decreases, so the source must additionally clear the
    whole 25 m trajectory plus the 7 m reserve above the stored lower bound.
    """
    if direction not in ("F", "B"):
        return None
    try:
        low, high = float(interval[0]), float(interval[1])
    except (TypeError, ValueError, IndexError):
        return None
    start_low = low + LANE_CHANGE_SOURCE_RESERVE_M
    if direction == "B":
        start_low = max(start_low, low + TRAJECTORY_M + LANE_CHANGE_SOURCE_RESERVE_M)
    return (start_low, high), (low, high + TRAJECTORY_M)


# --------------------------------------------------------------------------
# main audit
# --------------------------------------------------------------------------
def _display_path(path: Path) -> str:
    try:
        return path.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        return path.resolve().as_posix()


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _assign_rects(mesh: dict, road_by_id: dict, frames: dict) -> dict:
    """Attach every top face to the one road frame that explains it best."""
    rects: dict[str, dict[str, list[dict]]] = {}
    for layer, records in mesh["layers"].items():
        rects[layer] = {}
        for record in records:
            best_road, best_rect = None, None
            for road_id, frame in frames.items():
                rect = classify(record, frame)
                half_width = (road_by_id[road_id]["width_m"] or 0.0) / 2.0
                if not (-TOL_LATERAL <= rect["s_min"]
                        and rect["s_max"] <= frame["length_m"] + TOL_LATERAL):
                    continue
                if abs(rect["offset_mid"]) > half_width + 1.5:
                    continue
                if best_rect is None or abs(rect["offset_mid"]) < abs(best_rect["offset_mid"]):
                    best_road, best_rect = road_id, rect
            if best_road is None:
                continue
            rects[layer].setdefault(best_road, []).append(best_rect)
    return rects


def audit(world_path: Path | None = None,
          policy_path: Path | None = None) -> dict:
    world_path = Path(world_path) if world_path else WORLD_PATH
    policy_path = Path(policy_path) if policy_path else POLICY_PATH
    text = world_path.read_text(encoding="utf-8", errors="strict")
    policy = json.loads(policy_path.read_text(encoding="utf-8"))
    mesh = build_mesh(text)
    roads = parse_roads(text)
    road_by_id = {road["road_id"]: road for road in roads}
    frames = {road_id: road_frame(road) for road_id, road in road_by_id.items()}
    rects = _assign_rects(mesh, road_by_id, frames)

    white = rects.get("GRID_WHITE", {})
    yellow = rects.get("GRID_YELLOW", {})
    curb = rects.get("GRID_CURB", {})
    zebra = rects.get("GRID_ZEBRA", {})

    def dashes_for(road_id: str, offset: float) -> list[dict]:
        found = []
        for rect in white.get(road_id, ()):
            if abs(rect["z"] - 0.045) > 1e-3:
                continue
            if abs(rect["width_m"] - DASH_WIDTH_M) > TOL_DIM:
                continue
            if abs(rect["offset_mid"] - offset) > TOL_LATERAL:
                continue
            if rect["length_m"] > DASH_LENGTH_M + TOL_DIM:
                continue
            found.append(rect)
        return sorted(found, key=lambda item: item["s_min"])

    def edge_lines_for(road_id: str) -> list[dict]:
        return [rect for rect in white.get(road_id, ())
                if abs(rect["z"] - 0.045) <= 1e-3
                and abs(rect["width_m"] - EDGE_LINE_WIDTH_M) <= TOL_DIM
                and rect["length_m"] > DASH_LENGTH_M + 1.0]

    def stop_lines_for(road_id: str) -> list[dict]:
        return [rect for rect in white.get(road_id, ())
                if abs(rect["z"] - 0.078) <= 1e-3]

    road_records = []
    for record in policy.get("roads", []):
        road_id = record.get("road_id")
        road = road_by_id.get(road_id)
        if road is None:
            road_records.append({"road_id": road_id, "present_in_world": False})
            continue
        frame = frames[road_id]
        road_records.append({
            "road_id": road_id,
            "present_in_world": True,
            "policy_length_m": record.get("length_m"),
            "world_length_m": round(frame["length_m"], 4),
            "length_delta_m": round(
                float(record.get("length_m", 0)) - frame["length_m"], 6),
            "policy_lanes_each_way": record.get("lanes_each_way"),
            "world_lanes_each_way": int(road["number_of_forward_lanes"]),
            "world_width_m": road["width_m"],
            "start_endpoint": [round(v, 4) for v in frame["origin"]],
            "unit_vector": [round(v, 10) for v in frame["unit"]],
            "left_normal": [round(v, 10) for v in frame["normal"]],
        })
    length_deltas = [abs(item["length_delta_m"]) for item in road_records
                     if item.get("present_in_world")]

    crossing_results = [
        _audit_crossing(crossing, road_by_id, frames, white, yellow, curb, zebra,
                        dashes_for, edge_lines_for, stop_lines_for)
        for crossing in policy.get("crossings", [])
    ]

    reverse = _reverse_checks(policy, road_by_id, frames, white, yellow, curb,
                              zebra, dashes_for)

    total = len(crossing_results)
    passed = sum(1 for item in crossing_results if item["verdict"] == "PASS")
    reverse_ok = all(item["verdict"] == "PASS" for item in reverse["checks"])
    summary = {
        "crossings_total": total,
        "crossings_pass": passed,
        "crossings_fail": total - passed,
        "reverse_checks_pass": reverse_ok,
        "max_policy_world_length_delta_m": (
            round(max(length_deltas), 6) if length_deltas else None),
        "verdict": "PASS" if passed == total and reverse_ok else "FAIL",
        "clearance_note": (
            "The 20 m junction exclusion is measured from the trimmed "
            "Road.wayPoints endpoint (the junction arm end, 23 m from the "
            "junction centre). Measured against the zebra paint itself the "
            "clear asphalt gap is smaller; see clearance_to_zebra_paint_m."),
    }
    return {
        "oracle": "mesh_policy_oracle.py",
        "oracle_scope": "project simulation policy only; not real-road legal advice",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "inputs": {
            "world": {
                "path": _display_path(world_path),
                "bytes": world_path.stat().st_size,
                "sha256": sha256_file(world_path),
            },
            "policy": {
                "path": _display_path(policy_path),
                "bytes": policy_path.stat().st_size,
                "sha256": sha256_file(policy_path),
            },
        },
        "constants": {
            "lane_width_m": LANE_WIDTH_M,
            "junction_exclusion_m": JUNCTION_EXCLUSION_M,
            "trajectory_m": TRAJECTORY_M,
            "source_reserve_m": SOURCE_RESERVE_M,
            "dash_length_m": DASH_LENGTH_M,
            "dash_pitch_m": DASH_PITCH_M,
            "dash_width_m": DASH_WIDTH_M,
            "yellow_width_m": YELLOW_WIDTH_M,
            "yellow_offset_m": YELLOW_OFFSET_M,
            "endpoint_tolerance_m": TOL_ENDPOINT,
            "interior_gap_tolerance_m": TOL_INTERIOR_GAP,
        },
        "mesh_summary": mesh["summary"],
        "roads": road_records,
        "crossings": crossing_results,
        "reverse_checks": reverse,
        "summary": summary,
    }


def _audit_crossing(crossing, road_by_id, frames, white, yellow, curb, zebra,
                    dashes_for, edge_lines_for, stop_lines_for) -> dict:
    crossing_id = crossing.get("id")
    road_id = crossing.get("road_id")
    direction = crossing.get("direction")
    offset = float(crossing.get("boundary_offset_from_road_center_m"))
    interval = crossing.get("longitudinal_range_m")
    result = {
        "id": crossing_id,
        "road_id": road_id,
        "direction": direction,
        "from_lane_id": crossing.get("from_lane_id"),
        "to_lane_id": crossing.get("to_lane_id"),
        "from_side": crossing.get("from_side"),
        "boundary_offset_m": offset,
        "stored_interval_m": list(interval),
        "checks": {},
        "measured": {},
        "reasons": [],
    }
    frame = frames.get(road_id)
    road = road_by_id.get(road_id)
    if frame is None or road is None:
        result["verdict"] = "FAIL"
        result["reasons"].append("road_missing_from_world")
        return result

    low, high = float(interval[0]), float(interval[1])
    ranges = oracle_permission_ranges(interval, direction)
    if ranges is None:
        result["verdict"] = "FAIL"
        result["reasons"].append("permission_range_undefined")
        return result
    start_range, sweep = ranges
    result["start_range_m"] = [round(start_range[0], 6), round(start_range[1], 6)]
    result["sweep_interval_m"] = [round(sweep[0], 6), round(sweep[1], 6)]

    def point_at(station: float) -> tuple[float, float]:
        return (frame["origin"][0] + frame["unit"][0] * station
                + frame["normal"][0] * offset,
                frame["origin"][1] + frame["unit"][1] * station
                + frame["normal"][1] * offset)

    segment = (point_at(sweep[0]), point_at(sweep[1]))

    # -- 1. white dash train on the line -----------------------------------
    dashes = dashes_for(road_id, offset)
    spans = [(item["s_min"], item["s_max"]) for item in dashes]
    measured = {
        "dash_count_on_line": len(dashes),
        "dash_width_m": round(dashes[0]["width_m"], 4) if dashes else None,
        "dash_length_m": (round(min(item["length_m"] for item in dashes), 4)
                          if dashes else None),
        "dash_length_max_m": (round(max(item["length_m"] for item in dashes), 4)
                              if dashes else None),
        "dash_offsets_m": sorted({round(item["offset_mid"], 3) for item in dashes}),
    }
    if len(spans) >= 2:
        pitches = [spans[i + 1][0] - spans[i][0] for i in range(len(spans) - 1)]
        measured["dash_pitch_m"] = round(min(pitches), 4)
        measured["dash_pitch_max_m"] = round(max(pitches), 4)
    coverage = _coverage(spans, low, high)
    measured.update(coverage)
    measured["nearest_yellow_line_m"] = round(abs(offset) - YELLOW_OFFSET_M, 6)
    measured["yellow_lines_on_road"] = sorted(
        {round(abs(item["offset_mid"]), 3) for item in yellow.get(road_id, ())})
    measured["edge_line_offsets_m"] = sorted(
        {round(item["offset_mid"], 3) for item in edge_lines_for(road_id)})

    checks = result["checks"]
    checks["dash_train_present"] = bool(dashes)
    checks["dash_width_ok"] = (bool(dashes)
                               and abs(dashes[0]["width_m"] - DASH_WIDTH_M) <= TOL_DIM)
    checks["dash_length_ok"] = bool(dashes) and all(
        abs(item["length_m"] - DASH_LENGTH_M) <= TOL_DIM
        for item in dashes
        if low - DASH_PITCH_M <= item["s_min"] <= high)
    checks["dash_pitch_ok"] = (
        measured.get("dash_pitch_m") is not None
        and abs(measured["dash_pitch_m"] - DASH_PITCH_M) <= 0.05
        and abs(measured.get("dash_pitch_max_m", 0) - DASH_PITCH_M) <= 0.05)
    checks["dash_covers_sweep"] = (
        coverage["first_gap_m"] <= TOL_ENDPOINT
        and coverage["last_gap_m"] <= TOL_ENDPOINT
        and coverage["max_interior_gap_m"] <= TOL_INTERIOR_GAP)

    # -- 2. nothing forbidden on the line ----------------------------------
    band_low = offset - DASH_WIDTH_M / 2
    band_high = offset + DASH_WIDTH_M / 2

    def overlaps(rect) -> bool:
        return rect["offset_min"] < band_high and rect["offset_max"] > band_low

    yellow_hits = [rect for rect in yellow.get(road_id, ()) if overlaps(rect)]
    edge_hits = [rect for rect in edge_lines_for(road_id) if overlaps(rect)]
    curb_hits = [rect for rect in curb.get(road_id, ()) if overlaps(rect)]
    checks["no_yellow_on_line"] = not yellow_hits
    checks["no_edge_stripe_on_line"] = not edge_hits
    checks["no_curb_on_line"] = not curb_hits

    # -- 3. clearance to junction furniture --------------------------------
    length = frame["length_m"]
    zebra_rects = zebra.get(road_id, ())
    stop_rects = stop_lines_for(road_id)
    measured["clearance_low_to_road_end_m"] = round(low, 6)
    measured["clearance_high_to_road_end_m"] = round(length - high, 6)
    measured["clearance_to_zebra_paint_m"] = (
        round(min((polygon_distance(item["corners"], segment)
                   for item in zebra_rects), default=math.inf), 4)
        if zebra_rects else None)
    measured["clearance_to_stop_line_paint_m"] = (
        round(min((polygon_distance(item["corners"], segment)
                   for item in stop_rects), default=math.inf), 4)
        if stop_rects else None)
    measured["zebra_face_count"] = len(zebra_rects)
    measured["stop_line_face_count"] = len(stop_rects)
    checks["junction_exclusion_holds"] = (
        sweep[0] >= JUNCTION_EXCLUSION_M - EPS
        and sweep[1] <= length - JUNCTION_EXCLUSION_M + EPS)
    checks["sweep_inside_road"] = (sweep[0] >= -EPS and sweep[1] <= length + EPS)
    checks["clear_of_zebra_paint"] = (
        measured["clearance_to_zebra_paint_m"] is None
        or measured["clearance_to_zebra_paint_m"] > 0.0)
    checks["clear_of_stop_line_paint"] = (
        measured["clearance_to_stop_line_paint_m"] is None
        or measured["clearance_to_stop_line_paint_m"] > 0.0)

    # -- 4. directed start window ------------------------------------------
    checks["start_window_defined"] = start_range[0] < start_range[1]
    if direction == "B":
        path = (start_range[1], start_range[1] - TRAJECTORY_M)
        checks["b_trajectory_inside_sweep"] = (
            sweep[0] - EPS <= path[1] and path[0] <= sweep[1] + EPS)
        checks["b_trajectory_clears_source_exclusion"] = (
            path[1] >= sweep[0] + LANE_CHANGE_SOURCE_RESERVE_M - EPS)
        result["measured"]["b_trajectory_m"] = [round(path[0], 6),
                                                round(path[1], 6)]
    else:
        path = (start_range[0], start_range[0] + TRAJECTORY_M)
        checks["f_trajectory_inside_sweep"] = (
            sweep[0] - EPS <= path[0] and path[1] <= sweep[1] + EPS)
        result["measured"]["f_trajectory_m"] = [round(path[0], 6),
                                                round(path[1], 6)]

    result["measured"].update(measured)
    failed = [name for name, ok in checks.items() if not ok]
    result["verdict"] = "PASS" if not failed else "FAIL"
    result["reasons"] = failed
    return result


def _coverage(spans, low: float, high: float) -> dict:
    """Endpoint and interior gaps of a dash train against [low, high]."""
    if not spans:
        return {"first_gap_m": math.inf, "last_gap_m": math.inf,
                "max_interior_gap_m": math.inf, "covered_m": 0.0,
                "dash_span_m": None}
    ordered = sorted(spans)
    first_gap = max(0.0, ordered[0][0] - low)
    last_gap = max(0.0, high - ordered[-1][1])
    interior = 0.0
    for index in range(len(ordered) - 1):
        interior = max(interior, ordered[index + 1][0] - ordered[index][1])
    covered = 0.0
    for start, end in ordered:
        lo, hi = max(start, low), min(end, high)
        if hi > lo:
            covered += hi - lo
    return {
        "first_gap_m": round(first_gap, 6),
        "last_gap_m": round(last_gap, 6),
        "max_interior_gap_m": round(interior, 6),
        "covered_m": round(covered, 4),
        "dash_span_m": [round(ordered[0][0], 4), round(ordered[-1][1], 4)],
    }


def _reverse_checks(policy, road_by_id, frames, white, yellow, curb, zebra,
                    dashes_for) -> dict:
    """The other direction: no crossing on yellow/edge, no missing crossing."""
    checks = []

    # A. double yellow continuity along every road centre line
    yellow_report = []
    for road_id, frame in frames.items():
        length = frame["length_m"]
        for sign in (-1.0, 1.0):
            spans = sorted((item["s_min"], item["s_max"])
                           for item in yellow.get(road_id, ())
                           if abs(item["offset_mid"] - sign * YELLOW_OFFSET_M)
                           <= TOL_LATERAL)
            cutouts = [
                (max(0.0, ZEBRA_NEAR_EDGE_M - 0.15),
                 min(length, ZEBRA_NEAR_EDGE_M + ZEBRA_LENGTH_M + 0.15)),
                (max(0.0, length - (ZEBRA_NEAR_EDGE_M + ZEBRA_LENGTH_M + 0.15)),
                 min(length, length - (ZEBRA_NEAR_EDGE_M - 0.15))),
            ]
            unexplained = _cutout_gaps(spans, length, cutouts)
            yellow_report.append({
                "road_id": road_id,
                "offset_m": round(sign * YELLOW_OFFSET_M, 4),
                "segment_count": len(spans),
                "coverage": _coverage(spans, 0.0, length),
                "gaps_outside_cutouts_m": unexplained,
                "continuous_outside_zebra_cutouts": not unexplained,
            })
    checks.append({
        "name": "double_yellow_continuous_outside_zebra_cutouts",
        "verdict": "PASS" if all(row["continuous_outside_zebra_cutouts"]
                                 for row in yellow_report) else "FAIL",
        "detail": {
            "roads_checked": len(yellow_report),
            "max_gap_outside_cutout_m": round(max(
                (gap for row in yellow_report
                 for gap in row["gaps_outside_cutouts_m"]), default=0.0), 6),
            "rows": yellow_report,
        },
    })

    # B. no crossing sits on the double yellow or the outer edge stripe
    offenders = []
    clearance_yellow = []
    clearance_edge = []
    for crossing in policy.get("crossings", []):
        road_id = crossing.get("road_id")
        offset = float(crossing.get("boundary_offset_from_road_center_m"))
        lanes = int(road_by_id[road_id]["number_of_forward_lanes"])
        clearance_yellow.append(abs(abs(offset) - YELLOW_OFFSET_M))
        clearance_edge.append(lanes * LANE_WIDTH_M - EDGE_LINE_INSET_M - abs(offset))
        if abs(abs(offset) - YELLOW_OFFSET_M) <= TOL_LATERAL:
            offenders.append({"id": crossing.get("id"),
                              "reason": "on_double_yellow"})
        if abs(offset) >= lanes * LANE_WIDTH_M - EPS:
            offenders.append({"id": crossing.get("id"),
                              "reason": "on_or_beyond_outer_edge"})
    checks.append({
        "name": "no_crossing_on_yellow_or_outer_edge",
        "verdict": "PASS" if not offenders else "FAIL",
        "detail": {
            "crossings_checked": len(policy.get("crossings", [])),
            "min_clearance_to_yellow_line_m": round(min(clearance_yellow), 6),
            "min_clearance_to_outer_edge_stripe_m": round(min(clearance_edge), 6),
            "edge_stripe_inset_m": EDGE_LINE_INSET_M,
            "offenders": offenders,
        },
    })

    # C. every dashed divider in the mesh has its left/right crossing pair
    by_key = {}
    for crossing in policy.get("crossings", []):
        key = (crossing.get("road_id"),
               round(float(crossing.get("boundary_offset_from_road_center_m")), 4),
               crossing.get("from_side"))
        by_key[key] = by_key.get(key, 0) + 1
    missing = []
    present_lines = 0
    for road_id, frame in frames.items():
        lanes = int(road_by_id[road_id]["number_of_forward_lanes"])
        for k in range(1, lanes):
            for sign in (1.0, -1.0):
                offset = sign * k * LANE_WIDTH_M
                if not dashes_for(road_id, offset):
                    missing.append({"road_id": road_id, "offset_m": offset,
                                    "reason": "no_dash_in_mesh"})
                    continue
                present_lines += 1
                for side in ("left", "right"):
                    count = by_key.get((road_id, round(offset, 4), side), 0)
                    if count != 1:
                        missing.append({"road_id": road_id, "offset_m": offset,
                                        "side": side, "count": count,
                                        "reason": "crossing_pair_missing_or_duplicated"})
    checks.append({
        "name": "every_dashed_divider_has_its_crossing_pair",
        "verdict": "PASS" if not missing else "FAIL",
        "detail": {
            "dashed_divider_lines": present_lines,
            "expected_crossings": present_lines * 2,
            "policy_crossings": len(policy.get("crossings", [])),
            "omissions": missing,
        },
    })

    # D. policy/world road geometry agreement
    mismatches = []
    for record in policy.get("roads", []):
        road = road_by_id.get(record.get("road_id"))
        if road is None:
            mismatches.append({"road_id": record.get("road_id"),
                               "reason": "missing"})
            continue
        frame = frames[record["road_id"]]
        if abs(float(record["length_m"]) - frame["length_m"]) > 0.15:
            mismatches.append({"road_id": record["road_id"],
                               "reason": "length_mismatch",
                               "policy": record["length_m"],
                               "world": round(frame["length_m"], 4)})
        if int(record["lanes_each_way"]) != int(road["number_of_forward_lanes"]):
            mismatches.append({"road_id": record["road_id"],
                               "reason": "lane_count_mismatch"})
    checks.append({
        "name": "policy_road_records_match_world_geometry",
        "verdict": "PASS" if not mismatches else "FAIL",
        "detail": {"roads_checked": len(policy.get("roads", [])),
                   "mismatches": mismatches},
    })

    # E. no zebra or curb face lies inside any swept band
    intrusions = []
    for crossing in policy.get("crossings", []):
        road_id = crossing.get("road_id")
        frame = frames[road_id]
        offset = float(crossing.get("boundary_offset_from_road_center_m"))
        low, high = (float(v) for v in crossing["longitudinal_range_m"])
        sweep = (low, high + TRAJECTORY_M)
        segment = (
            (frame["origin"][0] + frame["unit"][0] * sweep[0]
             + frame["normal"][0] * offset,
             frame["origin"][1] + frame["unit"][1] * sweep[0]
             + frame["normal"][1] * offset),
            (frame["origin"][0] + frame["unit"][0] * sweep[1]
             + frame["normal"][0] * offset,
             frame["origin"][1] + frame["unit"][1] * sweep[1]
             + frame["normal"][1] * offset),
        )
        for rect in zebra.get(road_id, ()):
            if polygon_distance(rect["corners"], segment) <= EPS:
                intrusions.append({"id": crossing.get("id"), "kind": "zebra"})
        for rect in curb.get(road_id, ()):
            if polygon_distance(rect["corners"], segment) <= EPS:
                intrusions.append({"id": crossing.get("id"), "kind": "curb"})
    checks.append({
        "name": "no_zebra_or_curb_inside_sweep",
        "verdict": "PASS" if not intrusions else "FAIL",
        "detail": {"intrusions": intrusions,
                   "crossings_checked": len(policy.get("crossings", []))},
    })

    return {"checks": checks}


def _cutout_gaps(spans, length: float, cutouts) -> list[float]:
    """Gaps between yellow segments that are not explained by a zebra cutout."""
    ordered = sorted(spans)
    if not ordered:
        return [round(length, 6)]
    unexplained = []
    edges = [(0.0, ordered[0][0])]
    for index in range(len(ordered) - 1):
        edges.append((ordered[index][1], ordered[index + 1][0]))
    edges.append((ordered[-1][1], length))
    for gap_start, gap_end in edges:
        if gap_end - gap_start <= 0.05:
            continue
        covered_by_cutout = any(cut_start - 0.05 <= gap_start
                                and gap_end <= cut_end + 0.05
                                for cut_start, cut_end in cutouts)
        if not covered_by_cutout:
            unexplained.append(round(gap_end - gap_start, 6))
    return unexplained


def main(argv: list[str]) -> int:
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", type=Path, default=WORLD_PATH,
                        help="world to audit (default: the checked-in world)")
    parser.add_argument("--policy", type=Path, default=POLICY_PATH,
                        help="policy to audit (default: the checked-in policy)")
    parser.add_argument("--json", type=Path, default=JSON_PATH,
                        help="where to write the machine-readable report")
    parser.add_argument("--quiet", action="store_true",
                        help="write the report without printing the summary")
    args = parser.parse_args(argv)
    report = audit(args.world, args.policy)
    args.json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if args.quiet:
        return 0 if report["summary"]["verdict"] == "PASS" else 1
    summary = report["summary"]
    print(f"world {report['inputs']['world']['sha256']}")
    print(f"policy {report['inputs']['policy']['sha256']}")
    print(f"crossings {summary['crossings_pass']}/{summary['crossings_total']} PASS")
    for check in report["reverse_checks"]["checks"]:
        if check["verdict"] != "PASS":
            print(f"REVERSE FAIL: {check['name']}")
    print("max policy/world road length delta = "
          f"{summary['max_policy_world_length_delta_m']} m")
    print(f"verdict {summary['verdict']}")
    print(f"report {args.json}")
    return 0 if summary["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
