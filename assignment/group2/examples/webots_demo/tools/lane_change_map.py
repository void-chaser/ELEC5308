"""Versioned, fail-closed lane-boundary policy for generated Webots maps.

The policy is a statement about this project simulation's generated mesh. It
does not infer real-road legality from lane headings or Road topology.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any

POLICY_SCHEMA_VERSION = 2
JUNCTION_EXCLUSION_M = 20.0
LANE_CHANGE_TRAJECTORY_M = 25.0
LANE_WIDTH_M = 3.5
ROAD_JUNCTION_REACH_M = 23.0
UNKNOWN_PERMISSION = "prohibited"
LANE_CHANGE_SOURCE_RESERVE_M = 7.0
MARKING_EVIDENCE = [
    {
        "boundary_type": "same_direction_lane_divider",
        "marking_type": "dashed_white",
        "crossing_permission": "candidate_allowed",
        "marking_layers": ["GRID_WHITE"],
        "generator": "examples/webots_demo/tools/generate_grid_roads.py:road_meshes",
        "rule": "interior same-direction divider; 0.15 m white dashes, 4 m long every 10 m",
    },
    {
        "boundary_type": "opposing_traffic_divider",
        "marking_type": "double_yellow_solid",
        "crossing_permission": "prohibited",
        "marking_layers": ["GRID_YELLOW"],
        "generator": "examples/webots_demo/tools/generate_grid_roads.py:road_meshes",
        "rule": "two continuous 0.13 m yellow lines at offsets -0.22 m and +0.22 m; cut only at zebra crossing",
    },
    {
        "boundary_type": "outer_road_edge_and_curb",
        "marking_type": "solid_white_with_raised_curb",
        "crossing_permission": "prohibited",
        "marking_layers": ["GRID_WHITE", "GRID_CURB", "GRID_CONCRETE"],
        "generator": "examples/webots_demo/tools/generate_grid_roads.py:road_meshes",
        "rule": "continuous 0.14 m white edge stripe with raised curb and sidewalk",
    },
    {
        "boundary_type": "junction_and_crosswalk",
        "marking_type": "zebra_and_stop_line",
        "crossing_permission": "prohibited",
        "marking_layers": ["GRID_ZEBRA", "GRID_WHITE"],
        "generator": "examples/webots_demo/tools/generate_grid_roads.py:junction_meshes",
        "rule": "junction approach zebra stripes and inbound stop line; no lane change through junction/crosswalk region",
    },
]


def sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def policy_path_for_world(world_path: str | Path) -> Path:
    return Path(world_path).with_suffix(".lane_change_policy.json")


def build_policy(roads: list[Any], world_path: str | Path,
                 actor_defs: list[str] | tuple[str, ...] = (), *,
                 source_world_file: str | None = None) -> dict[str, Any]:
    """Build directed crossings from the grid generator's explicit mesh rule.

    `source_world_file` records the authored world's identity.  The map is
    preserved byte-for-byte under a compatibility file name, so a rebuild of
    those exact bytes passes that recorded name explicitly instead of deriving
    it from the checkout path.
    """
    world_path = Path(world_path)
    road_records = []
    crossings = []
    for road in roads:
        # The world Road.wayPoints are trimmed by segment_ends() at linked
        # junctions; marking meshes and generated lane s values use that same
        # shortened Road segment rather than the 150 m grid-node spacing.
        dx, dy = road.end[0] - road.start[0], road.end[1] - road.start[1]
        full_length = math.hypot(dx, dy)
        ux, uy = dx / full_length, dy / full_length
        trim_start = ROAD_JUNCTION_REACH_M if road.start_junction else 0.0
        trim_end = ROAD_JUNCTION_REACH_M if road.end_junction else 0.0
        start = (road.start[0] + ux * trim_start,
                 road.start[1] + uy * trim_start)
        end = (road.end[0] - ux * trim_end,
               road.end[1] - uy * trim_end)
        length = math.hypot(end[0] - start[0], end[1] - start[1])
        road_records.append({
            "road_id": road.id,
            "length_m": round(length, 4),
            "lanes_each_way": int(road.lanes_each_way),
            "lane_width_m": LANE_WIDTH_M,
            "start_junction": road.start_junction or None,
            "end_junction": road.end_junction or None,
            "mesh_evidence": {
                "marking_layer": "GRID_WHITE",
                "rule": "same-direction dividers are 0.15 m white dashes, 4 m long every 10 m",
                "source": "examples/webots_demo/tools/generate_grid_roads.py:road_meshes",
            },
        })
        last_allowed_start = length - JUNCTION_EXCLUSION_M - LANE_CHANGE_TRAJECTORY_M
        if last_allowed_start <= JUNCTION_EXCLUSION_M:
            continue
        for direction in ("F", "B"):
            signed_boundary = 1.0 if direction == "F" else -1.0
            for lane_index in range(road.lanes_each_way - 1):
                inner = f"{road.id}:{direction}{lane_index}"
                outer = f"{road.id}:{direction}{lane_index + 1}"
                boundary_offset = signed_boundary * (lane_index + 1) * LANE_WIDTH_M
                crossings.append(_crossing(
                    road.id, direction, inner, outer, "left", lane_index,
                    boundary_offset, length, road.start_junction, road.end_junction,
                ))
                crossings.append(_crossing(
                    road.id, direction, outer, inner, "right", lane_index + 1,
                    boundary_offset, length, road.start_junction, road.end_junction,
                ))

    return {
        "schema_version": POLICY_SCHEMA_VERSION,
        "policy_id": "group2_city_white_dashes_only_v2",
        "source_world_file": source_world_file or world_path.name,
        "source_world_sha256": sha256_file(world_path),
        "coordinate_system": "Webots world XY; road_s_m is arc length from Road.wayPoints[0]",
        "policy": {
            "candidate_allowed_marking": "dashed_white",
            "double_yellow": "prohibited",
            "curb": "prohibited",
            "junction_and_crosswalk": "prohibited",
            "other_or_unknown": UNKNOWN_PERMISSION,
            "junction_exclusion_m": JUNCTION_EXCLUSION_M,
            "trajectory_reserve_m": LANE_CHANGE_TRAJECTORY_M,
        },
        "marking_evidence": json.loads(json.dumps(MARKING_EVIDENCE)),
        "actor_defs": sorted(set(actor_defs)),
        "roads": road_records,
        "crossings": crossings,
    }


def _crossing(road_id: str, direction: str, from_lane: str, to_lane: str,
              side: str, from_index: int, offset: float, length: float,
              start_junction: str, end_junction: str) -> dict[str, Any]:
    return {
        "id": f"{from_lane}->{to_lane}:{side}",
        "road_id": road_id,
        "direction": direction,
        "from_lane_id": from_lane,
        "to_lane_id": to_lane,
        "from_lane_index": from_index,
        "from_side": side,
        "boundary_offset_from_road_center_m": round(offset, 4),
        "longitudinal_range_m": [JUNCTION_EXCLUSION_M,
                                 round(length - JUNCTION_EXCLUSION_M - LANE_CHANGE_TRAJECTORY_M, 4)],
        "marking_type": "dashed_white",
        "crossing_permission": "allowed",
        "evidence": {
            "kind": "generated_webots_mesh",
            "world_file": "group2_city_demo.wbt",
            "marking_layer": "GRID_WHITE",
            "generator": "examples/webots_demo/tools/generate_grid_roads.py",
            "rule": "road_meshes same-direction lane divider loop; lane_width=3.5 m; dash=4 m / 10 m pitch",
            "source_world_sha256": None,
            "review_scope": "project simulation policy only; candidate permission, not real-road legal advice",
        },
    }


def attach_policy(graph: dict[str, Any], policy: dict[str, Any],
                  policy_file: str | Path) -> dict[str, Any]:
    """Add boundary records only after checking policy/world/road agreement."""
    policy_file = Path(policy_file)
    policy_meta = policy if isinstance(policy, dict) else {}
    try:
        valid, reason = validate_policy(policy, graph=graph)
    except Exception:  # noqa: BLE001 - a failure to evaluate is a denial, never a grant
        valid, reason = False, "policy_schema_invalid"
    graph_world = graph.get("source_world_sha256") if isinstance(graph, dict) else None
    if valid and graph_world != policy_meta.get("source_world_sha256"):
        # Keep a more specific reason from validate_policy; never widen.
        valid, reason = False, "world_hash_mismatch"
    if valid:
        try:
            crossings = json.loads(json.dumps(policy["crossings"]))
            for crossing in crossings:
                crossing["evidence"]["source_world_sha256"] = policy["source_world_sha256"]
        except (KeyError, TypeError, ValueError):
            # Never publish a partial boundary list: an unreadable crossing is
            # a denial, and the map must record why.
            valid, reason, crossings = False, "malformed_crossing_evidence", []
    else:
        crossings = []
    graph["lane_boundaries"] = crossings
    graph["lane_change_map"] = {
        "schema_version": POLICY_SCHEMA_VERSION,
        "valid": bool(valid),
        "reason": reason,
        "policy_id": policy_meta.get("policy_id"),
        "policy_file": policy_file.name,
        "policy_sha256": sha256_file(policy_file) if policy_file.is_file() else None,
        "source_world_file": policy_meta.get("source_world_file"),
        "source_world_sha256": policy_meta.get("source_world_sha256"),
        "actor_defs": list(policy_meta.get("actor_defs", ())) if valid else [],
        "junction_exclusion_m": JUNCTION_EXCLUSION_M,
        "trajectory_reserve_m": LANE_CHANGE_TRAJECTORY_M,
        "boundary_count": len(crossings),
    }
    return graph


def _is_number(value: Any) -> bool:
    """True for a real JSON number, and False for bool and for numeric strings."""
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def validate_policy(policy: Any, *, graph: dict[str, Any] | None = None,
                    world_path: str | Path | None = None) -> tuple[bool, str | None]:
    """Validate schemas, directed adjacency, geometry, ranges and freshness."""
    if not isinstance(policy, dict) or policy.get("schema_version") != POLICY_SCHEMA_VERSION:
        return False, "unsupported_policy_schema"
    if world_path is not None:
        try:
            if sha256_file(world_path) != policy.get("source_world_sha256"):
                return False, "world_hash_mismatch"
        except OSError:
            return False, "world_unavailable"
    rules = policy.get("policy")
    if not isinstance(rules, dict) or rules.get("other_or_unknown") != UNKNOWN_PERMISSION:
        return False, "invalid_default_policy"
    if rules.get("candidate_allowed_marking") != "dashed_white":
        return False, "invalid_candidate_marking"
    if rules.get("double_yellow") != "prohibited" or rules.get("curb") != "prohibited":
        return False, "invalid_forbidden_boundary_policy"
    evidence = policy.get("marking_evidence")
    if not isinstance(evidence, list) or evidence != MARKING_EVIDENCE:
        return False, "missing_or_conflicting_marking_evidence"
    roads = policy.get("roads")
    crossings = policy.get("crossings")
    actor_defs = policy.get("actor_defs")
    if not isinstance(roads, list) or not isinstance(crossings, list) or not isinstance(actor_defs, list):
        return False, "missing_policy_arrays"
    road_by_id = {r.get("road_id"): r for r in roads if isinstance(r, dict)}
    if len(road_by_id) != len(roads) or any(not isinstance(r, dict) for r in roads):
        return False, "duplicate_or_malformed_roads"
    if (not actor_defs or any(not isinstance(x, str) or not x for x in actor_defs)
            or len(set(actor_defs)) != len(actor_defs)):
        return False, "duplicate_or_malformed_actor_defs"
    if graph is not None:
        graph_roads = graph.get("roads", {})
        graph_lanes = graph.get("lanes", {})
        if not isinstance(graph_roads, dict) or not isinstance(graph_lanes, dict):
            return False, "malformed_graph_roads_or_lanes"
        if set(road_by_id) != set(graph_roads):
            return False, "road_id_mismatch"
        for road_id, rule in road_by_id.items():
            # A malformed record must deny, not raise: the caller treats a
            # raised exception as "unknown", and unknown is not a permission.
            try:
                road = graph_roads[road_id]
                lane_width = float(road["width_m"]) / int(road["number_of_lanes"])
                lane_count = int(road["number_of_forward_lanes"])
                graph_length = float(road.get("length_m", -2))
            except (KeyError, TypeError, ValueError, OverflowError, ZeroDivisionError):
                return False, "malformed_road_record"
            # A JSON string such as "2" or "3.5" must not be coerced into a
            # number: accepting it would let a malformed policy look valid.
            if not _is_int(rule.get("lanes_each_way")) or not _is_number(rule.get("length_m")):
                return False, "malformed_road_record"
            rule_lanes = int(rule["lanes_each_way"])
            rule_length = float(rule["length_m"])
            if not math.isfinite(rule_length) or not math.isfinite(graph_length):
                return False, "malformed_road_record"
            if abs(lane_width - LANE_WIDTH_M) > 1e-4:
                return False, "lane_width_mismatch"
            if rule_lanes != lane_count:
                return False, "lane_count_mismatch"
            if abs(rule_length - graph_length) > 0.15:
                return False, "road_length_mismatch"
            if (rule.get("start_junction") or "") != (road.get("start_junction") or ""):
                return False, "start_junction_mismatch"
            if (rule.get("end_junction") or "") != (road.get("end_junction") or ""):
                return False, "end_junction_mismatch"

    seen_ids: set[str] = set()
    seen_pairs: set[tuple[str, str, str]] = set()
    for crossing in crossings:
        if not isinstance(crossing, dict):
            return False, "malformed_crossing"
        ident = crossing.get("id")
        source, target, side = (crossing.get(k) for k in ("from_lane_id", "to_lane_id", "from_side"))
        if not all(isinstance(v, str) and v for v in (ident, source, target)) or side not in ("left", "right"):
            return False, "malformed_crossing_identity"
        if ident in seen_ids or (source, target, side) in seen_pairs:
            return False, "duplicate_crossing"
        seen_ids.add(ident)
        seen_pairs.add((source, target, side))
        if crossing.get("marking_type") != "dashed_white" or crossing.get("crossing_permission") != "allowed":
            return False, "unknown_or_forbidden_crossing_record"
        evidence = crossing.get("evidence")
        if not isinstance(evidence, dict) or evidence.get("kind") != "generated_webots_mesh":
            return False, "missing_mesh_evidence"
        if not evidence.get("generator") or evidence.get("marking_layer") != "GRID_WHITE":
            return False, "incomplete_mesh_evidence"
        if evidence.get("source_world_sha256") not in (None, policy.get("source_world_sha256")):
            return False, "crossing_world_hash_mismatch"
        road_id = crossing.get("road_id")
        road = road_by_id.get(road_id)
        if road is None or source.split(":", 1)[0] != road_id or target.split(":", 1)[0] != road_id:
            return False, "crossing_road_mismatch"
        if not _is_int(road.get("lanes_each_way")) or not _is_number(road.get("length_m")):
            return False, "malformed_road_record"
        if not _is_int(crossing.get("from_lane_index")):
            return False, "malformed_crossing_field"
        count = int(road["lanes_each_way"])
        length = float(road["length_m"])
        stored_index = int(crossing["from_lane_index"])
        direction = crossing.get("direction")
        expected_prefix = f"{road_id}:{direction}"
        try:
            source_index = int(source.split(expected_prefix, 1)[1])
            target_index = int(target.split(expected_prefix, 1)[1])
        except (ValueError, IndexError, TypeError):
            return False, "crossing_direction_mismatch"
        if direction not in ("F", "B") or not (0 <= source_index < count and 0 <= target_index < count):
            return False, "crossing_lane_index_out_of_range"
        if abs(target_index - source_index) != 1:
            return False, "non_adjacent_lane_pair"
        expected_side = "left" if target_index > source_index else "right"
        if side != expected_side or stored_index != source_index:
            return False, "crossing_side_mismatch"
        expected_offset = (1.0 if direction == "F" else -1.0) * max(source_index, target_index) * LANE_WIDTH_M
        offset_raw = crossing.get("boundary_offset_from_road_center_m")
        if not _is_number(offset_raw):
            return False, "malformed_crossing_field"
        offset_value = float(offset_raw)
        if not math.isfinite(offset_value):
            return False, "boundary_offset_mismatch"
        if abs(offset_value - expected_offset) > 1e-4:
            return False, "boundary_offset_mismatch"
        longitudinal = crossing.get("longitudinal_range_m")
        if not isinstance(longitudinal, list) or len(longitudinal) != 2:
            return False, "malformed_longitudinal_range"
        if not all(_is_number(value) for value in longitudinal):
            return False, "malformed_crossing_field"
        start, end = (float(value) for value in longitudinal)
        if (not all(math.isfinite(v) for v in (start, end, length))
                or start < JUNCTION_EXCLUSION_M - 1e-4
                or end > length - JUNCTION_EXCLUSION_M - LANE_CHANGE_TRAJECTORY_M + 1e-4
                or end <= start):
            return False, "longitudinal_range_invalid_or_near_junction"
        if graph is not None:
            for lane_id, neighbor_key in ((source, "adjacent_left_lane" if side == "left" else "adjacent_right_lane"),
                                          (target, "adjacent_right_lane" if side == "left" else "adjacent_left_lane")):
                lane = graph["lanes"].get(lane_id)
                if lane is None or lane.get(neighbor_key) != (target if lane_id == source else source):
                    return False, "graph_adjacency_mismatch"
    return True, None


def validated_graph_map(graph: dict[str, Any], world_path: str | Path,
                        policy_path: str | Path | None = None) -> tuple[bool, str | None]:
    """Re-check the generated graph against current world and policy bytes."""
    metadata = graph.get("lane_change_map")
    if not isinstance(metadata, dict) or not metadata.get("valid"):
        return False, (metadata or {}).get("reason", "lane_change_map_missing")
    policy_path = Path(policy_path) if policy_path else policy_path_for_world(world_path)
    try:
        policy = json.loads(policy_path.read_text(encoding="utf-8"))
        world_hash = sha256_file(world_path)
        policy_hash = sha256_file(policy_path)
    except (OSError, ValueError, TypeError):
        return False, "world_or_policy_unavailable"
    if world_hash != metadata.get("source_world_sha256"):
        return False, "world_hash_mismatch"
    if policy_hash != metadata.get("policy_sha256"):
        return False, "policy_hash_mismatch"
    if graph.get("lane_boundaries") != policy.get("crossings"):
        # The generator fills the evidence hash before writing the graph.
        expected = json.loads(json.dumps(policy.get("crossings", [])))
        for record in expected:
            record["evidence"]["source_world_sha256"] = policy.get("source_world_sha256")
        if graph.get("lane_boundaries") != expected:
            return False, "graph_boundary_policy_mismatch"
    try:
        valid, reason = validate_policy(policy, graph=graph, world_path=world_path)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return False, "policy_schema_invalid"
    if not valid:
        return False, reason
    return True, None


def boundary_record(graph: dict[str, Any], from_lane_id: str,
                    to_lane_id: str, side: str) -> dict[str, Any] | None:
    """Return one exact directed crossing; ambiguity or absent data denies."""
    if not (isinstance(from_lane_id, str) and isinstance(to_lane_id, str) and side in ("left", "right")):
        return None
    matches = [record for record in graph.get("lane_boundaries", ())
               if isinstance(record, dict)
               and record.get("from_lane_id") == from_lane_id
               and record.get("to_lane_id") == to_lane_id
               and record.get("from_side") == side]
    if len(matches) != 1 or matches[0].get("crossing_permission") != "allowed":
        return None
    return matches[0]


def directed_permission_ranges(
    record: dict[str, Any], direction: str,
    *, trajectory_m: float = LANE_CHANGE_TRAJECTORY_M,
    source_reserve_m: float = LANE_CHANGE_SOURCE_RESERVE_M,
) -> tuple[tuple[float, float], tuple[float, float]] | None:
    """Resolve the stored start interval into a directed start and full sweep.

    Existing v2 map records store the source-station interval after reserving
    ``trajectory_m`` downstream for an F-direction 25 m lane change. Keep that
    serialized schema stable. The full marked-road interval is therefore the
    stored interval plus that downstream reserve. For B travel, road station
    decreases, so the source must leave a full trajectory and source reserve
    above the stored lower boundary. Return (candidate-start-range,
    full-crossing-range), or None for malformed inputs.
    """
    interval = record.get("longitudinal_range_m") if isinstance(record, dict) else None
    if (direction not in ("F", "B") or not isinstance(interval, (tuple, list))
            or len(interval) != 2):
        return None
    try:
        low, high = map(float, interval)
        trajectory = float(trajectory_m)
        source_reserve = float(source_reserve_m)
    except (TypeError, ValueError, OverflowError):
        return None
    if (not all(math.isfinite(v) for v in (low, high, trajectory, source_reserve))
            or low >= high or trajectory <= 0.0 or source_reserve < 0.0):
        return None
    start_low = low + source_reserve
    if direction == "B":
        start_low = max(start_low, low + trajectory + source_reserve)
    if start_low >= high:
        return None
    return (start_low, high), (low, high + trajectory)


def permission_record_key(record: dict[str, Any]) -> str:
    """Stable identity for the exact directed map record and permit interval."""
    canonical = json.dumps(record, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()

