"""Independent run verifier using recorded packets, geometry, and motion only.

This oracle deliberately does not import TargetLaneObservationBuilder,
LaneChangePlanner.denial_reason, or production route-gate code.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from itertools import pairwise
from pathlib import Path


def _read_json(path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        return None


def _read_jsonl(path):
    rows = []
    try:
        with path.open("r", encoding="utf-8") as stream:
            for line in stream:
                try:
                    value = json.loads(line)
                except ValueError:
                    continue
                if isinstance(value, dict):
                    rows.append(value)
    except OSError:
        pass
    return rows


def _polyline_projection(graph, lane_id, point):
    lanes = graph.get("lanes", {})
    lane = lanes.get(lane_id)
    if not isinstance(lane, dict):
        return None
    waypoints = graph.get("waypoints", {})
    coords = []
    for waypoint_id in lane.get("waypoint_ids", []):
        item = waypoints.get(waypoint_id)
        if isinstance(item, dict) and _finite(item.get("x")) and _finite(item.get("y")):
            coords.append((float(item["x"]), float(item["y"])))
    if len(coords) < 2:
        return None
    px, py = float(point[0]), float(point[1])
    best = None
    cumulative = 0.0
    for a, b in pairwise(coords):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length2 = dx * dx + dy * dy
        length = math.sqrt(length2)
        if length <= 1e-9:
            continue
        t = max(0.0, min(1.0, ((px - a[0]) * dx + (py - a[1]) * dy) / length2))
        qx, qy = a[0] + t * dx, a[1] + t * dy
        distance = math.hypot(px - qx, py - qy)
        along = cumulative + t * length
        if best is None or distance < best[0]:
            best = (distance, along)
        cumulative += length
    return best


def _finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


def _same_actor_ids(actual, expected):
    return (isinstance(actual, list) and isinstance(expected, list)
            and all(isinstance(item, str) for item in actual + expected)
            and sorted(actual) == sorted(expected))


def _continuous_fresh_packets(trace, *, minimum_duration_s=0.5):
    def valid_row(row):
        return (row.get("packet_source") == "webots_supervisor_world_truth"
                and row.get("coverage_valid") is True
                and _finite(row.get("packet_age_s"))
                and -0.02 <= float(row["packet_age_s"]) <= 0.15
                and isinstance(row.get("packet_sequence"), int)
                and not isinstance(row.get("packet_sequence"), bool)
                and isinstance(row.get("packet_session_id"), str)
                and _same_actor_ids(row.get("actor_ids"), row.get("expected_actor_ids"))
                and _finite(row.get("packet_timestamp_s"))
                and float(row["packet_timestamp_s"]) >= 0
                and _finite(row.get("simulation_time_s"))
                and float(row["simulation_time_s"]) >= 0)

    valid_count = sum(valid_row(row) for row in trace)
    best = []
    current = []
    previous = None
    for row in trace:
        if not valid_row(row):
            current = []
            previous = None
            continue
        stamp = row.get("packet_timestamp_s")
        delta = (float(stamp) - float(previous["packet_timestamp_s"])
                 if previous is not None else None)
        if (previous is None
                or (row["packet_session_id"] == previous["packet_session_id"]
                and row["packet_sequence"] == previous["packet_sequence"] + 1
                    and delta is not None and 0.0 < delta <= 0.15)):
            current.append(row)
        else:
            current = [row]
        if (current
                and float(stamp) - float(current[0].get("packet_timestamp_s", stamp))
                >= minimum_duration_s
                and len(current) > len(best)):
            best = list(current)
        previous = row
    return {"valid_rows": valid_count, "longest_fresh_sequence_rows": len(best),
            "span_s": (float(best[-1]["packet_timestamp_s"])
                       - float(best[0]["packet_timestamp_s"]) if best else 0.0),
            "sessions": sorted({row["packet_session_id"] for row in trace
                                if isinstance(row.get("packet_session_id"), str)})}


def _publisher_packet_oracle(packets, *, minimum_duration_s=0.25):
    """Verify an independent, continuous run of raw channel-42 publisher packets."""
    def valid_row(row):
        payload = row.get("payload")
        return (row.get("channel") == 42 and isinstance(payload, dict)
                and payload.get("source") == "webots_supervisor_world_truth"
                and payload.get("coverage_valid") is True
                and isinstance(payload.get("session_id"), str)
                and isinstance(payload.get("sequence"), int)
                and not isinstance(payload.get("sequence"), bool)
                and _finite(payload.get("timestamp_s"))
                and _same_actor_ids(payload.get("actor_ids"), payload.get("expected_actor_ids"))
                and float(payload.get("timestamp_s", -1)) >= 0
                and _finite(row.get("simulation_time_s"))
                and float(row["simulation_time_s"]) >= 0
                and abs(float(row["simulation_time_s"])
                        - float(payload["timestamp_s"])) <= 1e-6)

    valid_count = sum(valid_row(row) for row in packets)
    best, current, previous = [], [], None
    for row in packets:
        if not valid_row(row):
            current = []
            previous = None
            continue
        payload = row["payload"]
        delta = (float(payload["timestamp_s"]) - float(previous[1]["timestamp_s"])
                 if previous is not None else None)
        if (previous is None
                or (payload["session_id"] == previous[1]["session_id"]
                    and payload["sequence"] == previous[1]["sequence"] + 1
                    and delta is not None and 0.0 < delta <= 0.15)):
            current.append((row, payload))
        else:
            current = [(row, payload)]
        if (current and float(payload["timestamp_s"])
                - float(current[0][1]["timestamp_s"]) >= minimum_duration_s
                and len(current) > len(best)):
            best = list(current)
        previous = (row, payload)
    return {
        "valid_channel_42_coverage_packets": valid_count,
        "longest_contiguous_rows": len(best),
        "span_s": (float(best[-1][1]["timestamp_s"])
                   - float(best[0][1]["timestamp_s"]) if best else 0.0),
        "source_timestamps_s": ([best[0][1]["timestamp_s"], best[-1][1]["timestamp_s"]]
                                 if best else []),
        "sequence_range": ([best[0][1]["sequence"], best[-1][1]["sequence"]]
                           if best else []),
        "session_id": best[0][1]["session_id"] if best else None,
    }


def _receiver_publisher_correlation(trace, packets, *, minimum_duration_s=0.25):
    """Bind receiver observations to exact raw publisher identity and time."""
    index = {}
    for packet in packets:
        payload = packet.get("payload")
        if (packet.get("channel") == 42 and isinstance(payload, dict)
                and isinstance(payload.get("session_id"), str)
                and isinstance(payload.get("sequence"), int)
                and not isinstance(payload.get("sequence"), bool)):
            index.setdefault((payload["session_id"], payload["sequence"]), []).append(
                (packet, payload))
    matches = []
    failures = []
    not_applicable = []
    for trace_index, row in enumerate(trace):
        key = (row.get("packet_session_id"), row.get("packet_sequence"))
        has_packet_metadata = (isinstance(key[0], str) or isinstance(key[1], int)
                               or _finite(row.get("packet_timestamp_s")))
        claims_coverage = (row.get("packet_source") == "webots_supervisor_world_truth"
                           or row.get("coverage_valid") is True)
        if not has_packet_metadata and not claims_coverage:
            not_applicable.append({"trace_index": trace_index,
                                   "reason": "no packet observed or claimed for this planning cycle"})
            continue
        candidates = index.get(key, []) if isinstance(key[0], str) and isinstance(key[1], int) else []
        source_time = row.get("packet_timestamp_s")
        matched = [(packet, payload) for packet, payload in candidates
                   if _finite(source_time) and _finite(payload.get("timestamp_s"))
                   and abs(float(source_time) - float(payload["timestamp_s"])) <= 1e-6
                   and _finite(packet.get("simulation_time_s"))
                   and abs(float(packet["simulation_time_s"])
                           - float(payload["timestamp_s"])) <= 1e-6]
        if (len(matched) != 1 or row.get("packet_source") != "webots_supervisor_world_truth"
                or row.get("coverage_valid") is not True
                or not _finite(row.get("simulation_time_s"))
                or float(row["simulation_time_s"]) < 0
                or not _finite(source_time) or float(source_time) < 0
                or isinstance(row.get("packet_sequence"), bool)):
            failures.append({"trace_index": trace_index,
                             "reason": "no unique packet with matching session, sequence, and source time"})
            continue
        packet, payload = matched[0]
        age = float(row["simulation_time_s"]) - float(source_time)
        expected_ids = payload.get("expected_actor_ids")
        valid = (payload.get("source") == "webots_supervisor_world_truth"
                 and payload.get("coverage_valid") is True
                 and isinstance(expected_ids, list)
                 and _same_actor_ids(payload.get("actor_ids"), expected_ids)
                 and _same_actor_ids(row.get("expected_actor_ids"), expected_ids)
                 and _same_actor_ids(row.get("actor_ids"), expected_ids)
                 and _finite(row.get("packet_age_s"))
                 and -0.02 <= age <= 0.15
                 and abs(float(row["packet_age_s"]) - age) <= 0.02)
        if not valid:
            failures.append({"trace_index": trace_index,
                             "reason": "packet coverage, actor set, or freshness differs",
                             "age_s": age})
            continue
        matches.append({"trace_index": trace_index, "session_id": key[0],
                        "sequence": key[1], "source_timestamp_s": float(source_time),
                        "receiver_simulation_time_s": float(row["simulation_time_s"]),
                        "age_s": age})
    best, current = [], []
    for match in matches:
        if (current and (match["trace_index"] != current[-1]["trace_index"] + 1
                         or match["session_id"] != current[-1]["session_id"]
                         or match["sequence"] != current[-1]["sequence"] + 1
                         or not 0 < match["source_timestamp_s"] - current[-1]["source_timestamp_s"] <= 0.15)):
            if current[-1]["source_timestamp_s"] - current[0]["source_timestamp_s"] >= minimum_duration_s:
                best = current if len(current) > len(best) else best
            current = []
        current.append(match)
    if (current and current[-1]["source_timestamp_s"] - current[0]["source_timestamp_s"] >= minimum_duration_s
            and len(current) > len(best)):
        best = current
    ages = [item["age_s"] for item in best]
    return {"correlated_observation_rows": len(matches),
            "longest_contiguous_correlated_rows": len(best),
            "span_s": (best[-1]["source_timestamp_s"] - best[0]["source_timestamp_s"]
                       if best else 0.0),
            "session_id": best[0]["session_id"] if best else None,
            "sequence_range": [best[0]["sequence"], best[-1]["sequence"]] if best else [],
            "source_timestamp_range_s": ([best[0]["source_timestamp_s"], best[-1]["source_timestamp_s"]]
                                          if best else []),
            "age_min_s": min(ages) if ages else None,
            "age_max_s": max(ages) if ages else None,
            "correlation_failures": failures[-50:],
            "correlation_not_applicable_count": len(not_applicable),
            "correlation_not_applicable_samples": not_applicable[:50],
            "status": "PASS" if best else "FAIL"}


def _traffic_oracle(trace, packets, graph, lane_change, tolerances,
                    expected_actor_id=None, expected_actor_ids=None):
    target_lane = lane_change["to_lane_id"]
    from_waypoint = graph["waypoints"][lane_change["from_waypoint_id"]]
    theta = float(from_waypoint["heading_rad"])
    tangent = (math.cos(theta), math.sin(theta))
    packet_index = {}
    for packet_row in packets:
        payload = packet_row.get("payload")
        if (packet_row.get("channel") != 42 or not isinstance(payload, dict)
                or not isinstance(payload.get("session_id"), str)
                or not isinstance(payload.get("sequence"), int)
                or isinstance(payload.get("sequence"), bool)):
            continue
        key = (payload["session_id"], payload["sequence"])
        packet_index.setdefault(key, []).append((packet_row, payload))

    rows = []
    correlation_failures = []
    for trace_index, row in enumerate(trace):
        simulation_time = row.get("simulation_time_s")
        session_id = row.get("packet_session_id")
        sequence = row.get("packet_sequence")
        source_time = row.get("packet_timestamp_s")
        if (not _finite(simulation_time) or not isinstance(session_id, str)
                or not isinstance(sequence, int) or isinstance(sequence, bool)
                or not _finite(source_time)
                or row.get("packet_source") != "webots_supervisor_world_truth"):
            correlation_failures.append({"trace_index": trace_index,
                                         "reason": "trace row has no valid packet identity"})
            continue
        candidates = packet_index.get((session_id, sequence), [])
        matched = [(packet_row, payload) for packet_row, payload in candidates
                   if _finite(payload.get("timestamp_s"))
                   and abs(float(payload["timestamp_s"]) - float(source_time)) <= 1e-6
                   and _finite(packet_row.get("simulation_time_s"))
                   and abs(float(packet_row["simulation_time_s"])
                           - float(payload["timestamp_s"])) <= 1e-6]
        age = float(simulation_time) - float(source_time)
        packet_age = row.get("packet_age_s")
        if (len(matched) != 1 or age < -0.02 or age > 0.15
                or not _finite(packet_age) or abs(float(packet_age) - age) > 0.02):
            correlation_failures.append({"trace_index": trace_index,
                                         "reason": "source packet is missing, ambiguous, stale, or on another time base",
                                         "session_id": session_id, "sequence": sequence,
                                         "source_timestamp_s": source_time,
                                         "candidate_count": len(matched), "age_s": age})
            continue
        packet_row, payload = matched[0]
        raw_actors = payload.get("actors")
        expected_ids = payload.get("expected_actor_ids")
        listed_ids = payload.get("actor_ids")
        if (payload.get("source") != "webots_supervisor_world_truth"
                or payload.get("coverage_valid") is not True
                or not isinstance(raw_actors, list)
                or not _same_actor_ids(listed_ids, expected_ids)
                or not _same_actor_ids(row.get("actor_ids"), expected_ids)
                or not _same_actor_ids(row.get("expected_actor_ids"), expected_ids)):
            correlation_failures.append({"trace_index": trace_index,
                                         "reason": "raw packet coverage or actor set disagrees with trace"})
            continue
        raw_actor_by_id = {actor.get("def"): actor for actor in raw_actors
                           if isinstance(actor, dict) and isinstance(actor.get("def"), str)}
        if len(raw_actor_by_id) != len(expected_ids) or sorted(raw_actor_by_id) != sorted(expected_ids):
            correlation_failures.append({"trace_index": trace_index,
                                         "reason": "raw packet actor payload is not a unique complete set"})
            continue
        ego = row.get("ego_position_xy_m")
        if not isinstance(ego, (list, tuple)) or len(ego) < 2:
            continue
        ego_projection = _polyline_projection(graph, target_lane, ego)
        if ego_projection is None:
            continue
        for role in ("front", "rear"):
            actor_diagnostic = row.get(role + "_actor")
            if not isinstance(actor_diagnostic, dict):
                continue
            actor_id = actor_diagnostic.get("id")
            actor = raw_actor_by_id.get(actor_id)
            actor_position = ([actor.get("x_m"), actor.get("y_m")]
                              if isinstance(actor, dict) else None)
            velocity = ([actor.get("vx_mps"), actor.get("vy_mps")]
                        if isinstance(actor, dict) else None)
            trace_position = actor_diagnostic.get("position_xy_m")
            trace_velocity = actor_diagnostic.get("world_velocity_xy_mps")
            if (not isinstance(actor_position, (list, tuple)) or len(actor_position) < 2
                    or not isinstance(velocity, (list, tuple)) or len(velocity) < 2
                    or not isinstance(trace_position, (list, tuple)) or len(trace_position) < 2
                    or not isinstance(trace_velocity, (list, tuple)) or len(trace_velocity) < 2
                    or not all(_finite(value) for value in (*actor_position, *velocity,
                                                              *trace_position, *trace_velocity))
                    or max(abs(float(trace_position[i]) - float(actor_position[i]))
                           for i in range(2)) > 1e-4
                    or max(abs(float(trace_velocity[i]) - float(velocity[i]))
                           for i in range(2)) > 1e-4
                    or not _finite(row.get("ego_speed_mps"))):
                correlation_failures.append({"trace_index": trace_index,
                                             "reason": "trace actor does not match source packet",
                                             "actor_id": actor_id, "role": role})
                continue
            actor_projection = _polyline_projection(graph, target_lane, actor_position)
            if actor_projection is None:
                continue
            actor_lane_distance, actor_station = actor_projection
            ego_lane_distance, ego_station = ego_projection
            if actor_lane_distance > 2.2 or ego_lane_distance > 4.5:
                continue
            signed = actor_station - ego_station
            if role == "rear" and signed >= 0:
                continue
            if role == "front" and signed <= 0:
                continue
            gap = abs(signed)
            actor_speed = float(velocity[0]) * tangent[0] + float(velocity[1]) * tangent[1]
            ego_speed = float(row["ego_speed_mps"])
            closing = max(0.0, actor_speed - ego_speed) if role == "rear" else max(0.0, ego_speed - actor_speed)
            ttc = gap / closing if closing > 1e-9 else None
            rows.append({
                "simulation_time_s": float(simulation_time),
                "trace_index": trace_index,
                "role": role,
                "actor_id": actor_id,
                "gap_m": gap,
                "closing_speed_mps": closing,
                "ttc_s": ttc,
                "trace_gap_m": row.get(role + "_gap_m"),
                "trace_closing_speed_mps": row.get(role + "_closing_speed_mps"),
                "trace_ttc_s": row.get(role + "_ttc_s"),
                "ego_speed_mps": ego_speed,
                "actor_speed_along_lane_mps": actor_speed,
                "packet_session_id": session_id,
                "packet_sequence": sequence,
                "packet_timestamp_s": float(source_time),
                "packet_age_s": age,
            })
    matches = []
    for row in rows:
        if (row["role"] == "rear" and row["gap_m"] > 15.0
                and row["closing_speed_mps"] > 0
                and row["ttc_s"] is not None and row["ttc_s"] < 3.0
                and row["trace_gap_m"] is not None
                and abs(float(row["trace_gap_m"]) - row["gap_m"]) <= float(tolerances["gap_m"])
                and row["trace_closing_speed_mps"] is not None
                and abs(float(row["trace_closing_speed_mps"]) - row["closing_speed_mps"])
                <= float(tolerances["closing_speed_mps"])
                and row["trace_ttc_s"] is not None
                and abs(float(row["trace_ttc_s"]) - row["ttc_s"])
                <= float(tolerances["ttc_s"])
                and _speed_in_expected_window(row["ego_speed_mps"], tolerances)):
            matches.append(row)
    packet_membership = []
    for packet_row in packets:
        payload = packet_row.get("payload", {})
        if packet_row.get("channel") != 42 or not isinstance(payload, dict):
            continue
        members = []
        for actor in payload.get("actors", []):
            if (not isinstance(actor, dict) or not _finite(actor.get("x_m"))
                    or not _finite(actor.get("y_m"))):
                continue
            projected = _polyline_projection(graph, target_lane, (actor["x_m"], actor["y_m"]))
            if projected is not None and projected[0] <= 2.2:
                members.append(actor.get("def"))
        packet_membership.append({
            "simulation_time_s": packet_row.get("simulation_time_s"),
            "target_lane_actor_ids": sorted(x for x in members if isinstance(x, str)),
        })
    ids = (list(expected_actor_ids) if isinstance(expected_actor_ids, (list, tuple))
           else ([expected_actor_id] if isinstance(expected_actor_id, str) else []))
    expected_actor_rows = [row for row in rows if row.get("actor_id") in ids]
    front_gap_matches = [row for row in expected_actor_rows
                         if row["role"] == "front" and row["gap_m"] < 15.0
                         and row["trace_gap_m"] is not None
                         and abs(float(row["trace_gap_m"]) - row["gap_m"])
                         <= float(tolerances["gap_m"])]
    rear_gap_matches = [row for row in expected_actor_rows
                        if row["role"] == "rear" and row["gap_m"] < 15.0
                        and row["trace_gap_m"] is not None
                        and abs(float(row["trace_gap_m"]) - row["gap_m"])
                        <= float(tolerances["gap_m"])]
    equal_speed_safe = [row for row in expected_actor_rows if row["gap_m"] > 15.0
                        and (row["closing_speed_mps"] <= 1e-9
                             or row["ttc_s"] is not None and row["ttc_s"] >= 3.0)
                        and row["trace_gap_m"] is not None
                        and abs(float(row["trace_gap_m"]) - row["gap_m"])
                        <= float(tolerances["gap_m"])
                        and row["trace_closing_speed_mps"] is not None
                        and abs(float(row["trace_closing_speed_mps"])
                                - row["closing_speed_mps"])
                        <= float(tolerances["closing_speed_mps"])
                        and ((row["ttc_s"] is None and row["trace_ttc_s"] is None)
                             or (row["ttc_s"] is not None and row["trace_ttc_s"] is not None
                                 and abs(float(row["trace_ttc_s"]) - row["ttc_s"])
                                 <= float(tolerances["ttc_s"])))]
    adjacent_excluded = bool(ids and packet_membership
                             and all(not set(ids).intersection(row["target_lane_actor_ids"])
                                     for row in packet_membership))
    observed_roles = {role: sorted({row["actor_id"] for row in expected_actor_rows
                                    if row["role"] == role})
                      for role in ("front", "rear")}
    return {"sample_count": len(rows), "samples": rows[-100:],
            "packet_correlation_failures": correlation_failures[-100:],
            "packet_correlated_trace_row_count": len({row["trace_index"] for row in rows}),
            "rear_gap_gt_15_and_ttc_lt_3_matches": matches[-20:],
            "all_rear_gap_gt_15_and_ttc_lt_3_matches": matches,
            "expected_actor_id": expected_actor_id,
            "expected_actor_ids": ids,
            "expected_actor_samples": expected_actor_rows,
            "expected_actor_front_gap_below_15_matches": front_gap_matches,
            "expected_actor_rear_gap_below_15_matches": rear_gap_matches,
            "expected_actor_far_no_ttc_matches": equal_speed_safe[-20:],
            "expected_actor_roles_observed": observed_roles,
            "expected_front_and_rear_ids_observed": bool(
                ids and set(ids).issubset(set(observed_roles["front"])
                                          | set(observed_roles["rear"]))
                and observed_roles["front"] and observed_roles["rear"]
            ),
            "packet_target_lane_membership_sample_count": len(packet_membership),
            "packet_target_lane_actor_ids_tail": packet_membership[-10:],
            "expected_adjacent_actor_excluded_from_target_lane": adjacent_excluded}


def _speed_in_expected_window(speed, tolerances):
    window = tolerances.get("expected_ego_speed_window_mps")
    return (not isinstance(window, (list, tuple)) or len(window) != 2
            or float(window[0]) <= float(speed) <= float(window[1]))


def _actor_motion_oracle(motion, config, packets):
    actor_cfg = next((item for item in config.get("actors", [])
                      if item.get("control_mode") == "physics_solid_constant_velocity"), None)
    if actor_cfg is None:
        return {"applicable": False, "status": "NOT_APPLICABLE"}
    packet_index = {}
    for packet in packets:
        payload = packet.get("payload")
        if (packet.get("channel") != 42 or not isinstance(payload, dict)
                or payload.get("source") != "webots_supervisor_world_truth"
                or payload.get("coverage_valid") is not True
                or not _finite(payload.get("timestamp_s"))
                or not isinstance(payload.get("actors"), list)):
            continue
        key = float(payload["timestamp_s"])
        packet_index.setdefault(key, []).append((packet, payload))
    target = float(actor_cfg["velocity"]["speed_mps"])
    stable_window = float(config["tolerances"]["stable_window_s"])
    max_gap = float(config["tolerances"].get("stable_sample_gap_s", 0.12))
    speed_tolerance = float(config["tolerances"]["speed_mps"])
    derivative_tolerance = float(config["tolerances"]["actor_velocity_derivative_mps"])
    rows = [row for row in motion if row.get("def") == actor_cfg["def"]]
    correlated_count = 0
    correlation_failures = []
    best = []
    current = []
    previous_time = None
    for row in rows:
        stamp = row.get("simulation_time_s")
        sample_valid = _finite(stamp) and float(stamp) >= 0
        packet_matches = []
        if sample_valid:
            for packet, payload in packet_index.get(float(stamp), []):
                if (abs(float(packet.get("simulation_time_s", math.inf)) - float(stamp)) <= 1e-6
                        and sum(1 for actor in payload["actors"]
                                if isinstance(actor, dict) and actor.get("def") == actor_cfg["def"]) == 1):
                    packet_matches.append((packet, payload))
        raw_actor = None
        if len(packet_matches) == 1:
            raw_actor = next(actor for actor in packet_matches[0][1]["actors"]
                             if actor.get("def") == actor_cfg["def"])
            position = row.get("position_xy_m")
            velocity = row.get("supervisor_velocity_xy_mps")
            raw_position = [raw_actor.get("x_m"), raw_actor.get("y_m")]
            raw_velocity = [raw_actor.get("vx_mps"), raw_actor.get("vy_mps")]
            sample_valid = (isinstance(position, (list, tuple)) and len(position) >= 2
                            and isinstance(velocity, (list, tuple)) and len(velocity) >= 2
                            and all(_finite(value) for value in (*position[:2], *velocity[:2]))
                            and all(_finite(value) for value in (*raw_position, *raw_velocity))
                            and max(abs(float(position[i]) - float(raw_position[i]))
                                    for i in range(2)) <= 1e-4
                            and max(abs(float(velocity[i]) - float(raw_velocity[i]))
                                    for i in range(2)) <= 1e-4)
        else:
            sample_valid = False
        if not sample_valid:
            correlation_failures.append({"simulation_time_s": stamp,
                                         "reason": "actor motion row has no unique time-aligned packet actor"})
        else:
            correlated_count += 1
        speed = row.get("velocity_along_lane_mps")
        derivative = row.get("position_derivative_along_lane_mps")
        sample_valid = (sample_valid and _finite(speed) and _finite(derivative)
                        and abs(float(speed) - float(derivative)) <= derivative_tolerance
                        and abs(float(speed) - target) <= speed_tolerance)
        if sample_valid:
            stamp = float(stamp)
            if previous_time is not None and (stamp <= previous_time or stamp - previous_time > max_gap):
                current = []
            current.append(row)
            span = current[-1]["simulation_time_s"] - current[0]["simulation_time_s"]
            if span >= stable_window and (
                    not best
                    or span > best[-1]["simulation_time_s"] - best[0]["simulation_time_s"]):
                best = list(current)
            previous_time = stamp
        else:
            current = []
            previous_time = float(stamp) if _finite(stamp) else None
    best_errors = [abs(float(row["velocity_along_lane_mps"])
                       - float(row["position_derivative_along_lane_mps"])) for row in best]
    best_speeds = [float(row["velocity_along_lane_mps"]) for row in best]
    full_samples = max((float(items[-1]["simulation_time_s"] - items[0]["simulation_time_s"])
                        for items in ([best] if best else [])), default=0.0)
    return {
        "applicable": True,
        "status": "PASS" if len(best) >= 3 and full_samples >= stable_window else "FAIL",
        "sample_count": len(rows),
        "packet_correlated_sample_count": correlated_count,
        "packet_correlation_failures": correlation_failures[-50:],
        "stable_window_sample_count": len(best),
        "stable_window_s": full_samples,
        "target_speed_mps": target,
        "mean_measured_speed_mps": sum(best_speeds) / len(best_speeds) if best_speeds else None,
        "mean_abs_getvelocity_vs_derivative_error_mps": sum(best_errors) / len(best_errors) if best_errors else None,
        "max_abs_getvelocity_vs_derivative_error_mps": max(best_errors) if best_errors else None,
    }


def _reports_completion(row, required_key, route_epoch) -> bool:
    """True when this row carries the completion of the required edge.

    The bridge hands the completion to the navigation advisor one cycle after
    the planner reports it (completion_feedback). The planner's own record on
    the completion cycle (completed_lane_change_identity) is the same evidence,
    so an oracle must accept either; requiring only the deferred copy made the
    oracle depend on an unrelated trace field surviving one extra cycle.
    """
    feedback = row.get("completion_feedback")
    if (isinstance(feedback, dict)
            and feedback.get("edge_key") == required_key
            and feedback.get("route_epoch") == route_epoch):
        return True
    reported = row.get("completed_lane_change_identity")
    return (isinstance(reported, (list, tuple)) and len(reported) == 2
            and reported[0] == route_epoch and reported[1] == required_key)


def _lane_completion_oracle(trace, graph, config):
    lc = config["lane_change"]
    required_key = None
    route = _read_json(Path(config["_run_dir"]) / "navigation" / "current_route.json")
    required_edge = None
    if isinstance(route, dict):
        required_edge = next((edge for edge in route.get("edges", [])
                              if edge.get("from") == lc["from_waypoint_id"]
                              and edge.get("to") == lc["to_waypoint_id"]
                              and edge.get("type") == "change_" + lc["side"]), None)
        if required_edge:
            required_key = required_edge.get("edge_key")
    route_epoch = route.get("route_epoch") if isinstance(route, dict) else None
    # Only an acceptance precedes a completion; a "completed" row cannot stand
    # in for it.
    accepted_rows = [(index, row) for index, row in enumerate(trace)
                     if row.get("edge_key") == required_key
                     and row.get("route_epoch") == route_epoch
                     and row.get("final_gate_reason") == "planner_accepted_exact_edge"
                     and row.get("final_gate_result") == "accepted"]
    feedback_rows = [(index, row) for index, row in enumerate(trace)
                     if _reports_completion(row, required_key, route_epoch)
                     and row.get("edge_key") in (None, required_key)
                     and row.get("route_epoch") == route_epoch
                     and _finite(row.get("simulation_time_s"))
                     and float(row.get("simulation_time_s")) >= 0]
    feedback_time = (float(feedback_rows[0][1]["simulation_time_s"])
                     if feedback_rows else math.inf)
    feedback_index = feedback_rows[0][0] if feedback_rows else len(trace)
    acceptance_precedes_feedback = bool(
        feedback_rows and any(
            index <= feedback_index and _finite(row.get("simulation_time_s"))
            and 0 <= float(row["simulation_time_s"]) <= feedback_time
            for index, row in accepted_rows
        )
    )
    tolerance = float(config["tolerances"]["lane_center_error_m"])
    stable_window_s = float(config["tolerances"]["stable_window_s"])
    max_sample_gap_s = float(config["tolerances"].get("stable_sample_gap_s", 0.12))
    stable_window = []
    best_stable_window = []
    previous_time = None
    post_feedback_rows = trace[feedback_index:] if feedback_rows else []
    for row in post_feedback_rows:
        stamp = row.get("simulation_time_s")
        if not _finite(stamp) or float(stamp) < 0:
            stable_window = []
            previous_time = None
            continue
        stamp = float(stamp)
        time_valid = previous_time is None or stamp > previous_time
        if not time_valid:
            stable_window = []
            previous_time = stamp
            continue
        if previous_time is not None and stamp - previous_time > max_sample_gap_s:
            stable_window = []
        previous_time = stamp
        position = row.get("ego_position_xy_m")
        projection = (_polyline_projection(graph, lc["to_lane_id"], position)
                      if isinstance(position, (list, tuple)) and len(position) >= 2 else None)
        valid = (row.get("edge_key") in (None, required_key)
                 and row.get("route_epoch") == route_epoch
                 and row.get("planner_state") == "IDLE"
                 and projection is not None and projection[0] <= tolerance)
        if not valid:
            stable_window = []
            continue
        stable_window.append((stamp, projection[0]))
        if stable_window:
            current_span = stable_window[-1][0] - stable_window[0][0]
            best_span = (best_stable_window[-1][0] - best_stable_window[0][0]
                         if best_stable_window else -1.0)
            if current_span >= best_span:
                best_stable_window = list(stable_window)
    stable_span = (best_stable_window[-1][0] - best_stable_window[0][0]
                   if best_stable_window else 0.0)
    return {
        "route_contains_exact_edge": required_edge is not None,
        "route_epoch": route_epoch,
        "edge_key": required_key,
        "exact_edge_acceptance_rows": len(accepted_rows),
        "acceptance_precedes_completion_feedback": acceptance_precedes_feedback,
        "identity_completion_feedback_rows": len(feedback_rows),
        "identity_completion_feedback_time_s": None if not feedback_rows else feedback_time,
        "post_feedback_trace_rows": len(post_feedback_rows),
        "stable_target_lane_samples": len(best_stable_window),
        "stable_target_lane_span_s": stable_span,
        "stable_target_lane_window_times_s": ([best_stable_window[0][0], best_stable_window[-1][0]]
                                                if best_stable_window else []),
        "max_stable_lateral_error_m": max((item[1] for item in best_stable_window), default=None),
        "stable_sample_gap_limit_s": max_sample_gap_s,
        "stable_window_model": "continuous original trace order; exact edge/epoch, IDLE, lateral bound, increasing nonnegative time, bounded sample gap",
        "complete": bool(required_edge and accepted_rows and feedback_rows
                          and acceptance_precedes_feedback
                          and stable_span >= stable_window_s),
    }


def _rejection_gate_oracle(trace, traffic, config):
    """Bind the expected deny to a continuous, independently measured hazard window."""
    expected = config.get("expected", {})
    branch = expected.get("gate_branch")
    route = _read_json(Path(config["_run_dir"]) / "navigation" / "current_route.json")
    lane_change = config.get("lane_change", {})
    required_edge = None
    if isinstance(route, dict):
        required_edge = next((edge for edge in route.get("edges", [])
                              if edge.get("from") == lane_change.get("from_waypoint_id")
                              and edge.get("to") == lane_change.get("to_waypoint_id")
                              and edge.get("type") == "change_" + str(lane_change.get("side"))), None)
    required_key = required_edge.get("edge_key") if required_edge else None
    route_epoch = route.get("route_epoch") if isinstance(route, dict) else None
    expected_ids = expected.get("expected_actor_ids")
    if not isinstance(expected_ids, (list, tuple)):
        expected_ids = ([expected["expected_actor_id"]]
                        if isinstance(expected.get("expected_actor_id"), str) else [])
    if branch == "rear_ttc_below_3s":
        measured = traffic.get("all_rear_gap_gt_15_and_ttc_lt_3_matches", [])
    elif branch == "front_gap_below_minimum":
        measured = traffic.get("expected_actor_front_gap_below_15_matches", [])
    elif branch == "rear_gap_below_minimum":
        measured = traffic.get("expected_actor_rear_gap_below_15_matches", [])
    else:
        measured = []
    measured = [item for item in measured if item.get("actor_id") in expected_ids]
    by_index = {}
    for item in measured:
        index = item.get("trace_index")
        if isinstance(index, int) and not isinstance(index, bool):
            by_index.setdefault(index, []).append(item)

    max_gap_s = float(config.get("tolerances", {}).get("stable_sample_gap_s", 0.12))
    required_duration_s = float(config.get("stop_condition", {}).get("duration_s", 0.75))
    windows = []
    current = []
    previous_time = None
    previous_index = None
    unsafe_authorizations = []
    identity_errors = []
    for index in sorted(by_index):
        row = trace[index]
        stamp = row.get("simulation_time_s")
        if not _finite(stamp):
            current = []
            previous_time = None
            previous_index = None
            continue
        stamp = float(stamp)
        if (previous_time is not None
                and (stamp <= previous_time or stamp - previous_time > max_gap_s
                     or index != previous_index + 1)):
            if current:
                windows.append(current)
            current = []
        if (row.get("edge_key") != required_key or row.get("route_epoch") != route_epoch):
            identity_errors.append({"trace_index": index, "edge_key": row.get("edge_key"),
                                    "route_epoch": row.get("route_epoch")})
            if current:
                windows.append(current)
            current = []
            previous_time = stamp
            previous_index = index
            continue
        item = {"trace_index": index, "simulation_time_s": stamp,
                "actor_id": by_index[index][0].get("actor_id"),
                "final_gate_reason": row.get("final_gate_reason"),
                "final_gate_result": row.get("final_gate_result"),
                "builder_denial_reason": row.get("builder_denial_reason")}
        # "completed" is completion evidence, not an authorization: it must not
        # be reported as an unsafe authorization.
        if (row.get("final_gate_result") in ("accepted", "maintained")
                or row.get("final_gate_reason") == "planner_accepted_exact_edge"):
            unsafe_authorizations.append(item)
        current.append(item)
        previous_time = stamp
        previous_index = index
    if current:
        windows.append(current)

    best = max(windows, key=lambda items: items[-1]["simulation_time_s"]
               - items[0]["simulation_time_s"], default=[])
    span = (best[-1]["simulation_time_s"] - best[0]["simulation_time_s"]
            if best else 0.0)
    # A "completed" row in the window is not a denial, so it still breaks
    # all_rows_denied (fail-closed): a dangerous change that completed must
    # never pass as "the gate denied every cycle".
    denied_rows = [item for item in best
                   if item.get("final_gate_reason") == branch
                   and item.get("final_gate_result") == "denied"]
    all_rows_denied = bool(best) and len(denied_rows) == len(best)
    status = ("PASS" if required_edge and measured and best
              and span >= required_duration_s and all_rows_denied
              and not unsafe_authorizations else "FAIL")
    return {
        "status": status,
        "expected_branch": branch,
        "required_edge_key": required_key,
        "route_epoch": route_epoch,
        "expected_actor_ids": list(expected_ids),
        "independent_danger_measurement_rows": len(measured),
        "continuous_danger_window_sample_count": len(best),
        "continuous_danger_window_times_s": ([best[0]["simulation_time_s"],
                                               best[-1]["simulation_time_s"]] if best else []),
        "continuous_danger_window_span_s": span,
        "required_denied_duration_s": required_duration_s,
        "stable_sample_gap_limit_s": max_gap_s,
        "final_gate_denied_rows_in_window": len(denied_rows),
        "all_window_gates_are_expected_denials": all_rows_denied,
        "unsafe_accepted_or_maintained_rows": unsafe_authorizations,
        "route_identity_errors": identity_errors,
        "evidence": best,
    }


def _fault_oracle(events, trace, packets, config):
    results = []
    for fault in config.get("faults", []):
        started = [row for row in events if row.get("event") == "fault_started"
                   and row.get("fault_id") == fault["id"]]
        recovered = [row for row in events if row.get("event") == "fault_recovered"
                     and row.get("fault_id") == fault["id"]]
        observed = []
        if started:
            at = float(started[0].get("simulation_time_s", 0.0))
            until = float(recovered[0].get("simulation_time_s", at + fault["duration_s"])) if recovered else at + fault["duration_s"]
            observed = [row for row in trace if at <= float(row.get("simulation_time_s", -1)) <= until]
        expected_branch = config.get("expected", {}).get("gate_branch")
        exact_branch = any(
            row.get("final_gate_reason") == expected_branch
            or row.get("builder_denial_reason") == expected_branch
            or row.get("packet_rejection_reason") == expected_branch
            for row in observed
        )
        if fault["fault"] in ("pause_publisher", "change_emitter_channel"):
            branch = (exact_branch and any(row.get("emergency_stop") is True
                                           and row.get("brake", 0) > 0
                                           and abs(float(row.get("throttle", 0))) < 1e-6
                                           for row in observed))
        elif fault["fault"] in ("remove_registered_actor", "insert_unregistered_vehicle"):
            branch = exact_branch and any(row.get("coverage_valid") is not True for row in observed)
        else:
            branch = exact_branch
        world_paths = [row.get("frozen_world_path_m") for row in observed
                       if row.get("planner_state") == "EXECUTING"]
        path_hashes = sorted({hashlib.sha256(json.dumps(path, separators=(",", ":"), sort_keys=True)
                                                  .encode("utf-8")).hexdigest() for path in world_paths
                               if isinstance(path, list) and path})
        speeds = [float(row["ego_speed_mps"]) for row in observed
                  if _finite(row.get("ego_speed_mps"))]
        recovered_at = (float(recovered[0].get("simulation_time_s", 0.0))
                        if recovered else math.inf)
        fresh_after = [row for row in trace
                       if float(row.get("simulation_time_s", -1)) > recovered_at
                       and row.get("coverage_valid") is True
                       and _finite(row.get("packet_age_s"))
                       and 0 <= float(row["packet_age_s"]) <= 0.15
                       and isinstance(row.get("packet_sequence"), int)
                       and isinstance(row.get("packet_session_id"), str)
                       and sorted(row.get("actor_ids", []))
                       == sorted(row.get("expected_actor_ids", []))]
        actual_sent = [row for row in packets if started
                       and float(row.get("simulation_time_s", -1))
                       >= float(started[0].get("simulation_time_s", 0.0))
                       and float(row.get("simulation_time_s", -1)) <= until]
        requires_active_path = fault.get("start_condition", {}).get("type") == "planner_state"
        pre_fault_identity = next((row.get("active_lane_change_identity")
                                   for row in observed
                                   if row.get("planner_state") == "EXECUTING"), None)
        pre_fault_path_hashes = {
            hashlib.sha256(json.dumps(row.get("frozen_world_path_m"),
                                      separators=(",", ":"), sort_keys=True)
                           .encode("utf-8")).hexdigest()
            for row in observed if row.get("planner_state") == "EXECUTING"
            and isinstance(row.get("frozen_world_path_m"), list)
            and row.get("frozen_world_path_m")
        }
        resumed = (not requires_active_path or any(
            row.get("planner_state") == "EXECUTING"
            and row.get("active_lane_change_identity") == pre_fault_identity
            and hashlib.sha256(json.dumps(row.get("frozen_world_path_m"),
                                          separators=(",", ":"), sort_keys=True)
                               .encode("utf-8")).hexdigest() in pre_fault_path_hashes
            for row in trace if float(row.get("simulation_time_s", -1)) > recovered_at))
        results.append({
            "fault_id": fault["id"],
            "injection_layer": fault["layer"],
            "fault": fault["fault"],
            "started": bool(started),
            "recovered": bool(recovered),
            "expected_gate_branch_observed": branch,
            "during_fault_trace_rows": len(observed),
            "measured_speed_mps_during_fault": speeds,
            "measured_speed_range_mps": [min(speeds), max(speeds)] if speeds else None,
            "active_path_sha256_values": path_hashes,
            "path_preserved_during_fault": (
                bool(world_paths and len(path_hashes) == 1) if requires_active_path else True
            ),
            "same_execution_resumed_after_recovery": resumed,
            "packets_logged_during_fault": len(actual_sent),
            "fresh_complete_packets_after_recovery": len(fresh_after),
        })
    return results


def verify(run_dir: Path) -> dict:
    manifest = _read_json(run_dir / "scenario_manifest.json") or {}
    config = _read_json(run_dir / "scenario.json") or {}
    process = _read_json(run_dir / "process.json") or {}
    if not manifest or not config:
        return {"issue": 22, "status": "BLOCKED", "runtime_status": "NOT_RUN",
                "reason": "scenario manifest or copied configuration is missing",
                "evidence": str(run_dir)}
    config["_run_dir"] = str(run_dir)
    trace = _read_jsonl(run_dir / "ego_trace.jsonl")
    packets = _read_jsonl(run_dir / "publisher_packets.jsonl")
    motion = _read_jsonl(run_dir / "actor_motion.jsonl")
    events = _read_jsonl(run_dir / "supervisor_runtime.jsonl")
    startup = _read_jsonl(run_dir / "controller_startup" / "group2_demo_startup.jsonl")
    supervisor_startup = _read_jsonl(run_dir / "controller_startup" / "lane_change_truth_startup.jsonl")
    preflight = _read_json(run_dir / "preflight.json") or {}
    stdout = (run_dir / "webots_stdout.log").read_text(encoding="utf-8", errors="replace") if (run_dir / "webots_stdout.log").exists() else ""
    stderr = (run_dir / "webots_stderr.log").read_text(encoding="utf-8", errors="replace") if (run_dir / "webots_stderr.log").exists() else ""
    runtime_started = ("[lane-change-scenario] configured" in stdout
                       or (any(row.get("controller") == "lane_change_truth"
                               and row.get("stage") == "after_supervisor_init" for row in supervisor_startup)
                           and any(row.get("event") == "scenario_started" for row in events)))
    camera_rows = [row for row in startup if row.get("stage") == "first_camera_frame"]
    camera_frame = camera_rows[0] if camera_rows else None
    perception_rows = [row for row in startup
                       if row.get("stage") == "production_perception_initialized"]
    production_perception = perception_rows[0] if perception_rows else None
    production_perception_initialized = bool(
        production_perception
        and production_perception.get("object_model_loaded") is True
        and production_perception.get("traffic_sign_model_loaded") is True
        and production_perception.get("lane_backend")
        and (production_perception.get("lane_backend") == "classical"
             or production_perception.get("lane_model_loaded") is True)
        and production_perception.get("object_tracker_class")
    )
    camera_frame_received = bool(
        camera_frame
        and isinstance(camera_frame.get("shape"), list)
        and len(camera_frame["shape"]) >= 2
        and all(isinstance(value, int) and value > 0 for value in camera_frame["shape"][:2])
        and isinstance(camera_frame.get("byte_count"), int)
        and camera_frame["byte_count"] > 0
    )
    graph_path = Path(config.get("scene", {}).get("waypoint_graph", ""))
    if not graph_path.is_absolute():
        graph_path = Path(__file__).resolve().parents[3] / graph_path
    graph = _read_json(graph_path) or {}
    communication = _continuous_fresh_packets(trace)
    publisher_communication = _publisher_packet_oracle(packets)
    endpoint_correlation = _receiver_publisher_correlation(trace, packets)
    expected_actor_id = config.get("expected", {}).get("expected_actor_id")
    expected_actor_ids = config.get("expected", {}).get("expected_actor_ids")
    traffic_tolerances = dict(config["tolerances"])
    traffic_tolerances["expected_ego_speed_window_mps"] = config.get("expected", {}).get(
        "measured_ego_speed_window_mps")
    traffic = (_traffic_oracle(trace, packets, graph, config["lane_change"],
                               traffic_tolerances, expected_actor_id, expected_actor_ids)
               if graph else {})
    motion_oracle = _actor_motion_oracle(motion, config, packets)
    lane_completion = _lane_completion_oracle(trace, graph, config) if graph else {}
    faults = _fault_oracle(events, trace, packets, config)
    rejection_gate = (_rejection_gate_oracle(trace, traffic, config)
                      if config.get("expected", {}).get("outcome") == "deny" else {})
    expected_branch = config.get("expected", {}).get("gate_branch")
    branch_log_seen = any(
        row.get("final_gate_reason") == expected_branch
        or row.get("builder_denial_reason") == expected_branch
        or row.get("packet_rejection_reason") == expected_branch
        for row in trace
    )
    expected_seen = branch_log_seen
    # Independent TTC math is the oracle for the high-gap/short-TTC branch.
    if expected_branch == "rear_ttc_below_3s":
        expected_seen = (branch_log_seen
                        and bool(traffic.get("rear_gap_gt_15_and_ttc_lt_3_matches")))
    elif expected_branch == "front_gap_below_minimum":
        expected_seen = (branch_log_seen
                        and bool(traffic.get("expected_actor_front_gap_below_15_matches")))
    elif expected_branch == "rear_gap_below_minimum":
        expected_seen = (branch_log_seen
                        and bool(traffic.get("expected_actor_rear_gap_below_15_matches")))
    oracle_condition = config.get("expected", {}).get("traffic_oracle_condition")
    if oracle_condition == "no_ttc":
        expected_seen = (branch_log_seen
                         and bool(traffic.get("expected_actor_far_no_ttc_matches")))
    elif oracle_condition == "adjacent_lane_excluded":
        expected_seen = (branch_log_seen
                         and traffic.get("expected_adjacent_actor_excluded_from_target_lane") is True)
    elif oracle_condition == "front_and_rear_ids":
        expected_seen = (branch_log_seen
                         and traffic.get("expected_front_and_rear_ids_observed") is True)
    raw_channel_counts = {}
    for row in packets:
        channel = str(row.get("channel"))
        raw_channel_counts[channel] = raw_channel_counts.get(channel, 0) + 1
    if not process or process.get("exit_code") != 0 or process.get("timed_out"):
        status = "BLOCKED" if not runtime_started else "FAIL"
    elif (not runtime_started or not camera_frame_received
          or not production_perception_initialized
          or not communication.get("valid_rows")
          or not publisher_communication.get("longest_contiguous_rows")
          or not endpoint_correlation.get("longest_contiguous_correlated_rows")):
        status = "BLOCKED"
    else:
        outcome = config.get("expected", {}).get("outcome")
        if outcome == "lane_change_complete":
            scenario_ok = expected_seen and lane_completion.get("complete")
        elif outcome == "deny":
            expected_seen = rejection_gate.get("status") == "PASS"
            if expected_branch == "rear_ttc_below_3s":
                scenario_ok = (expected_seen and motion_oracle.get("status") == "PASS"
                               and bool(traffic.get("all_rear_gap_gt_15_and_ttc_lt_3_matches")))
            else:
                scenario_ok = expected_seen
        else:
            scenario_ok = expected_seen and all(
                item["started"] and item["recovered"]
                and item["expected_gate_branch_observed"]
                and item["fresh_complete_packets_after_recovery"] > 0
                and item["path_preserved_during_fault"]
                and item["same_execution_resumed_after_recovery"]
                for item in faults
            )
        status = "PASS" if scenario_ok else "FAIL"
    summary = {
        "issue": 22,
        "run_id": manifest.get("run_id"),
        "scenario_id": config.get("scenario_id"),
        "status": status,
        "runtime_status": "RUN" if runtime_started else "NOT_RUN",
        "preflight_check_result": preflight.get("check_result"),
        "webots_process": process,
        "scene_loaded_and_supervisor_started": runtime_started,
        "camera_frame_received_by_production_pipeline": camera_frame_received,
        "first_camera_frame": camera_frame,
        "production_perception_initialized": production_perception_initialized,
        "production_perception_components": production_perception,
        "actual_channel_packet_rows_by_channel": raw_channel_counts,
        "communication_smoke": communication,
        "publisher_packet_oracle": publisher_communication,
        "receiver_publisher_correlation": endpoint_correlation,
        "expected_gate_branch": expected_branch,
        "expected_gate_branch_observed_by_log_or_oracle": expected_seen,
        "independent_traffic_geometry_oracle": traffic,
        "dynamic_actor_motion_oracle": motion_oracle,
        "lane_change_completion_oracle": lane_completion,
        "rejection_measurement_gate_oracle": rejection_gate,
        "fault_recovery_oracle": faults,
        "diagnostic_tail": {"stdout": stdout[-5000:], "stderr": stderr[-5000:]},
        "evidence_files": {
            "manifest": str(run_dir / "scenario_manifest.json"),
            "configuration": str(run_dir / "scenario.json"),
            "packets": str(run_dir / "publisher_packets.jsonl"),
            "ego_trace": str(run_dir / "ego_trace.jsonl"),
            "actor_motion": str(run_dir / "actor_motion.jsonl"),
            "supervisor_events": str(run_dir / "supervisor_runtime.jsonl"),
            "stdout": str(run_dir / "webots_stdout.log"),
            "stderr": str(run_dir / "webots_stderr.log"),
            "controller_startup": str(run_dir / "controller_startup"),
        },
    }
    (run_dir / "acceptance_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, type=Path)
    args = parser.parse_args()
    result = verify(args.run_dir.resolve())
    print(json.dumps({"status": result["status"], "runtime_status": result["runtime_status"],
                      "summary": str(args.run_dir.resolve() / "acceptance_summary.json")}, indent=2))
    return 0 if result["status"] == "PASS" else 2


if __name__ == "__main__":
    raise SystemExit(main())
