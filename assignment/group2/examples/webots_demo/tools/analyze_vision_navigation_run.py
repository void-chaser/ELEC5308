"""Analyzer for one normal-entry (vision_navigation) end-to-end run.

Every check is computed from the pre-run record and the raw per-cycle frames.
Missing evidence is UNVERIFIED, never a pass.
"""
from __future__ import annotations

import argparse
import gzip
import itertools
import json
import math
import sys
from pathlib import Path

CONTROLLER_DIR = Path(__file__).resolve().parents[1] / "controllers" / "group2_demo"
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))
import parking_destinations

FORBIDDEN_SOURCES = {"navigation_waypoints", "navigation_position"}
PARKING_SOURCES = {"parking_approach", "parking_trajectory"}
PARKING_PHASES = {"PARK_APPROACH", "PARK_CONFIRM", "PARK_EXECUTE",
                   "PARK_COMPLETE", "PARK_FAILED"}
#: Channels the normal entry builds when the criteria file does not declare them.
#: The speed-sign channel is part of the normal entry; older criteria files that
#: predate it keep their own (narrower) declaration.
NORMAL_CHANNELS = {"objects", "lidar", "lights", "signs"}
#: BasicPlanner's degraded-path cap for an empty path; a moving vision-loss cycle
#: must stay at or below it (plus a sampling allowance).
DEGRADED_CAP_MPS = 2.5


def _open(path: Path):
    if path.is_file():
        return path.open("r", encoding="utf-8", errors="replace")
    gz = path.with_suffix(path.suffix + ".gz")
    if gz.is_file():
        return gzip.open(gz, "rt", encoding="utf-8", errors="replace")
    raise FileNotFoundError(path)


def load_rows(path: Path) -> list[dict]:
    rows = []
    with _open(path) as handle:
        for line in handle:
            line = line.strip()
            if line:
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    continue
    return rows


def phase_of(row):
    return row.get("driving_phase") or vision(row).get("phase")


def connector_of(row):
    return row.get("connector_id") or vision(row).get("connector_id")


def accepted_go_requests(rows):
    """Unique accepted GO requests, in first-seen order."""
    seen = {}
    for row in rows:
        for request in (vision(row).get("requests") or []):
            if request.get("action") != "navigate" or not request.get("accepted"):
                continue
            key = (request.get("request_id"), request.get("at_s"))
            seen.setdefault(key, request)
    return list(seen.values())


def duration_where(rows, predicate) -> float:
    total = 0.0
    previous = None
    for row in rows:
        t = float(row.get("t", 0.0))
        dt = 0.0 if previous is None else max(0.0, t - previous)
        previous = t
        if predicate(row):
            total += dt
    return total


def verdict(name, status, measured, detail=None):
    return {"check": name, "status": status, "measured": measured, "detail": detail or []}


def integration(row):
    return row.get("integration") or {}


def vision(row):
    return row.get("vision_navigation") or {}


def check_provenance(record, result, criteria):
    failures = []
    if record.get("schema") != "vision_navigation_run_record/v1":
        failures.append("unexpected record schema")
    if record.get("mode") != "vision_navigation":
        failures.append("record mode is not vision_navigation")
    if record.get("source_clean") is not True:
        failures.append("tracked source was not clean at launch")
    if result.get("source_unchanged") is not True:
        failures.append("tracked source changed during the run")
    if result.get("controller_crash"):
        failures.append("controller wrote a crash log")
    meta = (record.get("world") or {}).get("meta") or {}
    if meta.get("controller_argument") != "vision_navigation":
        failures.append("world does not select the normal entry")
    return verdict("provenance", "PASS" if not failures else "FAIL", {
        "candidate_commit": record.get("candidate_commit"),
        "criteria_sha256": (record.get("criteria") or {}).get("sha256"),
        "world_sha256": (record.get("world") or {}).get("sha256"),
        "records": result.get("records"),
        "t_last": result.get("t_last"),
        "source_unchanged": result.get("source_unchanged"),
        "controller_crash": result.get("controller_crash"),
    }, failures)


def check_entry_and_channels(record, rows, criteria):
    failures = []
    if not rows:
        return verdict("entry_and_channels", "UNVERIFIED", {}, ["no frames"])
    modes = {row.get("mode") for row in rows}
    if modes != {"vision_navigation"}:
        failures.append(f"frame modes are {sorted(str(mode) for mode in modes)}")
    channels = (integration(rows[-1]).get("channels") or {})
    actual = {name for name, enabled in (
        ("objects", channels.get("objects")),
        ("lidar", channels.get("lidar")),
        ("lights", channels.get("traffic_lights")),
        ("signs", channels.get("signs"))) if enabled}
    expected = set(criteria.get("channels") or NORMAL_CHANNELS)
    if actual != expected:
        failures.append(f"channels {sorted(actual)} are not {sorted(expected)}")
    env = (record.get("launch") or {}).get("env_subset") or {}
    for name in ("GROUP2_ROAD_ONLY_VISION_LOSS", "GROUP2_ROAD_ONLY_REFERENCE",
                 "GROUP2_SIM_TIMED_GREEN_FALLBACK",
                 "GROUP2_SIM_LEFT_TURN_SIGNAL_EXEMPT", "CITY_TRAFFIC_CONFIG"):
        if env.get(name) not in (None, "0"):
            failures.append(f"test-only environment {name} is set")
    if not any(integration(row).get("traffic_conditions") for row in rows):
        failures.append("the light channel produced no observations")
    return verdict("entry_and_channels", "PASS" if not failures else "FAIL", {
        "frame_modes": sorted(str(mode) for mode in modes),
        "channels": sorted(actual),
        "env": env,
        "traffic_observation_frames": sum(
            1 for row in rows if integration(row).get("traffic_conditions")),
    }, failures)


def check_hold_before_go(rows, criteria):
    spec_state = vision(rows[0]) if rows else {}
    request_at = None
    for row in rows:
        pending = [request for request in (vision(row).get("requests") or [])
                   if request.get("action") == "navigate"]
        if pending:
            request_at = float(pending[0].get("at_s", row.get("t", 0.0)))
            break
    before = [row for row in rows
              if request_at is None or float(row.get("t", 0.0)) < request_at]
    stopped = criteria["stopped_speed_mps"]
    failures = []
    if not before:
        return verdict("hold_before_go", "UNVERIFIED", {}, ["no pre-GO cycles"])
    max_speed = max(float(row.get("speed_mps", 1.0)) for row in before)
    max_target = max(float(row.get("final_target_mps", 1.0)) for row in before)
    if max_speed > stopped:
        failures.append(f"moved before GO: {max_speed:.2f} m/s")
    if max_target > 0.01:
        failures.append(f"non-zero target before GO: {max_target:.2f}")
    if any(vision(row).get("state") not in ("WAITING_FOR_DESTINATION", "PREPARING")
           for row in before):
        failures.append("state was not waiting before GO")
    return verdict("hold_before_go", "PASS" if not failures else "FAIL", {
        "cycles": len(before),
        "max_speed_mps": round(max_speed, 3),
        "max_target_mps": round(max_target, 3),
        "first_state": spec_state.get("state"),
    }, failures)


def check_control_ownership(rows, criteria):
    failures = []
    sources = {row.get("path_source") for row in rows}
    if sources & FORBIDDEN_SOURCES:
        failures.append("navigation map source used for control")
    connectors = sorted({connector_of(row) for row in rows if connector_of(row)})
    # Every cycle with a connector id must be in the map phase and every cycle
    # outside a junction must be the visual path.
    # A connector identity is latched during JUNCTION_APPROACH, while the executed
    # path is still the visual lane. Only the map path sources imply map control.
    bad_map = [row for row in rows
               if (row.get("path_source") in ("junction_connector", "junction_exit_lane")
                   and phase_of(row) not in ("JUNCTION_TRAVERSE", "LANE_REACQUIRE"))
               or (row.get("path_source") in PARKING_SOURCES
                   and phase_of(row) not in PARKING_PHASES)]
    if bad_map:
        failures.append(f"{len(bad_map)} map-controlled cycles outside their declared phases")
    road = [row for row in rows
            if phase_of(row) == "ROAD_LANE_KEEP"
            and float(row.get("speed_mps", 0.0)) > criteria["moving_speed_mps"]]
    map_on_road = [row for row in road
                   if row.get("path_source") in (
                       "junction_connector", "junction_exit_lane",
                       "parking_approach", "parking_trajectory")]
    if map_on_road:
        failures.append(f"{len(map_on_road)} ordinary-road cycles used map geometry")
    # A failed visual observation while still slowing down is the accepted
    # fail-closed behaviour. It must use the degraded cap, never a map path, and it
    # must not be a permanent fallback (the vehicle stops).
    vision_loss = [row for row in road if row.get("path_source") == "none"]
    unsafe_loss = [row for row in vision_loss
                   if float(row.get("final_target_mps", 0.0)) > DEGRADED_CAP_MPS]
    if unsafe_loss:
        failures.append(f"{len(unsafe_loss)} vision-loss road cycles exceeded the degraded cap")
    if not connectors:
        failures.append("no junction connector executed")
    visual = [row for row in road if row.get("path_source") == "ego_corridor"]
    parking_cycles = [row for row in rows
                      if phase_of(row) in PARKING_PHASES]
    return verdict("control_ownership", "PASS" if not failures else "FAIL", {
        "path_sources": sorted(str(source) for source in sources),
        "connectors": connectors,
        "parking_cycles": len(parking_cycles),
        "road_cycles": len(road),
        "visual_road_cycles": len(visual),
        "map_on_road_cycles": len(map_on_road),
        "vision_loss_road_cycles": len(vision_loss),
        "vision_loss_over_cap": len(unsafe_loss),
        "map_cycles_outside_phases": len(bad_map),
    }, failures)


def check_go_and_arrival(rows, criteria):
    accepted = accepted_go_requests(rows)
    failures = []
    if not accepted:
        return verdict("go_and_arrival", "UNVERIFIED", {}, ["no accepted GO"])
    last = rows[-1]
    state = vision(last)
    if state.get("state") != "ARRIVED":
        failures.append(f"final state is {state.get('state')}")
    station = state.get("station_m")
    goal = state.get("goal_station_m")
    if station is None or goal is None:
        failures.append("no station/goal evidence")
    elif float(station) < float(goal) - criteria["arrival_station_margin_m"]:
        failures.append(f"arrived at station {station}, goal {goal}")
    if float(last.get("speed_mps", 1.0)) > criteria["stopped_speed_mps"]:
        failures.append("vehicle is still moving at the end")
    # The arrival hold is the stopped-at-goal window; the ARRIVED state itself is
    # published only after that window has elapsed.
    def at_goal(row):
        state = vision(row)
        station = state.get("station_m")
        goal = state.get("goal_station_m")
        return (station is not None and goal is not None
                and float(station) >= float(goal) - criteria["arrival_station_margin_m"]
                and float(row.get("speed_mps", 1.0)) <= criteria["stopped_speed_mps"])

    hold = duration_where(rows, at_goal)
    if hold < criteria["arrival_hold_s"]:
        failures.append(f"arrival hold {hold:.2f} s short")
    return verdict("go_and_arrival", "PASS" if not failures else "FAIL", {
        "go_requests": len(accepted),
        "final_state": state.get("state"),
        "station_m": station,
        "goal_station_m": goal,
        "arrival_hold_s": round(hold, 3),
        "route_epoch": state.get("route_epoch"),
        "classification": state.get("classification"),
    }, failures)


def check_detour(rows, criteria, spec):
    state = vision(rows[-1]) if rows else {}
    failures = []
    if state.get("classification") != "legal_detour":
        failures.append(f"classification is {state.get('classification')}")
    occurrences = state.get("connector_occurrences") or []
    c2 = [item for item in occurrences if item.get("junction_id") == "G_C2"]
    if [item.get("occurrence") for item in c2] != [1, 2]:
        failures.append(f"G_C2 occurrences are {[item.get('occurrence') for item in c2]}")
    executed = sorted({connector_of(row) for row in rows if connector_of(row)})
    expected = sorted({item.get("connector_id") for item in occurrences})
    if set(executed) != set(expected):
        failures.append(f"executed {executed} vs planned {expected}")
    return verdict("detour", "PASS" if not failures else "FAIL", {
        "classification": state.get("classification"),
        "occurrences": occurrences,
        "executed_connectors": executed,
    }, failures)


def check_stop(rows, criteria, spec):
    failures = []
    stop_rows = [row for row in rows
                 if any(request.get("action") == "stop" and request.get("accepted")
                        for request in (vision(row).get("requests") or []))]
    if not stop_rows:
        return verdict("stop", "UNVERIFIED", {}, ["no accepted STOP"])
    stopped_at = float(stop_rows[0].get("t", 0.0))
    after = [row for row in rows if float(row.get("t", 0.0)) >= stopped_at]
    late_accepted = [
        request for row in after for request in (vision(row).get("requests") or [])
        if request.get("action") == "navigate" and request.get("accepted")
        and float(request.get("at_s", 0.0)) > stopped_at
    ]
    if late_accepted:
        failures.append("a GO after STOP was accepted")
    if vision(rows[-1]).get("state") != "STOPPED":
        failures.append("final state is not STOPPED")
    # The stop is an emergency braking request: the vehicle keeps rolling while it
    # decelerates. What matters is that it reaches rest, never re-accelerates, and
    # never moves again after rest (no restart from a stale request).
    stopped = criteria["stopped_speed_mps"]
    rest_index = next((index for index, row in enumerate(after)
                       if float(row.get("speed_mps", 1.0)) <= stopped), None)
    if rest_index is None:
        failures.append("vehicle never reached rest after STOP")
        moved_after_rest = []
        stopping_s = None
    else:
        # Braking itself is expected; the question is whether the vehicle moves
        # again after rest. A stopped Webots body jitters by millimetres, so this
        # uses displacement and a gross speed bound, not the hold threshold.
        rest = after[rest_index]
        rest_x, rest_y = float(rest.get("x", 0.0)), float(rest.get("y", 0.0))
        moved_after_rest = [
            row for row in after[rest_index:]
            if math.hypot(float(row.get("x", 0.0)) - rest_x,
                          float(row.get("y", 0.0)) - rest_y) > 0.05
            or float(row.get("speed_mps", 0.0)) > 0.5
        ]
        stopping_s = float(rest.get("t", 0.0)) - stopped_at
        if moved_after_rest:
            failures.append(f"{len(moved_after_rest)} cycles restarted after STOP")
    speeds = [float(row.get("speed_mps", 0.0)) for row in after]
    if any(following > previous + 0.05
           for previous, following in itertools.pairwise(speeds)):
        failures.append("speed increased after the STOP request")
    return verdict("stop", "PASS" if not failures else "FAIL", {
        "stopped_at_s": stopped_at,
        "late_go_accepted": len(late_accepted),
        "stopping_time_s": None if stopping_s is None else round(stopping_s, 3),
        "moved_after_rest_cycles": len(moved_after_rest),
        "final_state": vision(rows[-1]).get("state"),
    }, failures)


def check_parking(rows, criteria, spec):
    failures = []
    contract = criteria["parking_arrival"]
    accepted = [request for request in accepted_go_requests(rows)
                if request.get("action") == "navigate"]
    if not accepted:
        return verdict("parking", "UNVERIFIED", {}, ["no accepted parking GO"])
    last = rows[-1]
    state = vision(last)
    if state.get("state") != "PARKED":
        failures.append(f"final state is {state.get('state')}")
    if state.get("parked") is not True:
        failures.append("runtime did not latch parked")
    if state.get("destination_id") != spec.get("destination_id"):
        failures.append(f"destination is {state.get('destination_id')}")
    bay_id = str(spec.get("parking_space_id") or contract["bay_id"])
    approach_lane = str(spec.get("approach_lane_id") or contract["approach_lane_id"])
    if state.get("parking_bay_id") != bay_id:
        failures.append(f"bay is {state.get('parking_bay_id')}, expected {bay_id}")
    if state.get("kind") != "parking":
        failures.append(f"destination kind is {state.get('kind')}")
    takeover = state.get("parking_takeover") or {}
    if takeover.get("approach_lane_id") != approach_lane:
        failures.append(
            f"no takeover evidence on the declared approach lane {approach_lane}")
    if status := state.get("parking_failed"):
        failures.append(f"parking failure flag is {status!r}")

    phases = {phase_of(row) for row in rows}
    for required in ("PARK_APPROACH", "PARK_CONFIRM", "PARK_EXECUTE",
                     "PARK_COMPLETE"):
        if required not in phases:
            failures.append(f"phase {required} never appeared")
    if "PARK_FAILED" in phases:
        failures.append("a parking failure appeared in the run")
    sources = {row.get("path_source") for row in rows}
    if not PARKING_SOURCES <= sources:
        failures.append("parking path sources are missing")

    graph = None
    minimum = math.inf
    try:
        import junction_plan
        graph, _source, _sha = junction_plan.load_graph()
    except Exception:  # noqa: BLE001 - evidence must degrade to UNVERIFIED, not crash
        failures.append("parking bay geometry is unavailable")
    if graph is not None:
        bay = parking_destinations.load_bays(graph).get(bay_id)
        if bay is None:
            failures.append(f"{bay_id} is not a validated bay")
        else:
            x = float(last.get("x", 0.0))
            y = float(last.get("y", 0.0))
            heading = float(last.get("heading_rad", 0.0))
            body = parking_destinations.body_corners(x, y, heading)
            if not parking_destinations.polygon_inside(body, bay.bay_polygon):
                failures.append("the final body is not inside the bay")
            error = math.atan2(math.sin(heading - bay.bay_heading_rad),
                               math.cos(heading - bay.bay_heading_rad))
            if abs(math.degrees(error)) > contract["heading_tol_deg"]:
                failures.append(f"final heading error {math.degrees(error):.2f} deg")
            position_error = math.hypot(x - bay.bay_center[0], y - bay.bay_center[1])
            if position_error > contract["position_tol_m"]:
                failures.append(f"final position error {position_error:.3f} m")
            for vehicle in bay.parked_vehicles:
                clearance = parking_destinations.polygon_distance(
                    body, vehicle.corners())
                if clearance < contract["body_clearance_m"]:
                    failures.append(
                        f"clearance to slot {vehicle.slot_index} is {clearance:.3f} m")
            # Independent swept-body check over the whole recorded run, not just
            # the reference-point trace and not just the final pose.
            minimum = math.inf
            overlapping = 0
            for row in rows:
                candidate = parking_destinations.body_corners(
                    float(row.get("x", 0.0)), float(row.get("y", 0.0)),
                    float(row.get("heading_rad", 0.0)))
                for vehicle in bay.parked_vehicles:
                    distance = parking_destinations.polygon_distance(
                        candidate, vehicle.corners())
                    minimum = min(minimum, distance)
                    if distance <= 0.0:
                        overlapping += 1
            if overlapping:
                failures.append(
                    f"{overlapping} cycles overlap an authored parked car")
            if minimum < contract["body_clearance_m"]:
                failures.append(
                    f"run minimum body clearance {minimum:.3f} m")
    if float(last.get("speed_mps", 1.0)) > criteria["stopped_speed_mps"]:
        failures.append("vehicle is still moving at the end")
    return verdict("parking", "PASS" if not failures else "FAIL", {
        "destination_id": state.get("destination_id"),
        "bay_id": state.get("parking_bay_id"),
        "final_state": state.get("state"),
        "final_phase": state.get("parking_phase"),
        "final_x": round(float(last.get("x", 0.0)), 3),
        "final_y": round(float(last.get("y", 0.0)), 3),
        "final_heading_deg": round(math.degrees(float(last.get("heading_rad", 0.0))), 3),
        "takeover": takeover,
        "phases": sorted(phase for phase in phases if phase),
        "path_sources": sorted(str(source) for source in sources),
        "road_cycles": sum(1 for row in rows
                           if phase_of(row) == "ROAD_LANE_KEEP"),
        "parking_cycles": sum(1 for row in rows
                              if phase_of(row) in PARKING_PHASES),
        "run_min_body_clearance_m": (None if minimum == math.inf
                                     else round(minimum, 4)),
    }, failures)


def check_parking_blocked(rows, criteria, spec):
    """The derived world puts a real car in the authored bay.

    The static catalogue still says available. The run must either refuse at
    bay confirmation or stop before the bay; it must never enter the bay, never
    report PARKED, and never report ARRIVED.
    """
    failures = []
    contract = criteria["parking_arrival"]
    last = rows[-1]
    state = vision(last)
    phases = [phase_of(row) for row in rows]
    if state.get("state") == "PARKED":
        failures.append("the occupancy-blocked bay was reported as PARKED")
    if state.get("arrived"):
        failures.append("the blocked parking goal was reported as ARRIVED")
    if "PARK_EXECUTE" in phases:
        failures.append("the vehicle entered the parked-in bay")
    if state.get("state") == "PARKING_FAILED":
        reason = str(state.get("reason") or "")
        if "occupied" not in reason and "stale" not in reason \
                and "parking" not in reason:
            failures.append(f"parking failure reason is {reason!r}")
    x = float(last.get("x", 0.0))
    y = float(last.get("y", 0.0))
    heading = float(last.get("heading_rad", 0.0))
    body = parking_destinations.body_corners(x, y, heading)
    bay_polygon = parking_destinations.oriented_box(
        contract["bay_center"][0], contract["bay_center"][1],
        contract["bay_heading_rad"], contract["bay_length_m"],
        contract["bay_width_m"])
    if parking_destinations.polygons_overlap(body, bay_polygon):
        failures.append("the final body overlaps the occupied bay")
    if float(last.get("speed_mps", 1.0)) > criteria["stopped_speed_mps"]:
        failures.append("vehicle is still moving at the end")
    return verdict("parking_blocked", "PASS" if not failures else "FAIL", {
        "final_state": state.get("state"),
        "reason": state.get("reason"),
        "parking_phase": state.get("parking_phase"),
        "phases": sorted(phase for phase in set(phases) if phase),
        "final_x": round(x, 3),
        "final_y": round(y, 3),
        "final_speed_mps": float(last.get("speed_mps", 0.0)),
        "entered_execute": "PARK_EXECUTE" in phases,
        "final_hold": dict(state.get("hold") or {}),
    }, failures)


def check_parking_reject(rows, criteria, spec):
    check = check_reject(rows)
    state = vision(rows[-1]) if rows else {}
    reason = str(state.get("reason") or "")
    failures = list(check["detail"])
    if "parking" not in reason and "occupied" not in reason \
            and "blocked" not in reason and "validated" not in reason:
        failures.append(f"rejection reason is not parking-specific: {reason!r}")
    if any(phase_of(row) in PARKING_PHASES for row in rows):
        failures.append("an unavailable bay still entered a parking phase")
    check["check"] = "parking_reject"
    check["status"] = "PASS" if not failures else "FAIL"
    check["detail"] = failures
    check["measured"]["reason"] = state.get("reason")
    return check


def check_parking_stop(rows, criteria, spec):
    check = check_stop(rows, criteria, spec)
    check["check"] = "parking_stop"
    phases = [phase_of(row) for row in rows]
    if not any(phase in PARKING_PHASES for phase in phases):
        check["detail"].append(
            "STOP was applied before the vehicle reached any parking phase")
    check["status"] = "PASS" if not check["detail"] else "FAIL"
    check["measured"]["parking_cycles_before_stop"] = sum(
        1 for phase in phases if phase in PARKING_PHASES)
    return check


def check_reject(rows):
    failures = []
    state = vision(rows[-1]) if rows else {}
    if state.get("state") != "ERROR":
        failures.append(f"final state is {state.get('state')}")
    if not state.get("reason"):
        failures.append("no rejection reason")
    accepted = [request for row in rows
                for request in (vision(row).get("requests") or [])
                if request.get("accepted")]
    if accepted:
        failures.append("the unsupported request was accepted")
    moved = [row for row in rows if float(row.get("speed_mps", 0.0)) > 0.05]
    if moved:
        failures.append("vehicle moved after a rejected request")
    return verdict("reject", "PASS" if not failures else "FAIL", {
        "final_state": state.get("state"),
        "reason": state.get("reason"),
        "accepted_requests": len(accepted),
        "moving_cycles": len(moved),
    }, failures)


def check_parking_observation_failure(rows, criteria, spec):
    """Missing or lost observation must stop; it must never release a bay."""
    failures = []
    contract = criteria["parking_arrival"]
    expected = str(spec.get("expected_failure_reason") or "")
    last = rows[-1]
    state = vision(last)
    if state.get("state") != "PARKING_FAILED":
        failures.append(f"final state is {state.get('state')}")
    reason = str(state.get("reason") or "")
    if expected and expected not in reason:
        failures.append(f"failure reason {reason!r} does not contain {expected!r}")
    if state.get("parked") or last.get("driving_phase") == "PARK_COMPLETE":
        failures.append("an unsupported observation released PARKED")
    phases = {phase_of(row) for row in rows}
    if expected == "parking_occupancy_unavailable" and "PARK_EXECUTE" in phases:
        failures.append("a missing observation still entered PARK_EXECUTE")
    if expected == "parking_observation_lost" and "PARK_EXECUTE" not in phases:
        failures.append("the lost-observation run never reached PARK_EXECUTE")
    if float(last.get("speed_mps", 1.0)) > criteria["stopped_speed_mps"]:
        failures.append("vehicle is still moving at the end")
    if not state.get("occupancy_test_faults"):
        failures.append("the observation fault was not recorded as enabled")
    if str(state.get("occupancy_fault")) not in ("no_scan", "lost_after_confirm"):
        failures.append(f"unexpected fault mode {state.get('occupancy_fault')!r}")
    if expected == "parking_occupancy_unavailable" and \
            state.get("occupancy_status") != "no_observation":
        failures.append(f"final occupancy status is {state.get('occupancy_status')!r}")
    try:
        import junction_plan
        graph, _source, _sha = junction_plan.load_graph()
        bay = parking_destinations.load_bays(graph).get(contract["bay_id"])
        if bay is not None:
            body = parking_destinations.body_corners(
                float(last.get("x", 0.0)), float(last.get("y", 0.0)),
                float(last.get("heading_rad", 0.0)))
            if parking_destinations.polygon_inside(body, bay.bay_polygon):
                failures.append("the vehicle was released into the bay")
    except Exception:  # noqa: BLE001 - evidence degrades, never crashes
        failures.append("parking geometry unavailable")
    return verdict("parking_observation", "PASS" if not failures else "FAIL", {
        "expected_failure_reason": expected,
        "final_state": state.get("state"),
        "reason": state.get("reason"),
        "occupancy_status": state.get("occupancy_status"),
        "occupancy_fault": state.get("occupancy_fault"),
        "phases": sorted(phase for phase in phases if phase),
        "final_speed_mps": float(last.get("speed_mps", 0.0)),
    }, failures)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, type=Path)
    parser.add_argument("--criteria", required=True, type=Path)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--out-md", type=Path, default=None)
    args = parser.parse_args(argv)
    run_dir = args.run_dir.resolve()
    record = json.loads((run_dir / "run_record.json").read_text(encoding="utf-8"))
    result = json.loads((run_dir / "run_result.json").read_text(encoding="utf-8"))
    criteria = json.loads(args.criteria.read_text(encoding="utf-8"))
    scenario = record["scenario"]
    spec = criteria["scenarios"][scenario]
    rows = load_rows(run_dir / "frames.jsonl")
    checks = [check_provenance(record, result, criteria),
              check_entry_and_channels(record, rows, criteria),
              check_hold_before_go(rows, criteria)]
    if scenario == "idle":
        speeds = [float(row.get("speed_mps", 1.0)) for row in rows]
        ok = bool(speeds) and max(speeds) <= criteria["stopped_speed_mps"]
        checks.append(verdict(
            "idle", "PASS" if ok else "FAIL",
            {"max_speed_mps": round(max(speeds, default=1.0), 3), "cycles": len(rows)},
            [] if ok else ["vehicle did not stay stationary"]))
    elif scenario == "reject":
        checks.append(check_reject(rows))
    elif scenario == "stop":
        checks.append(check_stop(rows, criteria, spec))
    elif scenario == "parking_reject":
        checks.append(check_parking_reject(rows, criteria, spec))
    elif scenario.startswith("parking_blocked"):
        checks.extend([check_control_ownership(rows, criteria),
                       check_parking_blocked(rows, criteria, spec)])
    elif scenario == "parking_stop":
        checks.extend([check_control_ownership(rows, criteria),
                       check_parking_stop(rows, criteria, spec)])
    elif scenario in ("parking_observation_missing", "parking_observation_lost"):
        checks.extend([check_control_ownership(rows, criteria),
                       check_parking_observation_failure(rows, criteria, spec)])
    elif scenario in ("parking", "parking_clear") or scenario.startswith(
            "original_exit"):
        checks.extend([check_control_ownership(rows, criteria),
                       check_parking(rows, criteria, spec)])
    else:
        checks.extend([check_control_ownership(rows, criteria),
                       check_go_and_arrival(rows, criteria)])
        if scenario == "detour":
            checks.append(check_detour(rows, criteria, spec))
    failed = [check for check in checks if check["status"] == "FAIL"]
    unverified = [check for check in checks if check["status"] == "UNVERIFIED"]
    overall = "FAIL" if failed else ("UNVERIFIED" if unverified else "PASS")
    analysis = {
        "schema": "vision_navigation_analysis/v1",
        "run_id": record["run_id"],
        "scenario": scenario,
        "destination_id": record.get("destination_id"),
        "overall": overall,
        "checks": checks,
        "failed_checks": [check["check"] for check in failed],
        "unverified_checks": [check["check"] for check in unverified],
        "records": len(rows),
        "monitor_reason": result.get("monitor_reason"),
    }
    out = args.out or (run_dir / "analysis.json")
    out.write_text(json.dumps(analysis, indent=2) + "\n", encoding="utf-8")
    out_md = args.out_md or out.with_suffix(".md")
    lines = [f"# Vision navigation run: {record['run_id']}", "",
             f"- scenario: {scenario}", f"- overall: **{overall}**",
             f"- records: {len(rows)}; monitor: {result.get('monitor_reason')}", "",
             "| check | status | measured |", "| --- | --- | --- |"]
    for check in checks:
        lines.append(f"| {check['check']} | {check['status']} | "
                     + json.dumps(check["measured"], separators=(",", ":")) + " |")
    if failed:
        lines += ["", "## Failures", ""]
        for check in failed:
            lines.append(f"- {check['check']}: " + "; ".join(check["detail"]))
    out_md.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"run_id": record["run_id"], "scenario": scenario,
                      "overall": overall,
                      "failed_checks": analysis["failed_checks"],
                      "unverified_checks": analysis["unverified_checks"]}, indent=2))
    return 0 if overall == "PASS" else (2 if overall == "UNVERIFIED" else 1)


if __name__ == "__main__":
    raise SystemExit(main())
