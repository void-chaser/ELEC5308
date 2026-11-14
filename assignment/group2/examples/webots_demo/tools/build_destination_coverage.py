"""Build the machine-readable profile x destination coverage matrix.

The matrix is the shared UI/runtime contract.  It records, for every declared
start profile and every destination:

* the destination semantics and associated PARK bay;
* the actual start lane, route time and ordered connector chain;
* whether a legal executable plan exists under the accepted no-lane-change and
  lane-continuous parking rules;
* why a combination is invalid, unreachable or unsupported;
* whether the combination has formal driving evidence.

It never relaxes a rule or invents a route to make a combination green.
"""
from __future__ import annotations

import argparse
import json
import sys
from datetime import UTC, datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
CONTROLLER = ROOT / "examples/webots_demo/controllers/group2_demo"
for _path in (CONTROLLER, ROOT / "examples/webots_demo/tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import destination_routes
import junction_plan
import parking_destinations
import start_profiles
import vision_road_route

OUT = ROOT / "examples/webots_demo/waypoints/vision_navigation_coverage.json"
RULE_VERSION = (
    f"{vision_road_route.POLICY_ID}+{vision_road_route.JUNCTION_EXIT_POLICY_ID}")
RULE_VERSION_V2 = (
    f"{vision_road_route.EXIT_SELECTION_POLICY_ID}+{vision_road_route.JUNCTION_EXIT_POLICY_ID}")

#: Combinations with a formal driving run.  Evidence paths are relative to the
#: repository root.  Only add a combination after the run, never before.
DRIVE_VERIFIED: dict[str, dict[str, str]] = {
    "vision_default": {
        "C2_STRAIGHT": "docs/issue49-evidence/20261105-vision-navigation/acceptance-final/single_junction",
        "C2_RIGHT": "docs/issue49-evidence/20261105-parking/road-c2-right-01",
        "C3_RIGHT": "docs/issue49-evidence/20261105-parking/road-two-junctions-01",
        "LEFT_EXIT_DETOUR": "docs/issue49-evidence/20261105-parking/road-detour-01",
        "PARK_G_V_D_3_4_L_03": "docs/issue49-evidence/20261105-parking/main11-parking-clear-final",
        "EXIT_G_V_B_1_2": "docs/issue49-evidence/20261106-route-audit/main11-formal-d01-p1",
        "EXIT_G_V_B_4_5": "docs/issue49-evidence/20261106-route-audit/main11-formal-d02-p1",
        "EXIT_G_V_C_4_5": "docs/issue49-evidence/20261106-route-audit/main11-formal-d03-p1",
        "EXIT_G_V_D_1_2": "docs/issue49-evidence/20261106-route-audit/main11-formal-d04-p1",
        "EXIT_G_V_D_4_5": "docs/issue49-evidence/20261106-route-audit/main11-formal-d05-p1",
        "EXIT_G_H_2_A_B": "docs/issue49-evidence/20261106-route-audit/main11-formal-d06-p1",
        "EXIT_G_H_2_D_E": "docs/issue49-evidence/20261106-route-audit/main11-formal-d07-p1",
        "EXIT_G_H_3_A_B": "docs/issue49-evidence/20261106-route-audit/main11-formal-d08-p1",
        "EXIT_G_H_3_D_E": "docs/issue49-evidence/20261106-route-audit/main11-formal-d09-p1",
        "EXIT_G_H_4_A_B": "docs/issue49-evidence/20261106-route-audit/main11-formal-d10-p1",
        "EXIT_G_H_4_D_E": "docs/issue49-evidence/20261106-route-audit/main11-formal-d11-p1",
    },
    "city_default": {
        "EXIT_G_V_B_1_2": "docs/issue49-evidence/20261105-parking/city-exit-01",
    },
}


def _status_for_error(error: destination_routes.DestinationError):
    reason = str(getattr(error, "reason", "unknown"))
    detail = str(getattr(error, "detail", "") or "")
    if reason in ("parking_occupied", "parking_blocked_approach"):
        return "invalid_data", reason, detail
    if reason == "parking_approach_unreachable":
        return "unreachable_approach", reason, detail
    if reason in ("unreachable",):
        return "unreachable", reason, detail
    if reason in ("not_executable",):
        return "unreachable_lane_policy", reason, detail
    if reason in ("unsupported_geometry", "parking_maneuver_invalid",
                  "unsupported_destination"):
        return "unsupported_geometry", reason, detail
    if reason in ("start_lane_ambiguous", "start_off_lane", "start_lane_offset"):
        return "invalid_start", reason, detail
    return "planning_error", reason, detail


def _route_record(plan):
    return {
        "start_lane": plan.start["lane_id"],
        "start_waypoint": plan.start["start_waypoint_id"],
        "goal_waypoint": plan.plan.goal_waypoint_id,
        "goal_lane": plan.plan.goal_lane_id,
        "route_length_m": round(plan.plan.goal_station_m, 2),
        "estimated_travel_time_s": plan.route.get("estimated_travel_time_s"),
        "classification": plan.classification,
        "connectors": [
            {"junction": segment.junction_id,
             "connector": segment.connector_id,
             "action": segment.action,
             "entry_lane": segment.entry_lane_id,
             "exit_lane": segment.exit_lane_id}
            for segment in plan.plan.segments
        ],
        "parking_bay_id": (None if plan.parking is None
                           else plan.parking.destination_id),
        "parking_approach_lane": (None if plan.parking is None
                                  else plan.parking.approach_lane_id),
        "parking_entry_waypoint": (None if plan.parking is None
                                   else plan.parking.entry_waypoint_id),
        "parking_stop_waypoint": (None if plan.parking is None
                                  else plan.parking.stop_waypoint_id),
    }


def build(*, exit_selection: bool = False,
          drive_verified: dict[str, dict[str, str]] | None = None) -> dict:
    graph, source, sha = junction_plan.load_graph(exit_selection=exit_selection)
    if drive_verified is not None:
        verified_table = drive_verified
    elif exit_selection:
        # The base matrix's evidence belongs to the base graph.  A new graph
        # starts plan-only until its own driving runs exist.
        verified_table = {}
    else:
        verified_table = DRIVE_VERIFIED
    router = destination_routes.DestinationRouter(
        graph, graph_source=source, graph_sha256=sha)
    profiles = {}
    for profile_id in start_profiles.PROFILE_IDS:
        if profile_id.startswith("probe_"):
            # Probes are per-connector driving cases, not user destinations.
            continue
        profile = start_profiles.PROFILES[profile_id]
        destinations = {}
        main_exit_ids = set(destination_routes.MAIN_EXIT_IDS)
        for destination_id, item in router.catalog.items():
            if (item.get("group") == destination_routes.GROUP_ORIGINAL_EXIT
                    and destination_id not in main_exit_ids):
                continue
            bay_id = item.get("parking_space_id")
            bay = (parking_destinations.grid_catalog().get(bay_id)
                   if bay_id else None)
            record = {
                "id": destination_id,
                "label": item.get("label"),
                "kind": item.get("kind"),
                "group": item.get("group"),
                "parking_space_id": bay_id,
                "bay_status": (bay or {}).get("status"),
                "status": None,
                "reason": None,
                "detail": None,
                "available": False,
                "route": None,
                "evidence": None,
            }
            if item.get("kind") == "parking" and item.get("parking") is None:
                status = "invalid_data"
                reason = "parking_bay_not_validated"
                record.update({"status": status, "reason": reason})
                destinations[destination_id] = record
                continue
            try:
                plan = router.plan(profile.pose, destination_id, route_epoch=1)
            except destination_routes.DestinationError as error:
                status, reason, detail = _status_for_error(error)
                record.update({"status": status, "reason": reason, "detail": detail})
                destinations[destination_id] = record
                continue
            verified = verified_table.get(profile_id, {}).get(destination_id)
            record["status"] = "drive_verified" if verified else "plan_executable"
            record["reason"] = ("drive_verified" if verified
                                else "plan_only_not_drive_verified")
            record["available"] = bool(verified)
            record["route"] = _route_record(plan)
            record["evidence"] = verified
            destinations[destination_id] = record
        profiles[profile_id] = {
            "id": profile_id,
            "label": profile.label,
            "world": profile.world,
            "pose": list(profile.pose),
            "lane_id": profile.lane_id,
            "road_id": profile.road_id,
            "destinations": destinations,
        }
    return {
        "schema": "vision_navigation_coverage/v1",
        "generated_at_utc": datetime.now(UTC).isoformat(),
        "graph": {"path": source, "sha256": sha},
        "rules": {
            "route_policy": (vision_road_route.EXIT_SELECTION_POLICY_ID
                             if exit_selection else vision_road_route.POLICY_ID),
            "parking_exit_policy": destination_routes.PARKING_EXIT_POLICY,
            "rule_version": (RULE_VERSION_V2 if exit_selection else RULE_VERSION),
            "lane_changes": "forbidden",
            "parking_reverse": "unsupported",
        },
        "profiles": profiles,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--exit-selection", action="store_true",
                        help="build from the versioned generated exit-selection graph")
    parser.add_argument("--drive-evidence", type=Path, default=None,
                        help="JSON profile->destination->evidence directory mapping")
    args = parser.parse_args(argv)
    evidence = None
    if args.drive_evidence is not None:
        evidence = json.loads(args.drive_evidence.read_text(encoding="utf-8"))
    matrix = build(exit_selection=args.exit_selection, drive_verified=evidence)
    args.out.write_text(json.dumps(matrix, indent=2) + "\n",
                        encoding="utf-8", newline="\n")
    summary = {}
    for profile_id, profile in matrix["profiles"].items():
        counts = {}
        for record in profile["destinations"].values():
            counts[record["status"]] = counts.get(record["status"], 0) + 1
        summary[profile_id] = counts
    print(json.dumps({"out": str(args.out), "graph_sha256": matrix["graph"]["sha256"],
                      "profiles": summary}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
