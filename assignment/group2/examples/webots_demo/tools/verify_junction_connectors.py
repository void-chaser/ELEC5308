"""Offline geometry and topology check for the explicit junction connectors.

Builds the validation junction from junction_validation_J3.json with the generator, then
checks each allow-listed connector against the fixed thresholds in the same file. It also
checks that a non-allow-listed lateral connector is absent. Prints one JSON report.
"""
import itertools
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
sys.path.insert(0, str(TOOLS))
import generate_webots_waypoints as gw

scene = json.loads((ROOT / "scenarios" / "junction_validation_J3.json").read_text(encoding="utf-8"))
allow = gw.load_experimental_connectors(TOOLS / "junction_connector_allowlist.json")
acc = scene["acceptance"]
gacc = scene["geometry_acceptance"]
VEH = gacc["vehicle"]
STEER = gacc["steering_model"]
AREA = gacc["allowed_area"]
ENDTOL = gacc["endpoint_tolerance"]

roads, junctions = {}, {}
for rid, r in scene["roads"].items():
    centre = [(x, y, 0.0) for x, y in r["centreline_m"]]
    roads[rid] = {"id": rid, "name": rid, "start_junction": r["start_junction"], "end_junction": r["end_junction"],
                  "number_of_lanes": r["lanes"], "number_of_forward_lanes": r["forward_lanes"],
                  "width_m": r["width_m"], "speed_mps": r["speed_mps"], "centerline": centre}
for jid, j in scene["junctions"].items():
    junctions[jid] = {"id": jid, "x": j["x"], "y": j["y"], "connected_road_ids": j["connected_road_ids"]}

g = gw.generate(roads, junctions, step=scene["step_m"], traffic_side=scene["traffic_side"],
                turn_step=scene["turn_step_m"], experimental_connectors=allow)

def lane_end(lane_id, which):
    ids = g["lanes"][lane_id]["waypoint_ids"]
    return g["waypoints"][ids[-1] if which == "end" else ids[0]]

def wrap(a):
    return ((a + 180.0) % 360.0) - 180.0

def connector_nodes(junction_id, entry, exit_):
    """Return (connector_id, nodes) for the single edge chain between the two lanes."""
    chain = [e for e in g["edges"] if e.get("junction_id") == junction_id
             and e.get("from_lane_id") == entry and e.get("to_lane_id") == exit_]
    cids = sorted({e["to"].split(":C")[1][:5] for e in chain if ":C" in e["to"]})
    if not cids:
        return None, []
    cid = f"{junction_id}:C{cids[0]}"
    nodes = [g["waypoints"][n] for n in sorted(n for n in g["waypoints"] if n.startswith(cid + ":"))]
    return cid, nodes

def geometry_checks(entry_lane, exit_lane, nodes):
    """Vehicle-geometry checks on the real connector path.

    Curvature comes from the heading change over arc length of the stored nodes. The steering
    angle that path needs is atan(wheelbase * curvature), checked against the controller's
    limit. The vehicle body is swept along the path; its corners must lie in the allowed area,
    which is the junction disc united with the entry and exit lane bands. Endpoints are compared
    to the lane ends by position split into lateral and along-lane parts, and by heading.
    """
    def wrap_rad(a):
        return ((a + math.pi) % (2 * math.pi)) - math.pi
    kappas = []
    for a, b, c in zip(nodes, nodes[1:], nodes[2:]):
        dth = wrap_rad(math.radians(c["heading_deg"]) - math.radians(a["heading_deg"]))
        arc = math.hypot(c["x"] - a["x"], c["y"] - a["y"])
        kappas.append(abs(dth) / arc if arc > 1e-9 else 0.0)
    kappa = max(kappas) if kappas else 0.0
    wheelbase = float(STEER["wheelbase_m"])
    steer_needed = math.atan(wheelbase * kappa)
    steer_limit = float(STEER["max_steering_angle_rad"])

    front, rear = float(VEH["front_extent_m"]), float(VEH["rear_extent_m"])
    half = float(VEH["body_width_m"]) / 2.0
    radius_j = float(scene["junction_radius_m"])
    entry_lane_m = lane_band(entry_lane, "entry")
    exit_lane_m = lane_band(exit_lane, "exit")
    outside = 0
    for a in nodes:
        h = math.radians(a["heading_deg"])
        c_, s_ = math.cos(h), math.sin(h)
        for fwd in (front, -rear):
            for side in (half, -half):
                px = a["x"] + c_ * fwd - s_ * side
                py_ = a["y"] + s_ * fwd + c_ * side
                if math.hypot(px, py_) <= radius_j or entry_lane_m(px, py_) or exit_lane_m(px, py_):
                    continue
                outside += 1

    ein = lane_end(entry_lane, "end")
    eout = lane_end(exit_lane, "start")
    f, l = nodes[0], nodes[-1]
    he = math.radians(ein["heading_deg"])
    lat_in = -(f["x"] - ein["x"]) * math.sin(he) + (f["y"] - ein["y"]) * math.cos(he)
    along_in = (f["x"] - ein["x"]) * math.cos(he) + (f["y"] - ein["y"]) * math.sin(he)
    ho = math.radians(eout["heading_deg"])
    lat_out = -(l["x"] - eout["x"]) * math.sin(ho) + (l["y"] - eout["y"]) * math.cos(ho)
    along_out = (l["x"] - eout["x"]) * math.cos(ho) + (l["y"] - eout["y"]) * math.sin(ho)
    step = float(scene["turn_step_m"])
    tol_lat = float(ENDTOL["lateral_m"])
    tol_along = step + 0.05
    head_in = abs(wrap_rad(math.radians(f["heading_deg"]) - he))
    head_out = abs(wrap_rad(math.radians(l["heading_deg"]) - ho))
    tol_head = math.radians(float(ENDTOL["heading_deg"]))

    checks = {
        "curvature_steer_within_limit": steer_needed <= steer_limit,
        "swept_body_inside_allowed_area": outside == 0,
        "entry_end_lateral_ok": abs(lat_in) <= tol_lat,
        "entry_end_along_ok": 0.0 <= along_in <= tol_along,
        "entry_end_heading_ok": head_in <= tol_head,
        "exit_start_lateral_ok": abs(lat_out) <= tol_lat,
        "exit_start_along_ok": -tol_along <= along_out <= 0.0,
        "exit_start_heading_ok": head_out <= tol_head,
    }
    values = {
        "max_curvature_per_m": round(kappa, 5),
        "min_turn_radius_m": round(1.0 / kappa, 3) if kappa > 0 else None,
        "steer_needed_rad": round(steer_needed, 4),
        "steer_limit_rad": steer_limit,
        "swept_corners_outside": outside,
        "entry_end_lateral_m": round(lat_in, 4), "entry_end_along_m": round(along_in, 4),
        "exit_start_lateral_m": round(lat_out, 4), "exit_start_along_m": round(along_out, 4),
        "entry_end_heading_deg": round(math.degrees(head_in), 3),
        "exit_start_heading_deg": round(math.degrees(head_out), 3),
    }
    return {"checks": checks, "values": values}


def lane_band(lane_id, mode):
    """Lane band in metres: the lane's centreline segment with lateral half width band_half.
    The entry band is extended by the junction radius into the junction; the exit band starts at
    the junction and extends outward, so both reach the junction interior."""
    band_half = float(AREA["lane_half_band_m"])
    radius_j = float(scene["junction_radius_m"])
    ids = g["lanes"][lane_id]["waypoint_ids"]
    a = g["waypoints"][ids[0]]
    b = g["waypoints"][ids[-1]]
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    length = math.hypot(dx, dy)
    ux, uy = dx / length, dy / length
    lo, hi = -1e-6, length + 1e-6
    if mode == "entry":
        hi = length + radius_j
    else:
        lo = -radius_j

    def inside(px, py_):
        along = (px - a["x"]) * ux + (py_ - a["y"]) * uy
        lat = -(px - a["x"]) * uy + (py_ - a["y"]) * ux
        return lo <= along <= hi and abs(lat) <= band_half + 1e-9
    return inside


def check(entry_c, exit_c, maneuver, entry_lane, exit_lane, expected_turn):
    cid, nodes = connector_nodes("J", entry_lane, exit_lane)
    if not nodes:
        return {"entry_lane": entry_lane, "exit_lane": exit_lane, "maneuver": maneuver, "present": False}
    radius = max(math.hypot(p["x"], p["y"]) for p in nodes)
    last = nodes[-1]
    ex = lane_end(exit_lane, "start")
    gap = math.hypot(ex["x"] - last["x"], ex["y"] - last["y"])
    end_jump = wrap(ex["heading_deg"] - last["heading_deg"])
    turn = wrap(last["heading_deg"] - nodes[0]["heading_deg"])
    steps = [abs(wrap(b["heading_deg"] - a["heading_deg"])) for a, b in itertools.pairwise(nodes)]
    checks = {
        "entry_matches_lane": lane_end(entry_lane, "end")["lane_id"] == entry_lane,
        "exit_matches_lane": ex["lane_id"] == exit_lane,
        "radius_ok": radius <= acc["max_connector_radius_m"],
        "joint_gap_ok": gap <= acc["max_end_gap_m"],
        "joint_heading_ok": abs(end_jump) <= acc["max_end_heading_jump_deg"],
        "heading_step_ok": max(steps) <= acc["max_heading_step_deg"],
        "maneuver_turn_ok": abs(turn - expected_turn) <= (acc["straight_turn_tolerance_deg"] if maneuver == "straight" else acc["left_turn_tolerance_deg"]),
    }
    geo = geometry_checks(entry_lane, exit_lane, nodes)
    checks.update({"geometry_" + k: v for k, v in geo["checks"].items()})
    return {"connector_id": cid, "entry_lane": entry_lane, "exit_lane": exit_lane, "maneuver": maneuver,
            "present": True, "nodes": len(nodes), "max_radius_m": round(radius, 3),
            "joint_gap_m": round(gap, 3), "joint_heading_jump_deg": round(end_jump, 2),
            "max_heading_step_deg": round(max(steps), 2), "turn_deg": round(turn, 2),
            "geometry": geo["values"], "checks": checks, "pass": all(checks.values())}

report = {"scene": scene["name"], "turn_step_m": scene["turn_step_m"], "connectors": [], "negative": []}
report["connectors"].append(check(None, None, "straight", "H_W:F1", "H_E:F2", 0.0))
report["connectors"].append(check(None, None, "left", "H_W:F2", "V_S:F1", 90.0))

# Negative check: a lateral straight that is NOT on the allow-list must not appear.
not_listed = connector_nodes("J", "H_W:F1", "H_E:F0")[0]
report["negative"].append({"candidate": "straight H_W:F1 -> H_E:F0 (middle to right, not listed)",
                           "present": not_listed is not None, "pass": not_listed is None})
not_listed_left = connector_nodes("J", "H_W:F1", "V_S:F2")[0]
report["negative"].append({"candidate": "left H_W:F1 -> V_S:F2 (middle entry left, not listed)",
                           "present": not_listed_left is not None, "pass": not_listed_left is None})
report["all_pass"] = all(c.get("pass") for c in report["connectors"]) and all(n["pass"] for n in report["negative"])
print(json.dumps(report, indent=2))
