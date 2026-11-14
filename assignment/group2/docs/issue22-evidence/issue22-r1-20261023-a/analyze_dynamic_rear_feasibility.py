"""A3 (dynamic rear TTC feasibility), D3 (adjacent actor geometry), D4 (budgets)."""
from __future__ import annotations
import json
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
OUT = REPO / "docs/issue22-evidence/issue22-r1-20261023-a"

GATE_MIN_GAP_M = 15.0          # lane_change.py:120,140,79
TTC_LIMIT_S = 3.0              # lane_change.py:83
STOP_DURATION_S = 0.75         # stop_condition duration in the matrix
LATENCY_MEASURED_S = 0.01      # request -> first gate row (deny runs, 10 ms step)
LATENCY_BOUND_S = 0.05         # 5 control cycles, conservative
MARGIN_S = 0.25

required_s = STOP_DURATION_S + 2 * LATENCY_BOUND_S + MARGIN_S

rows = []
for v in (6.0, 8.0, 10.0, 12.0, 15.0):
    ttc_hi = TTC_LIMIT_S * v                 # gap below which TTC < 3 s
    span = max(0.0, ttc_hi - GATE_MIN_GAP_M)
    duration = span / v
    rows.append({
        "rear_speed_mps": v,
        "ttc_branch_gap_interval_m": [GATE_MIN_GAP_M, ttc_hi],
        "ttc_branch_duration_s": duration,
        "required_duration_s": required_s,
        "feasible": duration >= required_s,
        "max_trigger_gap_for_required_duration_m": GATE_MIN_GAP_M + v * required_s,
    })

# chosen configuration
CHOSEN = {"rear_speed_mps": 12.0, "gap_window_m": [30.0, 31.0], "initial_gap_m": 45.0}
v = CHOSEN["rear_speed_mps"]
worst_trigger_gap = CHOSEN["gap_window_m"][0]      # lowest gap the trigger may fire at
available = (worst_trigger_gap - GATE_MIN_GAP_M) / v
first_gate_gap = worst_trigger_gap - v * LATENCY_MEASURED_S
stop_gap = first_gate_gap - v * STOP_DURATION_S
chosen = {
    **CHOSEN,
    "available_duration_from_worst_trigger_s": available,
    "required_duration_s": required_s,
    "margin_s": available - required_s,
    "gap_at_first_gate_m": first_gate_gap,
    "gap_when_stop_condition_met_m": stop_gap,
    "ttc_at_first_gate_s": first_gate_gap / v,
    "ttc_when_stop_condition_met_s": stop_gap / v,
    "gate_branch_holds_until_gap_m": GATE_MIN_GAP_M,
    "actor_reaches_ego_after_s": CHOSEN["initial_gap_m"] / v,
    "lateral_separation_m": 3.5,
    "collision_path": False,
    "trigger_time_s": (CHOSEN["initial_gap_m"] - CHOSEN["gap_window_m"][1]) / v,
    "speed_stable_before_trigger": (CHOSEN["initial_gap_m"] - CHOSEN["gap_window_m"][1]) / v >= 0.5,
}
assert stop_gap > GATE_MIN_GAP_M, stop_gap

# D3: adjacent_lane_actor geometry
EGO_HALF_LENGTH_M = 2.2
ACTOR_HALF_LENGTH_M = 2.2
STOP_DISTANCE_M = 5.0
HYSTERESIS_M = 1.0
def bumper(center_gap):
    return center_gap - EGO_HALF_LENGTH_M - ACTOR_HALF_LENGTH_M
# Corridor half width = 1.75 m (_obstacle_overlaps_path default, basic_planner.py:1710)
# + 0.35 m obstacle_lane_margin_m (basic_planner.py:70) = 2.10 m. The quintic reaches
# 2.10 m of its 3.50 m offset at u = 0.5537, i.e. 13.84 m along the 25 m manoeuvre;
# the ego starts 3 m before the from_waypoint, so it travels 16.84 m first.
corridor_exit_travel_m = 16.84
adjacent = {
    "current_center_gap_m": 8.0,
    "current_bumper_gap_m": bumper(8.0),
    "stop_distance_m": STOP_DISTANCE_M,
    "stop_release_m": STOP_DISTANCE_M + HYSTERESIS_M,
    "inside_stop_band_at_t0": bumper(8.0) <= STOP_DISTANCE_M,
    "forward_travel_while_actor_inside_path_corridor_m": corridor_exit_travel_m,
    "minimum_bumper_gap_to_stay_out_of_stop_band_while_in_corridor_m":
        STOP_DISTANCE_M + corridor_exit_travel_m,
    "proposed_placement": "20.0 m BEHIND the ego start, source lane",
    "proposed_center_gap_m": 20.0,
    "proposed_bumper_gap_m": bumper(20.0),
    "proposed_effect_on_forward_path": "none: the ego drives away from it",
    "oracle_still_meaningful": "the actor stays in the source lane, so "
                               "expected_adjacent_actor_excluded_from_target_lane remains a real check",
}

# D4: budgets from measured wall/sim ratios
STARTUP_WALL_S = 22.0
WORST_RATE = 0.20
def wall_budget(sim_s):
    return round((STARTUP_WALL_S + sim_s / WORST_RATE) * 1.3)
budgets = {
    "measured_deny_run": {"sim_s": 2.77, "wall_s": 26.3,
                          "evidence": "docs/issue29-evidence/issue29-round3-20261023-c1/"
                                      "phase4-neg-front-gap-below-15-F-left"},
    "measured_complete_run": {"sim_s": 45.0, "wall_s": 191.7, "completion_s": 33.67,
                              "evidence": "docs/issue29-evidence/issue29-postmerge-20261023-e1/"
                                          "postmerge-normal-F-left-run/webots"},
    "classes": {
        "deny_gap_or_ttc": {"simulation_time_s": 10.0, "wall_time_s": wall_budget(10.0)},
        "lane_change_complete": {"simulation_time_s": 60.0, "wall_time_s": wall_budget(60.0)},
        "fault_recovery": {"simulation_time_s": 15.0, "wall_time_s": wall_budget(15.0)},
    },
}
budgets["classes"]["lane_change_complete"]["wall_time_s"] = max(
    budgets["classes"]["lane_change_complete"]["wall_time_s"], 420)

payload = {"gate_floor_gap_m": GATE_MIN_GAP_M, "ttc_limit_s": TTC_LIMIT_S,
           "stop_duration_s": STOP_DURATION_S, "latency_measured_s": LATENCY_MEASURED_S,
           "latency_bound_s": LATENCY_BOUND_S, "margin_s": MARGIN_S,
           "required_duration_s": required_s, "speed_scan": rows,
           "chosen": chosen, "adjacent_lane_actor": adjacent, "budgets": budgets}
(OUT / "dynamic_rear_feasibility.json").write_text(json.dumps(payload, indent=2) + "\n",
                                                   encoding="utf-8")
print(json.dumps({"required_s": required_s, "scan": rows, "chosen": chosen,
                  "adjacent": adjacent, "budgets": budgets["classes"]}, indent=1))
