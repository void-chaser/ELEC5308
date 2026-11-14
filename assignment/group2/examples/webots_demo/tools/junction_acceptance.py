"""Reacquire-stability acceptance checks for the junction runs.

Two separate quantities are required before lateral control is handed back to vision:

* at least N **distinct new observations** (a reused camera frame keeps its original
  PerceptionResult timestamp and does not count);
* a continuous stable hold of at least T seconds, timed on the control clock from the first
  accepted new observation of the final uninterrupted run.

The policy increments its counter only when the observation timestamp changes, resets on an
invalid or unaligned observation, and uses the control state timestamp for the hold. This
module reconstructs that contract from the raw per-cycle records and the handover event, so
the analyzer cannot substitute the phase duration or a hard-coded frame count.

The module is pure Python and has no Webots dependency, so the acceptance rules are unit
tested with synthetic records.
"""
from __future__ import annotations

import math

ANALYZER_VERSION = "junction_analysis/v2"
STABILITY_FRAMES_KEY = "reacquire_stable_frames_min"
STABILITY_HOLD_KEY = "reacquire_stable_hold_s"
STABILITY_MAX_AGE_KEY = "reacquire_max_observation_age_s"
#: The raw start and handover times are recorded to 1 ms. A 1 ms allowance prevents a
#: rounding-only failure at an exact threshold; it does not relax the contract.
DURATION_ROUNDING_TOLERANCE_S = 0.001


def stability_contract(criteria: dict) -> tuple[dict | None, list[str]]:
    """Read the split stability contract from a criteria document.

    Returns (contract, missing_fields). A v1 criteria document that only has
    reacquire_hold_s is rejected explicitly: the old field mixed the two concepts and was
    never the driven value, so it cannot be interpreted as either one.
    """
    values = (criteria or {}).get("criteria", {})
    missing = []
    frames = values.get(STABILITY_FRAMES_KEY)
    hold = values.get(STABILITY_HOLD_KEY)
    max_age = values.get(STABILITY_MAX_AGE_KEY)
    if isinstance(frames, bool) or not isinstance(frames, int) or frames < 1:
        missing.append(STABILITY_FRAMES_KEY)
    if isinstance(hold, bool) or not isinstance(hold, (int, float)) or hold <= 0.0:
        missing.append(STABILITY_HOLD_KEY)
    if isinstance(max_age, bool) or not isinstance(max_age, (int, float)) or max_age <= 0.0:
        missing.append(STABILITY_MAX_AGE_KEY)
    if missing:
        if "reacquire_hold_s" in values:
            missing.append("legacy_reacquire_hold_s_present_but_ambiguous")
        return None, missing
    return {
        "frames_min": int(frames),
        "hold_s": float(hold),
        "max_age_s": float(max_age),
    }, []


def _number(value) -> bool:
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def evaluate_handover(rows: list[dict], event: dict, segment: dict,
                      contract: dict, plan_epoch: int) -> dict:
    """Reconstruct one visual handback and decide whether it satisfies the contract.

    The final uninterrupted run of accepted observations is selected backwards from the
    handover event. A reused frame, an invalid observation, a misaligned lane or a count reset
    breaks the run; the run that remains is the one the policy actually used.
    """
    result = {
        "connector_id": event.get("connector_id"),
        "exit_lane_id": event.get("exit_lane_id"),
        "status": "unverified",
        "reason": None,
        "frames_required": contract["frames_min"],
        "hold_required_s": contract["hold_s"],
        "frames_observed": event.get("stable_frames"),
        "duration_s": None,
        "stability_start_t": None,
        "handover_t": event.get("now_s"),
        "distinct_observation_times": None,
        "max_observation_age_s": None,
        "checks": {},
        "missing_fields": [],
    }
    if segment is None:
        result["reason"] = "handover_connector_not_in_plan"
        return result
    if not _number(event.get("now_s")):
        result["missing_fields"].append("handover.now_s")
    if (not isinstance(event.get("stable_frames"), int)
            or isinstance(event.get("stable_frames"), bool)
            or event.get("stable_frames") < 1):
        result["missing_fields"].append("handover.stable_frames")
    if result["missing_fields"]:
        result["reason"] = "missing_handover_evidence"
        return result

    handover_t = float(event["now_s"])
    frames_observed = int(event["stable_frames"])
    ordered = [row for row in rows
               if _number(row.get("t")) and float(row["t"]) <= handover_t + 1e-9]
    ordered.sort(key=lambda row: float(row["t"]))
    run: list[dict] = []
    for row in reversed(ordered):
        # A phase change ends the run. Filtering only LANE_REACQUIRE rows would splice two
        # junctions together and charge the first handback's hold to the second one. The
        # handover cycle itself may already have switched to ROAD_LANE_KEEP; allow that one
        # adjacent row, but never scan across a distant phase gap.
        if row.get("driving_phase") != "LANE_REACQUIRE":
            if run:
                break
            if handover_t - float(row["t"]) <= 0.2:
                continue
            break
        count = row.get("stability_count")
        accepted = (row.get("reacquire") or {}).get("accepted")
        if (accepted is True and isinstance(count, int)
                and not isinstance(count, bool) and count >= 1):
            run.append(row)
        else:
            break
    run.reverse()
    if not run:
        result["reason"] = "no_accepted_observation_run_before_handover"
        return result

    missing = set()
    ages = []
    for row in run:
        if not _number(row.get("perception_age_s")):
            missing.add("frames.perception_age_s")
        else:
            ages.append(float(row["perception_age_s"]))
        if not (_number(row.get("t")) and isinstance(row.get("stability_count"), int)):
            missing.add("frames.t_or_stability_count")
    if ages:
        result["max_observation_age_s"] = max(ages)
    if missing:
        result["missing_fields"] = sorted(missing)
        result["reason"] = "missing_stability_evidence"
        return result

    start_t = float(run[0]["t"])
    duration = handover_t - start_t
    last_count = int(run[-1]["stability_count"])
    observation_times = {round(float(row["t"]) - float(row["perception_age_s"]), 3)
                         for row in run}
    connector_ok = all(row.get("connector_id") == segment.get("connector_id")
                       for row in run)
    exit_ok = all(row.get("exit_lane_id") == segment.get("exit_lane_id") for row in run)
    epoch_ok = all(row.get("route_epoch") == plan_epoch for row in run)
    identity_ok = (connector_ok and exit_ok and epoch_ok
                   and event.get("connector_id") == segment.get("connector_id")
                   and event.get("exit_lane_id") == segment.get("exit_lane_id"))
    alignment_ok = all((row.get("reacquire") or {}).get("accepted") is True
                       and (row.get("reacquire") or {}).get("reason") == "aligned"
                       for row in run)
    freshness_ok = all(0.0 <= age <= contract["max_age_s"] for age in ages)
    count_consistent = frames_observed == last_count
    frames_ok = (frames_observed >= contract["frames_min"]
                 and last_count >= contract["frames_min"] and count_consistent)
    duration_ok = duration >= contract["hold_s"] - DURATION_ROUNDING_TOLERANCE_S
    observation_times_ok = len(observation_times) >= contract["frames_min"]

    checks = {
        "frames_ok": frames_ok,
        "duration_ok": duration_ok,
        "freshness_ok": freshness_ok,
        "alignment_ok": alignment_ok,
        "identity_ok": identity_ok,
        "count_consistent": count_consistent,
        "observation_times_ok": observation_times_ok,
    }
    verified = all(checks.values())
    result.update({
        "frames_observed": frames_observed,
        "frames_from_counter": last_count,
        "duration_s": round(duration, 4),
        "stability_start_t": round(start_t, 4),
        "distinct_observation_times": len(observation_times),
        "checks": checks,
        "status": "verified" if verified else "failed",
        "reason": "verified" if verified else
        ",".join(key for key, value in checks.items() if not value),
    })
    return result


def evaluate_scenario_handovers(rows: list[dict], events: list[dict], plan: dict,
                                criteria: dict) -> dict:
    """Evaluate every successful handback of a run; expected-stop scenarios are N/A.

    A failure or operator-STOP run does not require a visual handback. It is recorded as
    not_applicable and is never turned into a pass by an empty list.
    """
    scenario = plan.get("scenario")
    contract, missing = stability_contract(criteria)
    segments = {segment["connector_id"]: segment
                for segment in plan.get("segments", [])}
    handovers = [event for event in events if event.get("event") == "handover_to_vision"]
    if scenario in ("reacquire_failure", "stop"):
        return {
            "status": "not_applicable",
            "reason": "expected stop; no successful visual handback is required",
            "contract": contract,
            "missing_fields": missing,
            "handovers": [],
        }
    if contract is None:
        return {
            "status": "unverified",
            "reason": "criteria do not define the split stability contract",
            "contract": None,
            "missing_fields": missing,
            "handovers": [],
        }
    records = []
    for event in handovers:
        segment = segments.get(event.get("connector_id"))
        records.append(evaluate_handover(rows, event, segment, contract,
                                         int(plan.get("route_epoch", 0))))
    if not records:
        return {
            "status": "failed",
            "reason": "success scenario has no visual handback",
            "contract": contract,
            "missing_fields": [],
            "handovers": [],
        }
    if len(records) != len(segments):
        status = "failed"
        reason = f"handbacks {len(records)} != planned connectors {len(segments)}"
    elif any(record["status"] == "unverified" for record in records):
        status = "unverified"
        reason = "a handback lacks required stability evidence"
    elif any(record["status"] == "failed" for record in records):
        status = "failed"
        reason = "a handback does not meet the frames/time contract"
    else:
        status = "verified"
        reason = "all handbacks meet the frames/time contract"
    return {
        "status": status,
        "reason": reason,
        "contract": contract,
        "missing_fields": [],
        "handovers": records,
    }
