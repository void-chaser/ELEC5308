"""Explain the speed the controller actually receives.

This module is presentation and evidence only: it never writes a target and never
feeds a control decision.  It turns one cycle's planner records into

* the confirmed road limit (from a real speed-limit observation) and its unit;
* the pending raise, if an increase is still being confirmed;
* every cap that took part in the minimum;
* the final target and the actual speed;
* the single binding reason, using stable tokens a log reader can group by.

The target the controller receives is the planner's final target, so the
explanation is derived from that same number, not from the recognition result.
"""
from __future__ import annotations

import math

#: Tokens returned in primary_reason.  They are stable evidence identifiers.
STOPPED = "stopped"
RED_LIGHT = "red_light_wait"
STOP_SIGN = "stop_sign"
OBSTACLE = "obstacle"
TRAFFIC_SIGNAL = "traffic_signal"
ROAD_LIMIT = "road_speed_limit"
CURVATURE = "curvature"
VISION = "vision_safety_cap"
JUNCTION = "junction_action"
ROUTE_END = "route_end"
CRUISE = "cruise"

#: Two caps closer than this cannot be told apart from the rounded record.
_TOLERANCE_MPS = 0.02


def _finite(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _candidates(sources, boundary, stop, junction_cap_mps=None):
    """Every cap that could be the binding one, as (token, mps) pairs."""
    candidates = [(JUNCTION, _finite(junction_cap_mps))]
    candidates = [item for item in candidates if item[1] is not None]
    active = _finite(sources.get("active_road_speed_limit_mps"))
    traffic = _finite(sources.get("traffic_mps"))
    candidates.append((ROAD_LIMIT, active))
    # The planner's traffic cap is the minimum of the confirmed road limit, a STOP
    # slow-down and a pedestrian crossing.  It is only a *signal* cap when it is lower
    # than the road limit; otherwise the road limit is the honest name.
    cruise = _finite(sources.get("cruise_mps"))
    if (traffic is not None
            and (active is None or traffic < active - _TOLERANCE_MPS)
            and (cruise is None or traffic < cruise - _TOLERANCE_MPS)):
        candidates.append((TRAFFIC_SIGNAL, traffic))
    candidates.append((CURVATURE, _finite(sources.get("curvature_mps"))))
    candidates.append((OBSTACLE, _finite(sources.get("obstacles_mps"))))
    candidates.append((CRUISE, _finite(sources.get("cruise_mps"))))
    candidates.append((VISION, _finite(stop.get("vision_target_mps"))))
    reason = str(boundary.get("reason") or "")
    if reason and reason not in ("route_end_clear", "boundary_not_configured"):
        candidates.append((ROUTE_END, _finite(boundary.get("boundary_cap_mps"))))
    return [(name, value) for name, value in candidates
            if value is not None and value >= 0.0]


def summary(*, sources, boundary, stop, final_target_mps, actual_speed_mps,
            stop_reason=None, junction_cap_mps=None):
    """Return the one-cycle speed-control record (plain JSON-safe values)."""
    sources = dict(sources or {})
    boundary = dict(boundary or {})
    stop = dict(stop or {})
    final = _finite(final_target_mps)
    actual = _finite(actual_speed_mps)
    active = _finite(sources.get("active_road_speed_limit_mps"))
    pending = _finite(sources.get("pending_speed_limit_mps"))
    record = {
        "confirmed_road_limit_mps": active,
        "confirmed_road_limit_kmh": (None if active is None else round(active * 3.6)),
        "pending_raise_mps": pending,
        "pending_raise_kmh": (None if pending is None else round(pending * 3.6)),
        "pending_since_s": _finite(sources.get("pending_speed_limit_since_s")),
        "cruise_mps": _finite(sources.get("cruise_mps")),
        "curvature_mps": _finite(sources.get("curvature_mps")),
        "obstacle_mps": _finite(sources.get("obstacles_mps")),
        "traffic_mps": _finite(sources.get("traffic_mps")),
        "vision_cap_mps": _finite(stop.get("vision_target_mps")),
        "usable_forward_m": _finite(stop.get("usable_forward_m")),
        "planner_target_mps": _finite(boundary.get("planner_target_mps")),
        "boundary_cap_mps": _finite(boundary.get("boundary_cap_mps")),
        "boundary_reason": boundary.get("reason"),
        "junction_cap_mps": _finite(junction_cap_mps),
        "final_target_mps": final,
        "actual_speed_mps": actual,
        "red_light_latched": bool(sources.get("red_light_latched")),
        "stop_sign_latched": bool(sources.get("stop_sign_latched")),
        "primary_reason": None,
        "primary_limit_mps": None,
        "above_road_limit": (None if active is None or final is None
                             else bool(final > active + _TOLERANCE_MPS)),
    }
    if final is None:
        return record
    if final <= 0.01:
        if record["red_light_latched"]:
            record["primary_reason"] = RED_LIGHT
        elif record["stop_sign_latched"]:
            record["primary_reason"] = STOP_SIGN
        else:
            record["primary_reason"] = STOPPED
            record["stop_reason"] = stop_reason
        record["primary_limit_mps"] = 0.0
        return record
    if (record["obstacle_mps"] is not None
            and record["obstacle_mps"] <= final + _TOLERANCE_MPS
            and record["obstacle_mps"] < (record["cruise_mps"] or float("inf"))):
        record["primary_reason"] = OBSTACLE
        record["primary_limit_mps"] = record["obstacle_mps"]
        return record
    candidates = _candidates(sources, boundary, stop, junction_cap_mps)
    # The binding cap is the smallest one that is still at least the final target;
    # a cap below the target would mean the planner ignored it.
    binding = [item for item in candidates if item[1] <= final + _TOLERANCE_MPS]
    if not binding:
        record["primary_reason"] = CRUISE
        record["primary_limit_mps"] = record["cruise_mps"]
        return record
    preferred = (RED_LIGHT, TRAFFIC_SIGNAL, ROAD_LIMIT, JUNCTION, VISION,
                 ROUTE_END, OBSTACLE, CURVATURE, CRUISE)
    binding.sort(key=lambda item: (
        round(item[1], 2),
        preferred.index(item[0]) if item[0] in preferred else len(preferred)))
    reason, value = binding[0]
    cruise = record["cruise_mps"]
    if cruise is not None and value >= cruise - _TOLERANCE_MPS:
        # A cap that equals cruise is not the reason the car is at cruise.
        reason, value = CRUISE, cruise
    record["primary_reason"] = reason
    record["primary_limit_mps"] = value
    return record
