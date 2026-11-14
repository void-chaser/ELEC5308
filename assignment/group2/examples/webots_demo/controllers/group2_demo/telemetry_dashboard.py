"""Presentation-only telemetry renderer; no vehicle control or map dependencies."""
from __future__ import annotations

import cv2
import numpy as np

#: Human labels for the speed-control reason tokens (see speed_control.py).
REASON_LABELS = {
    "road_speed_limit": "Road limit",
    "vision_safety_cap": "Vision safety cap",
    "traffic_signal": "Signal / sign slow-down",
    "red_light_wait": "Red light wait",
    "stop_sign": "STOP sign",
    "obstacle": "Obstacle",
    "curvature": "Curve",
    "route_end": "Route end",
    "junction_action": "Junction action",
    "stopped": "Holding",
    "cruise": "Cruise",
}


def draw_telemetry(*, frame_id, lane_confidence, waypoint_count,
                   detection_count, nearest_object_distance, target_speed,
                   speed, steering, throttle, brake, traffic_conditions=(),
                   road_limit_kmh=None, limit_reason=None,
                   width=460, height=620):
    panel = np.full((height, width, 3), (25, 30, 38), np.uint8)
    font = cv2.FONT_HERSHEY_SIMPLEX
    white = (246, 248, 251)
    muted = (173, 182, 196)
    accent = (255, 200, 67)
    green = (106, 230, 140)

    def text(value, x, y, scale=.5, color=white, thickness=1):
        cv2.putText(panel, str(value), (x, y), font, scale, color, thickness, cv2.LINE_AA)

    cv2.rectangle(panel, (0, 0), (width, 78), (38, 46, 58), -1)
    text("GROUP 2  /  AUTONOMY", 20, 34, .74, white, 2)
    text("LIVE VEHICLE TELEMETRY", 22, 60, .43, muted)
    cv2.rectangle(panel, (14, 93), (width - 14, 262), (43, 53, 65), -1)
    middle = width // 2
    cv2.line(panel, (middle, 111), (middle, 247), (83, 91, 102), 1)
    text("CURRENT SPEED", 24, 124, .43, muted)
    text("TARGET SPEED", middle + 13, 124, .43, muted)
    # Large values in km/h; conversion is strictly presentation-only.
    text(f"{max(0., float(speed) * 3.6):.1f}", 22, 204, 1.55, white, 3)
    text(f"{max(0., float(target_speed) * 3.6):.1f}", middle + 11, 204, 1.55, accent, 3)
    text("km/h", 25, 239, .58, muted)
    text("km/h", middle + 14, 239, .58, muted)

    if brake > .05:
        state, color = "BRAKING", (60, 150, 255)
    elif target_speed <= .01:
        state, color = "SAFE STOP", (92, 92, 255)
    else:
        state, color = "AUTONOMY ACTIVE", green
    cv2.circle(panel, (29, 294), 6, color, -1, cv2.LINE_AA)
    text(state, 44, 301, .62, color, 2)

    nearest = "N/A" if nearest_object_distance is None else f"{nearest_object_distance:.1f} m"
    conditions = [f"{c.condition_type}:{c.state}" for c in traffic_conditions]
    signal = ", ".join(conditions[:1]) or "None"
    if len(conditions) > 1:
        signal += f" +{len(conditions) - 1}"
    if len(signal) > 28:
        signal = signal[:25] + "..."
    # Only the confirmed road limit and the binding reason: the operator sees the same
    # numbers the planner applied, not every debug field.
    road = "N/A" if road_limit_kmh is None else f"{road_limit_kmh:.0f} km/h"
    reason = REASON_LABELS.get(limit_reason, limit_reason or "None")
    rows = [
        ("Road limit", road),
        ("Limit reason", reason),
        ("Lane confidence", f"{lane_confidence:.2f}"),
        ("Waypoints / Objects", f"{waypoint_count} / {detection_count}"),
        ("Nearest object", nearest),
        ("Traffic signals", signal),
        ("Steering", f"{steering:+.3f}"),
        ("Throttle / Brake", f"{throttle:.2f} / {brake:.2f}"),
        ("Frame", str(frame_id)),
    ]
    for i, (name, value) in enumerate(rows):
        y = 335 + 29*i
        text(name, 21, y, .45, muted)
        text(value, 204, y, .45, white)
        if i != len(rows)-1:
            cv2.line(panel, (20, y+10), (width-20, y+10), (54, 62, 72), 1)
    return panel
