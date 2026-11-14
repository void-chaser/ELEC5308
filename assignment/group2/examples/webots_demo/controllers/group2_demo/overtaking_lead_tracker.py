"""Conservative same-lane lead tracker for Webots overtaking diagnostics.

A track is accepted only with fresh, visible, metric ground geometry and a
narrow lateral corridor. Speed is an estimate, not a lane-change authorization.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class LeadEstimate:
    lead_id: str
    distance_m: float
    speed_mps: float | None
    timestamp_s: float


class OvertakingLeadTracker:
    def __init__(self, *, corridor_half_width_m: float = 1.0,
                 max_age_s: float = 0.25, max_track_gap_s: float = 0.8):
        self.corridor_half_width_m = corridor_half_width_m
        self.max_age_s = max_age_s
        self.max_track_gap_s = max_track_gap_s
        self._history: dict[str, tuple[float, float, float]] = {}

    def update(self, detections, *, now_s: float, ego_speed_mps: float) -> LeadEstimate | None:
        if not (math.isfinite(now_s) and math.isfinite(ego_speed_mps)):
            self._history.clear()
            return None
        candidates = []
        for detection in detections:
            if getattr(detection, "class_name", "").lower() not in (
                "car", "truck", "bus", "motorcycle", "motorbike"
            ):
                continue
            track_id = getattr(detection, "tracking_id", None)
            distance = getattr(detection, "distance_m", None)
            lateral = getattr(detection, "lateral_bounds_m", None)
            observed = getattr(detection, "observed_at", None)
            if (track_id is None or isinstance(track_id, bool)
                    or not isinstance(track_id, (str, int))
                    or not isinstance(distance, (int, float))
                    or not math.isfinite(distance) or distance <= 0
                    or not isinstance(observed, (int, float))
                    or not math.isfinite(observed)
                    or not 0 <= now_s - observed <= self.max_age_s
                    or not getattr(detection, "is_fresh", False)
                    or getattr(detection, "ground_contact_visible", None) is not True
                    or lateral is None or len(lateral) != 2
                    or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in lateral)
                    or lateral[0] > lateral[1]
                    or lateral[0] < -self.corridor_half_width_m
                    or lateral[1] > self.corridor_half_width_m):
                continue
            candidates.append((float(distance), str(track_id), float(observed)))
        if not candidates:
            return None
        distance, track_id, observed = min(candidates)
        speed = None
        previous = self._history.get(track_id)
        if previous is not None:
            old_time, old_distance, old_ego_speed = previous
            dt = observed - old_time
            if 0.03 <= dt <= self.max_track_gap_s:
                # Range-rate + average ego velocity approximates lead ground speed.
                estimate = (distance - old_distance) / dt + (ego_speed_mps + old_ego_speed) / 2
                if math.isfinite(estimate) and -2.0 <= estimate <= 55.0:
                    speed = max(0.0, estimate)
        if previous is None or observed > previous[0]:
            self._history[track_id] = (observed, distance, float(ego_speed_mps))
        # Avoid unbounded growth if tracker IDs are recycled.
        self._history = {key: val for key, val in self._history.items()
                         if now_s - val[0] <= 3.0}
        return LeadEstimate(track_id, distance, speed, observed)
