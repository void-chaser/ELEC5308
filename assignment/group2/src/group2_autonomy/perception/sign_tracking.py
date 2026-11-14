"""Lightweight one-to-one IoU sign association and recent-window confirmation."""

from collections import Counter, deque
from dataclasses import dataclass, replace

from group2_autonomy.core.types import TrafficCondition


@dataclass
class _Track:
    condition: TrafficCondition
    history: deque[TrafficCondition]
    missed: int = 0
    stable: TrafficCondition | None = None
    safety_remaining: int = 0


class TrafficSignTracker:
    """Emit unknown_sign until a label has multiple consistent observations.

    Confirmed labels persist through contradictory/unknown observations. STOP
    and no-entry trigger immediately, but release after safety_hold_updates fresh
    observations without confident safety evidence (including unknowns).
    Missing frames do not emit stale signs; planner speed-limit memory handles
    persistence. reset() must be called at episode boundaries.
    """

    def __init__(
        self,
        *,
        window_size: int = 5,
        min_observations: int = 3,
        majority_ratio: float = 0.6,
        min_confidence: float = 0.6,
        iou_threshold: float = 0.2,
        max_missed_frames: int = 2,
        unknown_condition_type: str = "unknown_sign",
        safety_hold_updates: int = 3,
    ) -> None:
        for value in (window_size, min_observations, max_missed_frames):
            if isinstance(value, bool) or not isinstance(value, int) or value < 0:
                raise ValueError("frame counts must be non-negative integers")
        if not 2 <= min_observations <= window_size:
            raise ValueError("require 2 <= min_observations <= window_size")
        if not 0.5 < majority_ratio <= 1:
            raise ValueError("majority_ratio must exceed 0.5 and be at most one")
        if not 0 <= min_confidence <= 1 or not 0 < iou_threshold <= 1:
            raise ValueError("invalid confidence or IoU threshold")
        if (
            isinstance(safety_hold_updates, bool)
            or not isinstance(safety_hold_updates, int)
            or safety_hold_updates < 1
        ):
            raise ValueError("safety_hold_updates must be a positive integer")
        self.safety_hold_updates = safety_hold_updates
        self.unknown_condition_type = unknown_condition_type
        self.window_size = window_size
        self.min_observations = min_observations
        self.majority_ratio = majority_ratio
        self.min_confidence = min_confidence
        self.iou_threshold = iou_threshold
        self.max_missed_frames = max_missed_frames
        self._tracks: dict[int, _Track] = {}
        self._next_id = 0
        self.last_match_ids: tuple[int, ...] = ()

    def reset(self) -> None:
        self._tracks.clear()
        self._next_id = 0
        self.last_match_ids = ()

    @staticmethod
    def _iou(a, b):
        if a is None or b is None:
            return 0.0
        intersection = max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(
            0, min(a[3], b[3]) - max(a[1], b[1])
        )
        union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - intersection
        return intersection / union if union > 0 else 0.0

    def update(self, conditions: tuple[TrafficCondition, ...]) -> tuple[TrafficCondition, ...]:
        for track in self._tracks.values():
            track.missed += 1
        pairs = sorted(
            (
                (self._iou(condition.bounding_box, track.condition.bounding_box), i, key)
                for i, condition in enumerate(conditions)
                for key, track in self._tracks.items()
            ),
            reverse=True,
        )
        matches = {}
        used = set()
        for score, i, key in pairs:
            if score >= self.iou_threshold and i not in matches and key not in used:
                matches[i] = key
                used.add(key)
        output = []
        output_ids: list[int] = []
        for i, condition in enumerate(conditions):
            key = matches.get(i)
            if key is None:
                key = self._next_id
                self._next_id += 1
                self._tracks[key] = _Track(condition, deque(maxlen=self.window_size))
            track = self._tracks[key]
            output_ids.append(key)
            track.condition = condition
            track.missed = 0
            track.history.append(condition)
            votes = Counter(
                (c.condition_type, c.state)
                for c in track.history
                if c.condition_type not in {"unknown_sign", "stop_sign", "no_entry"}
                and c.state != "unknown"
                and c.confidence >= self.min_confidence
            )
            result = replace(condition, condition_type=self.unknown_condition_type, state="unknown")
            safety = condition.condition_type in {"stop_sign", "no_entry"}
            if (
                safety
                and condition.state == "active"
                and condition.confidence >= self.min_confidence
            ):
                track.stable = condition
                track.safety_remaining = self.safety_hold_updates
            elif track.safety_remaining > 0:
                track.safety_remaining -= 1
                if track.safety_remaining == 0:
                    track.stable = None
            safety_latched = track.stable is not None and track.stable.condition_type in {
                "stop_sign",
                "no_entry",
            }
            if votes and not safety_latched:
                label, count = votes.most_common(1)[0]
                confidence = (
                    sum(
                        c.confidence
                        for c in track.history
                        if (c.condition_type, c.state) == label
                        and c.confidence >= self.min_confidence
                    )
                    / count
                )
                if (
                    count >= self.min_observations
                    and count / len(track.history) >= self.majority_ratio
                    and confidence >= self.min_confidence
                ):
                    track.stable = replace(
                        condition, condition_type=label[0], state=label[1], confidence=confidence
                    )
            if track.stable is not None:
                # Keep the current geometry/distance; only the classification is remembered.
                result = replace(
                    condition,
                    condition_type=track.stable.condition_type,
                    state=track.stable.state,
                    confidence=track.stable.confidence,
                )
            # Identity of the physical sign this observation belongs to.  The planner
            # uses it so a raise cannot be assembled from two different signs, and so a
            # label that flipped on one sign is visible as one ambiguous track.
            result = replace(result, sign_track_id=key)
            output.append(result)
        self._tracks = {
            key: track
            for key, track in self._tracks.items()
            if track.missed <= self.max_missed_frames
        }
        self.last_match_ids = tuple(output_ids)
        return tuple(output)
