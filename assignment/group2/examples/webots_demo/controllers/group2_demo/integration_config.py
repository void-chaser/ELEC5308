"""Explicit, opt-in integration channels for the Issue #49 item-5 modes.

The road-only and junction validation modes are deliberately isolated by default:
they build the lane model and nothing else, never read a detection, a traffic
light or the LiDAR, and therefore cannot exercise the obstacle or traffic-light
decision paths. Issue #49 item 5 restores those paths, but only through an
explicit, separately switchable configuration. Nothing here is enabled by a mode
argument alone, and nothing here turns on `navigation_guidance`:

* the path strategy stays the accepted road-only / junction policy;
* object perception, the LiDAR and the traffic-light channel are three
  independent switches;
* every switch must be "0" or "1"; an unknown value is refused, never defaulted;
* the LiDAR needs the object channel, and sign recognition needs the object
  detector because it classifies the detector's sign boxes;
* traffic lights need the object *detector* for lamp boxes, but they do not
  enable the planner's obstacle decision. When only the light channel is on,
  the detector still runs to produce boxes and the consumer strip in the demo
  removes the detections before Planning, so an unrelated vehicle can never be
  turned into an obstacle by a light test.

The module is pure Python (no Webots import) so a start refusal, the switch
semantics and the planner wiring can be unit-tested and hashed into a run
record.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, replace

#: Environment switches. Each one is independent; "1" enables, "0" or absent disables.
OBJECTS_ENV = "GROUP2_INTEGRATION_OBJECTS"
LIDAR_ENV = "GROUP2_INTEGRATION_LIDAR"
LIGHTS_ENV = "GROUP2_INTEGRATION_LIGHTS"
SIGNS_ENV = "GROUP2_INTEGRATION_SIGNS"

ALL_ENVS = (OBJECTS_ENV, LIDAR_ENV, LIGHTS_ENV, SIGNS_ENV)

#: The switches only extend an already-authorised path strategy. They never select one.
REQUIRED_PATH_MODES = ("road_only_test", "junction_test", "vision_navigation")

#: Recorded in every run manifest so a run can prove which channels were built.
SCHEMA = "issue49_integration_channels/v1"


class IntegrationConfigError(ValueError):
    """Raised when an integration switch is invalid or needs another channel."""


def parse_flag(environ, name: str) -> bool:
    """Read one switch strictly: absent or "0" is off, "1" is on, anything else raises."""
    raw = environ.get(name)
    if raw is None:
        return False
    text = str(raw).strip()
    if text not in ("0", "1"):
        raise IntegrationConfigError(f"{name} must be 0 or 1, got {raw!r}")
    return text == "1"


@dataclass(frozen=True)
class IntegrationChannels:
    """One run's explicitly requested channels.

    `objects` is the planner's obstacle channel. `traffic_lights` builds the
    detector (for lamp boxes) and the traffic-light processor plus the map
    matcher, but leaves obstacle decisions untouched. `signs` adds the existing
    GTSRB sign classifier on the detector's sign boxes; it is a separate switch
    because it loads a second model and is not exercised by the item-5 matrix.
    `lidar` adds the ego's planar LiDAR and its fusion into the obstacle channel.
    """

    objects: bool = False
    lidar: bool = False
    traffic_lights: bool = False
    signs: bool = False

    @property
    def enabled(self) -> bool:
        """True when at least one optional channel was requested."""
        return self.objects or self.lidar or self.traffic_lights or self.signs

    @property
    def builds_object_detector(self) -> bool:
        """The detector is needed by every optional channel (boxes for lamps/signs)."""
        return self.objects or self.traffic_lights or self.signs

    @property
    def obstacle_decisions(self) -> bool:
        """Only the object switch lets detections reach the planner's obstacle rule."""
        return self.objects

    def as_record(self) -> dict:
        """JSON-safe record for the run manifest and the per-cycle trace."""
        return {
            "schema": SCHEMA,
            "objects": bool(self.objects),
            "lidar": bool(self.lidar),
            "traffic_lights": bool(self.traffic_lights),
            "signs": bool(self.signs),
            "enabled": bool(self.enabled),
            "builds_object_detector": bool(self.builds_object_detector),
            "obstacle_decisions": bool(self.obstacle_decisions),
            "path_mode": "unchanged",  # the switch never selects navigation_guidance
        }


def consume_perception(result, channels: IntegrationChannels):
    """Return the perception result Planning may see, plus the evidence counts.

    When the object channel is off, detections are removed here -- the single
    consumer boundary before Planning -- so a traffic-light-only run cannot turn
    an unrelated detections into an obstacle. A reused camera result keeps its
    timestamp and freshness untouched; only the detections tuple changes.
    """
    raw = len(getattr(result, "detections", ()) or ())
    counts = {
        "raw_detections": raw,
        "consumed_detections": raw,
        "detections_stripped": False,
    }
    if channels.enabled and not channels.objects:
        counts["consumed_detections"] = 0
        counts["detections_stripped"] = True
        return replace(result, detections=(), hazard_detections=None), counts
    return result, counts


def resolve(environ=None, *, road_only: bool, junction: bool,
            vision_navigation: bool = False) -> IntegrationChannels:
    """Decide the optional channels for this start-up.

    Raises IntegrationConfigError instead of guessing: an invalid switch value,
    an integration request outside the two accepted path modes, a LiDAR or sign
    request without the object detector, or a light request without the object
    detector (lamps are detected as objects) all refuse to start.
    """
    environ = os.environ if environ is None else environ
    channels = IntegrationChannels(
        objects=parse_flag(environ, OBJECTS_ENV),
        lidar=parse_flag(environ, LIDAR_ENV),
        traffic_lights=parse_flag(environ, LIGHTS_ENV),
        signs=parse_flag(environ, SIGNS_ENV),
    )
    if not channels.enabled:
        return channels
    if not (road_only or junction or vision_navigation):
        raise IntegrationConfigError(
            "integration channels require one of " + " or ".join(REQUIRED_PATH_MODES)
            + "; navigation_guidance is never extended by them")
    if channels.lidar and not channels.objects:
        raise IntegrationConfigError(
            f"{LIDAR_ENV}=1 needs {OBJECTS_ENV}=1: the LiDAR is fused into the obstacle rule")
    if channels.signs and not channels.objects:
        raise IntegrationConfigError(
            f"{SIGNS_ENV}=1 needs {OBJECTS_ENV}=1: signs are classified from detector boxes")
    # The traffic-light switch builds the detector for lamp boxes itself. It does
    # NOT enable the obstacle decision: consume_perception removes the detections
    # before Planning unless the object switch is also on.
    return channels

