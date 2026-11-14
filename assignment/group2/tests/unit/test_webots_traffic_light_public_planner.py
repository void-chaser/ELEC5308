"""Public Planner regression for ambiguous-red and aliased-green release.

The traffic-condition objects model a tracker emitting fresh lamp detections;
they pass through the real city matcher before public BasicPlanner.plan().
The aliased-green case deliberately simulates a false map-verified ID to
exercise the Planner's independent safety boundary.
"""

import math
from dataclasses import replace

import numpy as np
import pytest
from examples.webots_demo.controllers.group2_demo.traffic_light_map import (
    LAMP_HEIGHTS_M,
    CityTrafficLightMatcher,
)

from group2_autonomy.core import ImageFrame, PerceptionResult, TrafficCondition, VehicleState
from group2_autonomy.planning.basic_planner import BasicPlanner

FOV = 1.0
W, H = 320, 180
CAMERA = {
    "projection_model": "perspective",
    "camera_height_m": 1.7178,
    "camera_pitch_rad": 0.0,
    "camera_forward_offset_m": 1.72,
    "horizontal_fov_rad": FOV,
    "vertical_fov_rad": 2 * math.atan((H / W) * math.tan(FOV / 2)),
}
FRAME = ImageFrame(
    image=np.zeros((H, W, 3), dtype=np.uint8),
    timestamp=1.0, frame_id=1, camera_info=CAMERA,
)


def ego(*, x, y, heading):
    return VehicleState(speed_mps=10.0, position=(x, y), heading_rad=heading,
                        yaw_rate_rad_s=0.0, timestamp=1.0)


def signal(site, colour, state):
    hx, hy = math.cos(state.heading_rad), math.sin(state.heading_rad)
    dx, dy = site["pole"][0] - state.position[0], site["pole"][1] - state.position[1]
    forward = dx * hx + dy * hy - 1.72
    lateral = -dx * hy + dy * hx
    fx = W / (2 * math.tan(FOV / 2))
    fy = H / (2 * math.tan(CAMERA["vertical_fov_rad"] / 2))
    px = W / 2 - fx * lateral / forward
    py = H / 2 - fy * (LAMP_HEIGHTS_M[colour] - 1.7178) / forward
    return TrafficCondition(
        "traffic_light", colour, 0.9, distance_m=3.0,
        bounding_box=(px - 4, py - 6, px + 4, py + 6),
        signal_track_id=25,
    )


def test_identityless_red_cannot_be_released_by_aliased_cross_green():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    west = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    south = next(s for s in matcher.sites if s["name"] == "TL_B3_S")
    # World-derived B3_W head geometry: at this pose a small +x, +y
    # displacement is genuinely ambiguous across the nearby map signals.
    state = ego(x=-217.0, y=13.53119, heading=0.0)

    def observe(raw, timestamp):
        current = replace(state, timestamp=timestamp)
        frame = replace(FRAME, timestamp=timestamp)
        perceived = matcher.apply(
            current,
            frame,
            PerceptionResult(timestamp=timestamp, traffic_conditions=(raw,)),
        )
        return current, perceived

    initial = signal(west, "red", state)
    x1, y1, x2, y2 = initial.bounding_box
    ambiguous = replace(
        initial,
        bounding_box=(x1 + 2.0, y1 + 10.0, x2 + 2.0, y2 + 10.0),
    )
    current, perception = observe(ambiguous, 1.0)
    detected_red, = perception.traffic_conditions
    assert detected_red.state == "red"
    assert not detected_red.signal_map_verified
    assert detected_red.signal_track_id is None
    planner.plan(current, perception)
    assert planner._red_light_world_position is not None
    braking = planner.last_speed_limit_sources["traffic_mps"]
    assert braking < 10.0

    # A crossing GREEN is not sufficient to clear the red. In particular,
    # even if a tracker/matcher aliases it to the ego map ID, the Planner
    # cannot infer the identity of the earlier ambiguous red from distance.
    crossing = signal(south, "green", state)
    current, perception = observe(crossing, 1.1)
    planner.plan(current, perception)
    assert planner.last_red_light_release is None
    assert planner._red_light_world_position is not None

    # A deceptive downstream input with the correct map ID and stop-line
    # distance must still be rejected when the cached red had no identity.
    fake_green = replace(
        perception.traffic_conditions[0],
        state="green", distance_m=detected_red.distance_m,
        signal_track_id=west["id"], signal_map_verified=True,
        is_fresh=True,
    )
    current = replace(state, timestamp=1.2)
    forged = PerceptionResult(timestamp=1.2, traffic_conditions=(fake_green,))
    planner.plan(current, forged)
    assert planner.last_red_light_release is None
    assert planner._red_light_world_position is not None
    assert planner.last_speed_limit_sources["traffic_mps"] <= braking


def test_verified_same_map_signal_red_green_releases_through_public_plan():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    west = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    state = ego(x=-205.0, y=13.53119, heading=0.0)

    for timestamp, colour in ((1.0, "red"), (1.1, "green")):
        current = replace(state, timestamp=timestamp)
        frame = replace(FRAME, timestamp=timestamp)
        perception = matcher.apply(
            current, frame,
            PerceptionResult(
                timestamp=timestamp,
                traffic_conditions=(signal(west, colour, current),),
            ),
        )
        (observed,) = perception.traffic_conditions
        assert observed.signal_map_verified
        assert observed.signal_track_id == west["id"]
        planner.plan(current, perception)
        if colour == "red":
            assert planner._red_light_world_position is not None
            assert planner.last_speed_limit_sources["traffic_mps"] < 10.0
        else:
            assert planner._red_light_world_position is None
            assert planner.last_red_light_release["reason"] == (
                "map_verified_same_signal_green"
            )
            assert planner.last_speed_limit_sources["traffic_mps"] == pytest.approx(10.0)



def test_reviewer_b3_n_cross_e_green_alias_cannot_release_public_planner():
    """Reviewer P1: a 32x36 cross-road GREEN can overlap ego's lamp pixel.

    This checks the real matcher output, even if it incorrectly assigns the
    crossing detection the ego map ID, then uses public BasicPlanner.plan().
    """
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    north = next(site for site in matcher.sites if site["name"] == "TL_B3_N")
    east = next(site for site in matcher.sites if site["name"] == "TL_B3_E")
    # The north inbound stop line is 20 m ahead of the vehicle origin.
    stop_x, stop_y = north["stop"]
    state = ego(x=stop_x, y=stop_y + 20.0, heading=-math.pi / 2)

    def matched(raw, timestamp):
        current = replace(state, timestamp=timestamp)
        frame = replace(FRAME, timestamp=timestamp)
        output = matcher.apply(
            current, frame,
            PerceptionResult(timestamp=timestamp, traffic_conditions=(raw,)),
        )
        return current, output

    # Start with an ambiguity-constrained RED. Its stopping distance is
    # physical, but its map identity is deliberately not established.
    raw_red = signal(north, "red", state)
    observed_red = replace(
        raw_red, signal_track_id=None, signal_map_verified=False,
        distance_m=20.0,
    )
    # Feed the conservative fallback output through the public interface.
    current = replace(state, timestamp=1.0)
    planner.plan(current, PerceptionResult(
        timestamp=1.0, traffic_conditions=(observed_red,),
    ))
    assert planner._red_light_world_position is not None
    assert planner._red_light_signal_track_id is None
    cap = planner.last_speed_limit_sources["traffic_mps"]
    assert cap < 10.0

    # Compute the actual cross signal projection, then reproduce the
    # reviewer's 32x36 detection box and (-12.66,-3.78) pixel drift.
    cross = signal(east, "green", state)
    x1, y1, x2, y2 = cross.bounding_box
    cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
    aliased = replace(cross, bounding_box=(
        cx - 16.0 - 12.66, cy - 18.0 - 3.78,
        cx + 16.0 - 12.66, cy + 18.0 - 3.78,
    ))
    current, output = matched(aliased, 1.1)
    (mapped_green,) = output.traffic_conditions
    # Even if the large box overlaps the ego green lamp, a green cannot
    # authenticate an earlier identityless red by scalar stop-line distance.
    planner.plan(current, output)
    assert planner.last_red_light_release is None
    assert planner._red_light_world_position is not None
    assert planner.last_speed_limit_sources["traffic_mps"] <= cap
    assert mapped_green.state in {"green", "unknown"}




def test_identityless_red_recovers_after_sustained_same_site_verified_green():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    west = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    moving = ego(x=-217.0, y=13.53119, heading=0.0)
    red = signal(west, "red", moving)
    x1, y1, x2, y2 = red.bounding_box
    ambiguous = replace(
        red, bounding_box=(x1 + 2, y1 + 10, x2 + 2, y2 + 10)
    )
    red_perception = matcher.apply(
        moving, FRAME,
        PerceptionResult(timestamp=1.0, traffic_conditions=(ambiguous,)),
    )
    assert red_perception.traffic_conditions[0].signal_track_id is None
    assert red_perception.traffic_conditions[0].signal_candidate_id == west["id"]
    planner.plan(moving, red_perception)
    assert planner._red_light_world_position is not None

    stationary = replace(moving, position=(-185.0, 13.53119), speed_mps=0.0)
    for timestamp in (1.1, 1.3, 1.5, 1.7, 1.9):
        current = replace(stationary, timestamp=timestamp)
        result = matcher.apply(
            current, replace(FRAME, timestamp=timestamp),
            PerceptionResult(
                timestamp=timestamp,
                traffic_conditions=(signal(west, "green", current),),
            ),
        )
        observed, = result.traffic_conditions
        assert observed.signal_track_id == west["id"]
        assert observed.signal_map_verified
        planner.plan(current, result)
        if timestamp < 1.7:
            # Three observations are not enough to clear an ambiguous red.
            assert planner._red_light_world_position is not None
            assert planner.last_red_light_release is None
        elif timestamp == 1.7:
            # Four same-candidate greens over 0.6 s meet the fast-release gate.
            assert planner._red_light_world_position is None
            assert planner.last_red_light_release["reason"] == (
                "sustained_verified_green_after_ambiguous_red"
            )
        else:
            # The release event is reported only on its actual planner frame.
            assert planner._red_light_world_position is None
            assert planner.last_red_light_release is None

def test_identityless_red_never_recovers_from_unverified_repeated_green():
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    moving = ego(x=-185.0, y=13.53119, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=2.58,
        signal_track_id=None, signal_map_verified=False,
    )
    planner.plan(
        moving, PerceptionResult(timestamp=1.0, traffic_conditions=(red,))
    )
    assert planner._red_light_world_position is not None
    for index in range(12):
        timestamp = 1.1 + index * 0.2
        current = replace(moving, timestamp=timestamp, speed_mps=0.0)
        suspicious = TrafficCondition(
            "traffic_light", "green", 0.9, distance_m=2.58,
            signal_track_id=1014, signal_map_verified=False,
        )
        planner.plan(current, PerceptionResult(
            timestamp=timestamp, traffic_conditions=(suspicious,),
        ))
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None




def test_identityless_green_confirmation_survives_short_detection_dropouts():
    """A missed bulb frame must not erase verified same-candidate GREEN evidence."""
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    west = next(site for site in matcher.sites if site["name"] == "TL_B3_W")
    approaching = ego(x=-217.0, y=13.53119, heading=0.0)
    raw = signal(west, "red", approaching)
    x1, y1, x2, y2 = raw.bounding_box
    ambiguous = replace(
        raw, bounding_box=(x1 + 2, y1 + 10, x2 + 2, y2 + 10)
    )
    red = matcher.apply(
        approaching, FRAME,
        PerceptionResult(timestamp=1.0, traffic_conditions=(ambiguous,)),
    )
    assert red.traffic_conditions[0].signal_candidate_id == west["id"]
    planner.plan(approaching, red)
    assert planner._red_light_signal_track_id is None

    stationary = replace(approaching, position=(-185.0, 13.53119), speed_mps=0.0)
    for timestamp, visible in (
        (1.1, True), (1.3, True), (1.4, False),
        (1.5, True), (1.7, True), (1.9, True),
    ):
        current = replace(stationary, timestamp=timestamp)
        conditions = (signal(west, "green", current),) if visible else ()
        matched = matcher.apply(
            current, replace(FRAME, timestamp=timestamp),
            PerceptionResult(timestamp=timestamp, traffic_conditions=conditions),
        )
        planner.plan(current, matched)
        if timestamp == 1.4:
            # A missing frame preserves the count but adds no green evidence.
            assert planner._identityless_green_observations == 2
        if timestamp < 1.7:
            assert planner._red_light_world_position is not None
            assert planner.last_red_light_release is None
        elif timestamp == 1.7:
            assert planner._red_light_world_position is None
            assert planner.last_red_light_release["reason"] == (
                "sustained_verified_green_after_ambiguous_red"
            )
        else:
            assert planner._red_light_world_position is None
            assert planner.last_red_light_release is None

def test_identityless_green_confirmation_resets_on_red():
    """A contradictory physical red cancels pending green authorization."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    stationary = replace(
        ego(x=-185.0, y=13.53119, heading=0.0), speed_mps=0.0,
    )
    # Use a red anchor with the same identityless stop line throughout.
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=2.58,
        signal_track_id=None, signal_map_verified=False,
    )
    planner.plan(
        replace(stationary, timestamp=1.0),
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)),
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.9, distance_m=2.58,
        signal_track_id=1005, signal_map_verified=True,
    )
    for timestamp, condition in (
        (1.1, green), (1.3, green), (1.5, red),
        (1.7, green), (1.9, green), (2.1, green),
    ):
        current = replace(stationary, timestamp=timestamp)
        planner.plan(
            current, PerceptionResult(
                timestamp=timestamp, traffic_conditions=(condition,),
            ),
        )
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None



def test_identityless_green_evidence_accumulates_while_braking_but_cannot_release_moving():
    """Five verified greens may build evidence at speed; release waits for a stop."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    base = ego(x=-185.0, y=13.53119, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=2.58,
        signal_track_id=None, signal_map_verified=False,
    )
    planner.plan(
        replace(base, timestamp=1.0, speed_mps=2.0),
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)),
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.9, distance_m=2.58,
        signal_track_id=1005, signal_map_verified=True,
    )
    for timestamp in (1.1, 1.3, 1.5, 1.7, 1.9):
        current = replace(base, timestamp=timestamp, speed_mps=1.0)
        planner.plan(
            current,
            PerceptionResult(timestamp=timestamp, traffic_conditions=(green,)),
        )
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None
    assert planner._identityless_green_observations == 5

    stopped = replace(base, timestamp=2.1, speed_mps=0.0)
    planner.plan(
        stopped,
        PerceptionResult(timestamp=2.1, traffic_conditions=(green,)),
    )
    assert planner._red_light_world_position is None
    assert planner.last_red_light_release["reason"] == (
        "sustained_verified_green_after_ambiguous_red"
    )



def test_ambiguous_red_candidate_rejects_other_map_signal_green():
    """A known ambiguous red candidate cannot be released by a cross signal."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    base = ego(x=-185.0, y=13.53119, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=2.58,
        signal_candidate_id=1005, signal_map_verified=False,
    )
    planner.plan(
        replace(base, timestamp=1.0, speed_mps=0.0),
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)),
    )
    assert planner._red_light_candidate_id == 1005
    wrong_green = TrafficCondition(
        "traffic_light", "green", 0.9, distance_m=2.58,
        signal_track_id=1006, signal_map_verified=True,
    )
    for timestamp in (1.1, 1.3, 1.5, 1.7, 1.9, 2.1):
        planner.plan(
            replace(base, timestamp=timestamp, speed_mps=0.0),
            PerceptionResult(timestamp=timestamp, traffic_conditions=(wrong_green,)),
        )
    assert planner._red_light_world_position is not None
    assert planner.last_red_light_release is None


def test_ambiguous_red_candidate_releases_on_same_verified_green():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    base = ego(x=-185.0, y=13.53119, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=2.58,
        signal_candidate_id=1005, signal_map_verified=False,
    )
    planner.plan(
        replace(base, timestamp=1.0, speed_mps=0.0),
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)),
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.9, distance_m=2.58,
        signal_track_id=1005, signal_map_verified=True,
    )
    for timestamp in (1.1, 1.3, 1.5, 1.7, 1.9):
        planner.plan(
            replace(base, timestamp=timestamp, speed_mps=0.0),
            PerceptionResult(timestamp=timestamp, traffic_conditions=(green,)),
        )
    assert planner._red_light_world_position is None
    assert planner._red_light_candidate_id is None



def test_same_candidate_green_allows_bounded_stop_line_drift():
    """Recorded C2-like 1.45 m difference is safe with a matching map ID."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    base = ego(x=-185.0, y=13.53119, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=2.83,
        signal_candidate_id=1014, signal_map_verified=False,
    )
    planner.plan(
        replace(base, timestamp=1.0, speed_mps=0.0),
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)),
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.9, distance_m=4.28,
        signal_track_id=1014, signal_map_verified=True,
    )
    for timestamp in (1.1, 1.3, 1.5, 1.7, 1.9):
        planner.plan(
            replace(base, timestamp=timestamp, speed_mps=0.0),
            PerceptionResult(timestamp=timestamp, traffic_conditions=(green,)),
        )
    assert planner._red_light_world_position is None


def test_same_candidate_green_rejects_excessive_stop_line_drift():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    base = ego(x=-185.0, y=13.53119, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=2.83,
        signal_candidate_id=1014, signal_map_verified=False,
    )
    planner.plan(
        replace(base, timestamp=1.0, speed_mps=0.0),
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)),
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.9, distance_m=5.50,
        signal_track_id=1014, signal_map_verified=True,
    )
    for timestamp in (1.1, 1.3, 1.5, 1.7, 1.9):
        planner.plan(
            replace(base, timestamp=timestamp, speed_mps=0.0),
            PerceptionResult(timestamp=timestamp, traffic_conditions=(green,)),
        )
    assert planner._red_light_world_position is not None



def test_c2_candidate_green_releases_while_vehicle_still_rolling():
    """Real C2 trace: 25 verified same-site greens at 3.5 m/s must clear red."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    base = ego(x=-185.0, y=13.53119, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=6.31,
        signal_candidate_id=1014, signal_map_verified=False,
    )
    planner.plan(
        replace(base, timestamp=1.0, speed_mps=3.5),
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)),
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.9, distance_m=7.76,
        signal_track_id=1014, signal_map_verified=True,
    )
    for timestamp in (1.1, 1.2, 1.3):
        planner.plan(
            replace(base, timestamp=timestamp, speed_mps=3.5),
            PerceptionResult(timestamp=timestamp, traffic_conditions=(green,)),
        )
        assert planner._red_light_world_position is not None
    planner.plan(
        replace(base, timestamp=1.4, speed_mps=3.5),
        PerceptionResult(timestamp=1.4, traffic_conditions=(green,)),
    )
    assert planner._red_light_world_position is None
    assert planner.last_red_light_release["reason"] == (
        "sustained_same_candidate_green_rolling_release"
    )


def test_rolling_green_without_red_candidate_does_not_release():
    """Maintain conservative near-stop gate when original red had no map site."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    base = ego(x=-185.0, y=13.53119, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=6.31,
        signal_map_verified=False,
    )
    planner.plan(
        replace(base, timestamp=1.0, speed_mps=3.5),
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)),
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.9, distance_m=6.31,
        signal_track_id=1014, signal_map_verified=True,
    )
    for timestamp in (1.1, 1.3, 1.5, 1.7, 1.9, 2.1):
        planner.plan(
            replace(base, timestamp=timestamp, speed_mps=3.5),
            PerceptionResult(timestamp=timestamp, traffic_conditions=(green,)),
        )
    assert planner._red_light_world_position is not None
    assert planner.last_red_light_release is None



def test_candidate_green_releases_upstream_before_twelve_metre_gate():
    """Regression: do not brake to the stop line after verified light turns green."""
    planner = BasicPlanner(cruise_speed_mps=16.0)
    base = ego(x=-185.0, y=13.53119, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=24.0,
        signal_candidate_id=1014, signal_map_verified=False,
    )
    planner.plan(
        replace(base, timestamp=1.0, speed_mps=6.0),
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)),
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.9, distance_m=25.45,
        signal_track_id=1014, signal_map_verified=True,
    )
    for timestamp in (1.1, 1.2, 1.3):
        planner.plan(
            replace(base, timestamp=timestamp, speed_mps=6.0),
            PerceptionResult(timestamp=timestamp, traffic_conditions=(green,)),
        )
        assert planner._red_light_world_position is not None
    planner.plan(
        replace(base, timestamp=1.4, speed_mps=6.0),
        PerceptionResult(timestamp=1.4, traffic_conditions=(green,)),
    )
    assert planner._red_light_world_position is None
    assert planner.last_speed_limit_sources["red_light_latched"] is False


def test_candidate_green_early_release_rejects_cross_approach_site():
    """A wrong map ID must not unlock red even when green has been sustained."""
    planner = BasicPlanner(cruise_speed_mps=16.0)
    base = ego(x=-185.0, y=13.53119, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=24.0,
        signal_candidate_id=1014, signal_map_verified=False,
    )
    planner.plan(
        replace(base, timestamp=1.0, speed_mps=6.0),
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)),
    )
    cross_green = TrafficCondition(
        "traffic_light", "green", 0.9, distance_m=24.0,
        signal_track_id=1015, signal_map_verified=True,
    )
    for timestamp in (1.1, 1.2, 1.3, 1.4, 1.5, 1.6):
        planner.plan(
            replace(base, timestamp=timestamp, speed_mps=6.0),
            PerceptionResult(timestamp=timestamp, traffic_conditions=(cross_green,)),
        )
    assert planner._red_light_world_position is not None
    assert planner.last_red_light_release is None


def test_reviewer_cross_green_through_real_tracker_matcher_and_public_planner():
    """P1 end-to-end: a tracked cross-road green cannot release B3_N's red."""
    from group2_autonomy.perception.sign_tracking import TrafficSignTracker

    tracker = TrafficSignTracker(
        min_confidence=0.3, unknown_condition_type="traffic_light",
    )
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    north = next(site for site in matcher.sites if site["name"] == "TL_B3_N")
    east = next(site for site in matcher.sites if site["name"] == "TL_B3_E")
    stop_x, stop_y = north["stop"]
    state = ego(x=stop_x, y=stop_y + 20.0, heading=-math.pi / 2)

    def advance(raw, timestamp):
        current = replace(state, timestamp=timestamp)
        tracked, = tracker.update((raw,))
        # Explicitly preserve fresh colour when a tracker is still building
        # history; unknown labels cannot be used as signal authorization.
        perceived = matcher.apply(
            current, replace(FRAME, timestamp=timestamp),
            PerceptionResult(timestamp=timestamp, traffic_conditions=(tracked,)),
        )
        planner.plan(current, perceived)
        return perceived.traffic_conditions[0]

    # Reproduce a physical red with uncertain map association. Feed real
    # tracker observations before latching the conservative map stop.
    red_raw = signal(north, "red", state)
    for t in (1.0, 1.1, 1.2):
        tracker.update((red_raw,))
    ambiguous = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=20.0,
        signal_track_id=None, signal_map_verified=False,
    )
    planner.plan(
        replace(state, timestamp=1.3),
        PerceptionResult(timestamp=1.3, traffic_conditions=(ambiguous,)),
    )
    assert planner._red_light_world_position is not None
    initial_cap = planner.last_speed_limit_sources["traffic_mps"]

    crossing = signal(east, "green", state)
    x1, y1, x2, y2 = crossing.bounding_box
    cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
    # Reviewer P1 320 px fixture: 32x36 pixel box, (-12.66, -3.78)
    crossing = replace(crossing, bounding_box=(
        cx - 16.0 - 12.66, cy - 18.0 - 3.78,
        cx + 16.0 - 12.66, cy + 18.0 - 3.78,
    ))
    for i in range(10):
        result = advance(crossing, 1.4 + i * 0.1)
        assert result.state in {"unknown", "green"}
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None
        assert planner.last_speed_limit_sources["traffic_mps"] <= initial_cap

    # A real same-approach, verified green must still release a previously
    # verified map red; the cross-approach veto must not block genuine green.
    matcher2 = CityTrafficLightMatcher.from_file()
    planner2 = BasicPlanner(cruise_speed_mps=10.0)
    tracker2 = TrafficSignTracker(
        min_confidence=0.3, unknown_condition_type="traffic_light",
    )
    own_red = signal(north, "red", state)
    own_green = signal(north, "green", state)
    for i in range(3):
        t = 3.0 + i * 0.1
        tracked, = tracker2.update((own_red,))
        perception = matcher2.apply(
            replace(state, timestamp=t), replace(FRAME, timestamp=t),
            PerceptionResult(timestamp=t, traffic_conditions=(tracked,)),
        )
        planner2.plan(replace(state, timestamp=t), perception)
    assert planner2._red_light_world_position is not None
    cleared = False
    for i in range(9):
        t = 3.3 + i * 0.1
        tracked, = tracker2.update((own_green,))
        perception = matcher2.apply(
            replace(state, timestamp=t), replace(FRAME, timestamp=t),
            PerceptionResult(timestamp=t, traffic_conditions=(tracked,)),
        )
        planner2.plan(replace(state, timestamp=t), perception)
        if planner2._red_light_world_position is None:
            cleared = True
            break
    assert cleared


def test_reviewer_p1_full_real_tracker_cross_green_rejected():
    """P1: actual TrafficLightProcessor -> Matcher -> public Planner, repeatedly.

    Start with a +12px ambiguous B3_N red that provides only a candidate ID.
    Then give the processor the reviewer's 32x36 B3_E green box and an
    adversarial larger box spanning *both* physical lamp projections.
    Neither repeated green input may release the still-moving ego's red stop.
    """
    from group2_autonomy.core import Detection
    from group2_autonomy.perception.traffic_light import TrafficLightProcessor

    class ColourFixture:
        state = "red"

        def recognize(self, image, detection):
            return TrafficCondition(
                "traffic_light", self.state, 0.9,
                bounding_box=detection.bounding_box,
            )

    colour = ColourFixture()
    processor = TrafficLightProcessor(recognizer=colour)
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    north = next(s for s in matcher.sites if s["name"] == "TL_B3_N")
    east = next(s for s in matcher.sites if s["name"] == "TL_B3_E")
    stop_x, stop_y = north["stop"]
    base = ego(x=stop_x, y=stop_y + 20.0, heading=-math.pi / 2)

    def tick(state, bbox, timestamp):
        colour.state = state
        current = replace(base, timestamp=timestamp)
        detection = Detection(bbox, "traffic_light", 0.9)
        tracked = processor.process(FRAME.image, (detection,))
        assert len(tracked) == 1
        mapped = matcher.apply(
            current, replace(FRAME, timestamp=timestamp),
            PerceptionResult(timestamp=timestamp, traffic_conditions=tracked),
        )
        planner.plan(current, mapped)
        return mapped.traffic_conditions[0]

    red_bbox = signal(north, "red", base).bounding_box
    rx1, ry1, rx2, ry2 = red_bbox
    # Cover the perpendicular RED projection as well as the ego lamp.
    # This must produce the real matcher's ambiguous-current-approach
    # fallback, rather than an already map-verified ego RED.
    ambiguous_red = (rx1 - 20, ry1 - 6, rx2 + 20, ry2 + 30)
    for i in range(4):
        red = tick("red", ambiguous_red, 1.0 + i * 0.1)
    assert red.state == "red"
    assert red.signal_track_id is None
    assert red.signal_candidate_id == north["id"]
    assert not red.signal_map_verified
    assert planner._red_light_world_position is not None
    initial_cap = planner.last_speed_limit_sources["traffic_mps"]
    assert initial_cap < 10.0

    cross_bbox = signal(east, "green", base).bounding_box
    ex1, ey1, ex2, ey2 = cross_bbox
    ecx, ecy = (ex1 + ex2) / 2, (ey1 + ey2) / 2
    reviewer_cross_bbox = (
        ecx - 16 - 12.66, ecy - 18 - 3.78,
        ecx + 16 - 12.66, ecy + 18 - 3.78,
    )
    for i in range(10):
        observed = tick("green", reviewer_cross_bbox, 1.4 + i * 0.1)
        assert not (
            observed.state == "green"
            and observed.signal_map_verified
            and observed.signal_track_id == north["id"]
        )
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None

    # Also cover a wide aliased box that contains the cross-road lamp
    # while its centre is closer to the ego lamp. Centre-distance
    # comparison alone would have accepted this as B3_N GREEN.
    ego_bbox = signal(north, "green", base).bounding_box
    nx = (ego_bbox[0] + ego_bbox[2]) / 2
    ny = (ego_bbox[1] + ego_bbox[3]) / 2
    cross_x = (ex1 + ex2) / 2
    cross_y = (ey1 + ey2) / 2
    overlapping_cross_bbox = (
        nx - 17, min(ny, cross_y) - 12,
        cross_x + 0.25, max(ny, cross_y) + 12,
    )
    for i in range(10):
        observed = tick("green", overlapping_cross_bbox, 2.4 + i * 0.1)
        assert not (
            observed.state == "green"
            and observed.signal_map_verified
            and observed.signal_track_id == north["id"]
        )
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None
        assert planner.last_speed_limit_sources["traffic_mps"] <= initial_cap


def test_reviewer_p1_full_real_tracker_valid_same_approach_green_recovers():
    """P1 positive: a genuinely B3_N green frees the same ambiguous red."""
    from group2_autonomy.core import Detection
    from group2_autonomy.perception.traffic_light import TrafficLightProcessor

    class ColourFixture:
        state = "red"

        def recognize(self, image, detection):
            return TrafficCondition(
                "traffic_light", self.state, 0.9,
                bounding_box=detection.bounding_box,
            )

    colour = ColourFixture()
    processor = TrafficLightProcessor(recognizer=colour)
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    north = next(s for s in matcher.sites if s["name"] == "TL_B3_N")
    stop_x, stop_y = north["stop"]
    base = ego(x=stop_x, y=stop_y + 20.0, heading=-math.pi / 2)

    def tick(state, bbox, timestamp):
        colour.state = state
        current = replace(base, timestamp=timestamp)
        tracked = processor.process(
            FRAME.image, (Detection(bbox, "traffic_light", 0.9),),
        )
        mapped = matcher.apply(
            current, replace(FRAME, timestamp=timestamp),
            PerceptionResult(timestamp=timestamp, traffic_conditions=tracked),
        )
        planner.plan(current, mapped)
        return mapped.traffic_conditions[0]

    x1, y1, x2, y2 = signal(north, "red", base).bounding_box
    for i in range(4):
        red = tick(
            "red", (x1 - 20, y1 - 6, x2 + 20, y2 + 30),
            1.0 + i * 0.1,
        )
    assert red.signal_candidate_id == north["id"]
    assert planner._red_light_world_position is not None
    old_cap = planner.last_speed_limit_sources["traffic_mps"]

    green_bbox = signal(north, "green", base).bounding_box
    released = False
    for i in range(12):
        t = 1.4 + i * 0.1
        observed = tick("green", green_bbox, t)
        if planner._red_light_world_position is None:
            assert observed.state == "green"
            assert observed.signal_map_verified
            assert observed.signal_track_id == north["id"]
            assert planner.last_red_light_release is not None
            assert planner.last_speed_limit_sources["traffic_mps"] > old_cap
            released = True
            break
    assert released, "real same-approach green must recover after confirmation"


def test_d2_candidate_green_recovers_with_logged_anchor_drift():
    """D2: sustained verified ID 1026 green must clear a 2.1 m anchor drift."""
    planner = BasicPlanner(cruise_speed_mps=16.0)
    base = ego(x=100.0, y=-137.75, heading=0.0)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=12.0,
        signal_track_id=None, signal_map_verified=False,
        signal_candidate_id=1026,
    )
    planner.plan(
        replace(base, timestamp=49.0, speed_mps=3.5),
        PerceptionResult(timestamp=49.0, traffic_conditions=(red,)),
    )
    assert planner._red_light_world_position is not None
    release = None
    for i in range(6):
        t = 49.45 + 0.1 * i
        green = TrafficCondition(
            "traffic_light", "green", 0.9, distance_m=14.1,
            signal_track_id=1026, signal_map_verified=True,
        )
        planner.plan(
            replace(base, timestamp=t, speed_mps=3.5),
            PerceptionResult(timestamp=t, traffic_conditions=(green,)),
        )
        if i < 3:
            assert planner._red_light_world_position is not None
        if planner.last_red_light_release is not None:
            # This event only exists on the release frame. A subsequent
            # plan() resets last_red_light_release even though the latch
            # correctly remains cleared.
            assert i >= 3
            assert planner._red_light_world_position is None
            release = dict(planner.last_red_light_release)
            break
    assert release is not None
    assert release["signal_id"] == 1026
    assert release["reason"] == "sustained_same_candidate_green_rolling_release"


def test_d2_candidate_green_drift_outside_margin_remains_stopped():
    """Do not treat a different stop-line position or map site as clearance."""
    for green_id, distance in ((1026, 14.7), (1025, 14.1)):
        planner = BasicPlanner(cruise_speed_mps=16.0)
        base = ego(x=100.0, y=-137.75, heading=0.0)
        red = TrafficCondition(
            "traffic_light", "red", 0.9, distance_m=12.0,
            signal_track_id=None, signal_map_verified=False,
            signal_candidate_id=1026,
        )
        planner.plan(
            replace(base, timestamp=49.0, speed_mps=3.5),
            PerceptionResult(timestamp=49.0, traffic_conditions=(red,)),
        )
        for i in range(7):
            t = 49.45 + 0.1 * i
            green = TrafficCondition(
                "traffic_light", "green", 0.9, distance_m=distance,
                signal_track_id=green_id, signal_map_verified=True,
            )
            planner.plan(
                replace(base, timestamp=t, speed_mps=3.5),
                PerceptionResult(timestamp=t, traffic_conditions=(green,)),
            )
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None



def _reviewer_stale_green_d3_fixture(timestamp=66.25):
    """Synthetic D3_S RED plus the real stale GREEN crop pair.

    The world-derived D3_S head geometry moved the real RED crop out of the
    map gate. The RED is therefore generated from the checked-in head at the
    recorded pose; the stale GREEN remains the recorded crop, because this
    test is about stale-evidence ordering, not RED pixel replay.
    """
    vehicle = replace(
        ego(x=141.296, y=-66.647, heading=1.587), timestamp=timestamp,
    )
    frame = replace(
        FRAME,
        image=np.zeros((720, 1280, 3), dtype=np.uint8),
        timestamp=timestamp,
    )
    matcher = CityTrafficLightMatcher.from_file()
    d3_south = next(s for s in matcher.sites if s["name"] == "TL_D3_S")
    probe = TrafficCondition(
        "traffic_light", "red", 0.61, bounding_box=(0, 0, 10, 10),
    )
    geometry, _ = matcher._candidate_geometry(vehicle, frame, probe)
    assert geometry is not None
    projected = next(
        item for item in geometry[2]
        if item["site"]["id"] == d3_south["id"]
    )
    u, v = projected["pixel"]
    red = TrafficCondition(
        "traffic_light", "red", 0.61,
        bounding_box=(u - 10, v - 15, u + 10, v + 85),
        signal_track_id=516, signal_lit_pixel=(u, v), is_fresh=True,
    )
    stale_green = TrafficCondition(
        "traffic_light", "green", 0.48,
        bounding_box=(494.3, 270.3, 512.5, 321.4),
        signal_track_id=515, signal_lit_pixel=(502.5, 311.5),
        is_fresh=False,
    )
    return vehicle, frame, red, stale_green


@pytest.mark.parametrize("green_first", (False, True))
def test_reviewer_stale_green_cannot_suppress_fresh_red_public_planner(
    green_first,
):
    """P1: fresh RED must brake identically with or without stale GREEN.

    Regression for the pre-filter cross-lamp contradiction: stale green must
    never turn a valid RED into UNKNOWN, independent of input ordering.
    """
    state, frame, red, stale_green = _reviewer_stale_green_d3_fixture()

    def drive(observations):
        matcher = CityTrafficLightMatcher.from_file()
        planner = BasicPlanner(
            cruise_speed_mps=10.0,
            traffic_comfort_deceleration_mps2=1.5,
            traffic_stop_buffer_m=3.0,
        )
        mapped = matcher.apply(
            state, frame,
            PerceptionResult(
                timestamp=state.timestamp,
                traffic_conditions=observations,
            ),
        )
        planner.plan(state, mapped)
        return mapped, planner

    baseline, baseline_planner = drive((red,))
    baseline_red, = baseline.traffic_conditions
    assert baseline_red.state == "red"
    assert baseline_red.signal_map_verified
    assert baseline_planner._red_light_world_position is not None
    baseline_cap = baseline_planner.last_speed_limit_sources["traffic_mps"]
    assert baseline_cap < 10.0

    observations = (
        (stale_green, red) if green_first else (red, stale_green)
    )
    mapped, planner = drive(observations)
    current_red = next(
        item for item in mapped.traffic_conditions
        if item.signal_lit_pixel == red.signal_lit_pixel
    )
    current_green = next(
        item for item in mapped.traffic_conditions
        if item.signal_lit_pixel == stale_green.signal_lit_pixel
    )
    assert current_red.state == "red"
    assert current_red.signal_track_id == baseline_red.signal_track_id
    assert current_red.signal_map_verified
    assert current_green.state == "unknown"
    assert not current_green.signal_map_verified
    assert current_green.distance_m is None
    assert planner._red_light_world_position is not None
    assert planner.last_red_light_release is None
    assert planner.last_speed_limit_sources["traffic_mps"] == pytest.approx(
        baseline_cap
    )


def test_reviewer_whole_stale_result_cannot_poison_next_fresh_red():
    """P1: an entirely stale snapshot must not vote on lamp identities."""
    state, frame, red, stale_green = _reviewer_stale_green_d3_fixture()
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    stale_result = matcher.apply(
        state, frame,
        PerceptionResult(
            timestamp=state.timestamp,
            is_fresh=False,
            traffic_conditions=(red, replace(stale_green, is_fresh=True)),
        ),
    )
    assert all(
        condition.state == "unknown"
        for condition in stale_result.traffic_conditions
    )
    assert not matcher._competing_green_votes
    assert not matcher._disputed_cross_red_tracks
    planner.plan(state, stale_result)
    assert planner._red_light_world_position is None

    fresh_state = replace(state, timestamp=state.timestamp + 0.1)
    fresh_frame = replace(frame, timestamp=fresh_state.timestamp)
    recovered = matcher.apply(
        fresh_state, fresh_frame,
        PerceptionResult(
            timestamp=fresh_state.timestamp,
            traffic_conditions=(red,),
        ),
    )
    matched_red, = recovered.traffic_conditions
    assert matched_red.state == "red"
    assert matched_red.signal_map_verified
    planner.plan(fresh_state, recovered)
    assert planner._red_light_world_position is not None
    assert planner.last_speed_limit_sources["traffic_mps"] < 10.0
