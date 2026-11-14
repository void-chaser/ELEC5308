"""Regression tests for city-signal direction and stop-before-zebra geometry."""

import math
from dataclasses import replace

import numpy as np
import pytest
from examples.webots_demo.controllers.group2_demo.traffic_light_map import (
    DEFAULT_LAYOUT,
    LAMP_HEIGHTS_M,
    CityTrafficLightMatcher,
)

from group2_autonomy.core import ImageFrame, PerceptionResult, TrafficCondition, VehicleState

MATCHER = CityTrafficLightMatcher.from_file()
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


def ego(x=-160.03119, y=-85.0, heading=math.pi / 2) -> VehicleState:
    return VehicleState(
        speed_mps=5.0, position=(x, y), heading_rad=heading,
        yaw_rate_rad_s=0.0, timestamp=1.0,
    )


def light_bbox(state, site, color="red"):
    hx, hy = math.cos(state.heading_rad), math.sin(state.heading_rad)
    dx, dy = site["pole"][0] - state.position[0], site["pole"][1] - state.position[1]
    forward = dx * hx + dy * hy - 1.72
    lateral = -dx * hy + dy * hx
    fx = W / (2 * math.tan(FOV / 2))
    fy = H / (2 * math.tan(CAMERA["vertical_fov_rad"] / 2))
    px = W / 2 - fx * lateral / forward
    py = H / 2 - fy * (LAMP_HEIGHTS_M[color] - 1.7178) / forward
    return (px - 4, py - 6, px + 4, py + 6)


def signal(site, state, vehicle=None, signal_track_id=25):
    if vehicle is None:
        vehicle = ego()
    return TrafficCondition(
        "traffic_light", state, 0.9,
        distance_m=3.0,  # bogus old estimator: must be replaced with stop line
        bounding_box=light_bbox(vehicle, site, state),
        signal_track_id=signal_track_id,
    )


def apply(vehicle, *lights, frame=FRAME, is_fresh=True):
    result = PerceptionResult(
        timestamp=frame.timestamp,
        traffic_conditions=tuple(lights),
        is_fresh=is_fresh,
    )
    return MATCHER.apply(vehicle, frame, result).traffic_conditions


def test_marking_geometry_is_extracted_from_authored_city_not_pole_offset():
    import json
    data = json.loads(DEFAULT_LAYOUT.read_text(encoding="utf-8"))
    m = data["road_markings"]
    assert m == {
        "junction_reach_m": 23.0, "zebra_setback_m": 2.7,
        "zebra_length_m": 3.9, "stop_line_gap_m": 2.3,
        "stop_line_width_m": 0.52,
    }
    assert MATCHER.zebra_far_m == pytest.approx(29.6)
    assert MATCHER.stop_outer_m == pytest.approx(32.42)
    assert MATCHER.stop_outer_m > MATCHER.zebra_far_m + 2.0


def test_south_approach_red_is_associated_to_its_actual_stop_line():
    vehicle = ego()
    south = next(s for s in MATCHER.sites if s["name"] == "TL_B3_S")
    result, = apply(vehicle, signal(south, "red", vehicle))
    assert result.state == "red"
    assert result.signal_track_id == south["id"]
    assert result.distance_m == pytest.approx(85.0 - 32.42)
    # BasicPlanner removes 3.6775 m front extent and keeps 1 m extra.
    # This positions the front bumper before the painted stripe.
    stop_y = -32.42 - 1.0
    assert stop_y < -29.6


def test_west_inbound_approach_has_its_own_world_stop_line():
    vehicle = ego(x=-245.0, y=13.53119, heading=0.0)
    west = next(s for s in MATCHER.sites if s["name"] == "TL_B3_W")
    result, = apply(vehicle, signal(west, "red", vehicle))
    assert result.state == "red"
    assert result.distance_m == pytest.approx(-150.0 - 32.42 - (-245.0))
    assert result.signal_track_id == west["id"]


def test_perpendicular_signal_cannot_stop_the_vehicle():
    vehicle = ego()
    wrong = next(s for s in MATCHER.sites if s["name"] == "TL_B3_W")
    raw = signal(wrong, "red", vehicle)
    processed, = apply(vehicle, raw)
    assert processed.state == "unknown"
    assert processed.distance_m is None
    assert processed.signal_track_id is None


def test_unknown_bbox_or_missing_calibration_does_not_fake_red():
    vehicle = ego()
    south = next(s for s in MATCHER.sites if s["name"] == "TL_B3_S")
    raw = signal(south, "red", vehicle)
    bad, = apply(vehicle, replace(raw, bounding_box=(0, 0, 2, 2)))
    assert bad.state == "unknown"
    no_camera = replace(FRAME, camera_info=None)
    bad, = apply(vehicle, raw, frame=no_camera)
    assert bad.distance_m is None


def test_same_mapped_light_retains_identity_across_yolo_id_changes():
    vehicle = ego()
    south = next(s for s in MATCHER.sites if s["name"] == "TL_B3_S")
    red, = apply(vehicle, signal(south, "red", vehicle, signal_track_id=8))
    green, = apply(vehicle, signal(south, "green", vehicle, signal_track_id=87))
    assert red.state == "red" and green.state == "green"
    assert red.signal_track_id == green.signal_track_id == south["id"]
    assert red.distance_m == green.distance_m


def test_green_from_different_approach_cannot_clear_cached_red():
    vehicle = ego()
    west = next(s for s in MATCHER.sites if s["name"] == "TL_B3_W")
    green, = apply(vehicle, signal(west, "green", vehicle))
    assert green.state == "unknown"
    assert green.signal_track_id is None


def test_detection_from_previous_frame_never_authorizes_map_green():
    vehicle = ego()
    south = next(s for s in MATCHER.sites if s["name"] == "TL_B3_S")
    green, = apply(vehicle, signal(south, "green", vehicle), is_fresh=False)
    assert green.state == "unknown"
    assert green.distance_m is None


def test_non_light_conditions_pass_through_unchanged():
    from group2_autonomy.core import TrafficCondition
    vehicle = ego()
    stop = TrafficCondition("speed_limit", "50", 0.9)
    result, = apply(vehicle, stop)
    assert result is stop



def test_ambiguous_green_pixel_drift_is_not_trusted_after_same_red():
    """Prior map RED alone cannot authenticate a shifted ambiguous GREEN."""
    matcher = CityTrafficLightMatcher.from_file()
    vehicle = ego(x=-245.0, y=13.53119, heading=0.0)
    west = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    first = PerceptionResult(
        timestamp=1.0,
        traffic_conditions=(signal(west, "red", vehicle),),
    )
    red, = matcher.apply(vehicle, FRAME, first).traffic_conditions
    assert red.signal_track_id == west["id"]

    shifted = signal(west, "green", vehicle)
    box = shifted.bounding_box
    shifted = replace(shifted, bounding_box=(
        box[0] + 8.0, box[1],
        box[2] + 8.0, box[3],
    ))
    # Strict geometry rejects this displaced detection.
    strict = CityTrafficLightMatcher.from_file()
    rejected, = strict.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.0, traffic_conditions=(shifted,),
    )).traffic_conditions
    assert rejected.state == "unknown"

    recovered, = matcher.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.1, traffic_conditions=(shifted,),
    )).traffic_conditions
    # The displaced box is geometrically ambiguous across approaches.
    # Keep the planner's cached red intact rather than assigning a trusted green.
    assert recovered.state == "unknown"
    assert recovered.signal_track_id is None
    assert recovered.distance_m is None
    assert recovered.signal_map_verified is False


def test_unrelated_green_cannot_use_previous_red_map_evidence():
    matcher = CityTrafficLightMatcher.from_file()
    vehicle = ego(x=-245.0, y=13.53119, heading=0.0)
    west = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    other = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    matcher.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.0, traffic_conditions=(signal(west, "red", vehicle),),
    ))
    different, = matcher.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.1, traffic_conditions=(signal(other, "green", vehicle),),
    )).traffic_conditions
    assert different.signal_track_id != west["id"]


def test_previous_red_proof_expires_for_loose_green_reassociation():
    matcher = CityTrafficLightMatcher.from_file()
    vehicle = ego(x=-245.0, y=13.53119, heading=0.0)
    west = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    matcher.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.0, traffic_conditions=(signal(west, "red", vehicle),),
    ))
    green = signal(west, "green", vehicle)
    box = green.bounding_box
    moved = replace(green, bounding_box=(
        box[0] + 12.0, box[1] - 16.0,
        box[2] + 12.0, box[3] - 16.0,
    ))
    late_frame = replace(FRAME, timestamp=60.0)
    result, = matcher.apply(vehicle, late_frame, PerceptionResult(
        timestamp=60.0, traffic_conditions=(moved,),
    )).traffic_conditions
    assert result.state == "unknown"
    assert result.signal_track_id is None


def test_loose_matching_does_not_create_a_red_stop():
    matcher = CityTrafficLightMatcher.from_file()
    vehicle = ego(x=-245.0, y=13.53119, heading=0.0)
    west = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    red = signal(west, "red", vehicle)
    box = red.bounding_box
    moved = replace(red, bounding_box=(
        box[0] + 12.0, box[1] - 16.0,
        box[2] + 12.0, box[3] - 16.0,
    ))
    result, = matcher.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.0, traffic_conditions=(moved,),
    )).traffic_conditions
    assert result.state == "unknown"


def test_green_recovery_rejects_cross_road_even_with_previous_red():
    matcher = CityTrafficLightMatcher.from_file()
    vehicle = ego(x=-245.0, y=13.53119, heading=0.0)
    west = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    cross = next(s for s in matcher.sites if s["name"] == "TL_B3_S")
    matcher.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.0, traffic_conditions=(signal(west, "red", vehicle),),
    ))
    bad, = matcher.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.1, traffic_conditions=(signal(cross, "green", vehicle),),
    )).traffic_conditions
    assert bad.state == "unknown"



def test_map_association_explicitly_marks_trusted_signal_source():
    vehicle = ego()
    site = next(s for s in MATCHER.sites if s["name"] == "TL_B3_S")
    verified_red, = apply(vehicle, signal(site, "red", vehicle))
    verified_green, = apply(vehicle, signal(site, "green", vehicle))
    assert verified_red.signal_map_verified is True
    assert verified_green.signal_map_verified is True
    assert verified_red.signal_track_id == verified_green.signal_track_id
    off_road = next(s for s in MATCHER.sites if s["name"] == "TL_B3_W")
    rejected, = apply(vehicle, signal(off_road, "green", vehicle))
    assert rejected.state == "unknown"
    assert rejected.signal_map_verified is False



def test_ambiguous_horizontal_red_projection_is_not_assigned_a_map_id():
    """Wide recovery must not assign an uncertain cross-approach identity."""
    matcher = CityTrafficLightMatcher.from_file()
    vehicle = ego(x=-245.0, y=13.53119, heading=0.0)
    site = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    raw = signal(site, "red", vehicle)
    x1, y1, x2, y2 = raw.bounding_box
    # Equivalent to 36 px shift at 1280-wide camera. 12px exceeds 1.8%
    # strict gate but fits the bounded 5% horizontal recovery.
    displaced = replace(raw, bounding_box=(x1 + 12, y1, x2 + 12, y2))
    match, detail = matcher.matching_site_detail(vehicle, FRAME, displaced)
    assert match is None
    assert detail["reason"] == "ambiguous_current_approach_stop"
    actual, = matcher.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.0, traffic_conditions=(displaced,),
    )).traffic_conditions
    assert actual.state == "red"
    assert actual.signal_track_id is None
    assert actual.signal_map_verified is False
    assert actual.signal_candidate_id == site["id"]
    assert actual.distance_m == pytest.approx(-150.0 - 32.42 - (-245.0))


def test_red_horizontal_recovery_does_not_relax_vertical_projection():
    matcher = CityTrafficLightMatcher.from_file()
    vehicle = ego(x=-245.0, y=13.53119, heading=0.0)
    site = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    raw = signal(site, "red", vehicle)
    x1, y1, x2, y2 = raw.bounding_box
    bad = replace(raw, bounding_box=(x1 + 12, y1 - 19, x2 + 12, y2 - 19))
    result, = matcher.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.0, traffic_conditions=(bad,),
    )).traffic_conditions
    assert result.state == "unknown"
    assert result.signal_map_verified is False


def test_perpendicular_approach_red_does_not_match_even_with_wide_horizontal():
    matcher = CityTrafficLightMatcher.from_file()
    vehicle = ego()
    cross = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    result, = matcher.apply(vehicle, FRAME, PerceptionResult(
        timestamp=1.0, traffic_conditions=(signal(cross, "red", vehicle),),
    )).traffic_conditions
    assert result.state == "unknown"
    assert result.distance_m is None



@pytest.mark.parametrize("colour", ["yellow", "amber", "orange"])
def test_map_associates_stop_equivalent_amber_bulb(colour):
    v = ego()
    site = next(s for s in MATCHER.sites if s["name"] == "TL_B3_S")
    raw = signal(site, colour, v)
    associated, = apply(v, raw)
    assert associated.state == colour
    assert associated.signal_map_verified is True
    assert associated.signal_track_id == site["id"]
    assert associated.distance_m > 0

def test_unambiguous_same_signal_green_preserves_map_identity():
    matcher = CityTrafficLightMatcher.from_file()
    vehicle = ego()
    south = next(
        s for s in matcher.sites if s["name"] == "TL_B3_S"
    )

    red_result = matcher.apply(
        vehicle,
        FRAME,
        PerceptionResult(
            timestamp=1.0,
            traffic_conditions=(signal(south, "red", vehicle),),
        ),
    )
    red = red_result.traffic_conditions[0]

    assert red.state == "red"
    assert red.signal_map_verified is True

    green = signal(south, "green", vehicle)
    x1, y1, x2, y2 = green.bounding_box

    # Small detector-box drift, without changing physical identity.
    green = replace(
        green,
        bounding_box=(x1 + 1, y1, x2 + 1, y2),
    )

    green_frame = replace(FRAME, timestamp=1.1)
    green_result = matcher.apply(
        vehicle,
        green_frame,
        PerceptionResult(
            timestamp=1.1,
            traffic_conditions=(green,),
        ),
    )
    matched = green_result.traffic_conditions[0]

    assert matched.state == "green"
    assert matched.signal_map_verified is True
    assert matched.signal_track_id == red.signal_track_id
    assert matched.distance_m == pytest.approx(red.distance_m)


def test_ambiguous_red_brakes_then_only_verified_same_approach_green_releases():
    """P1 regression: real B3 matcher output drives the same Planner latch."""
    from group2_autonomy.planning.basic_planner import BasicPlanner

    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    vehicle = ego(x=-217.0, y=13.53119, heading=0.0)
    west = next(s for s in matcher.sites if s["name"] == "TL_B3_W")
    south = next(s for s in matcher.sites if s["name"] == "TL_B3_S")

    def step(colour, site, timestamp, x_shift=0.0, y_shift=0.0):
        frame = replace(FRAME, timestamp=timestamp)
        current = replace(vehicle, timestamp=timestamp)
        observed = signal(site, colour, current)
        if x_shift or y_shift:
            x1, y1, x2, y2 = observed.bounding_box
            observed = replace(
                observed,
                bounding_box=(x1 + x_shift, y1 + y_shift,
                              x2 + x_shift, y2 + y_shift),
            )
        perception = matcher.apply(
            current, frame, PerceptionResult(
                timestamp=timestamp, traffic_conditions=(observed,),
            )
        )
        speed = planner._speed_from_traffic_conditions(perception, current)
        return perception.traffic_conditions[0], speed

    ambiguous, braking = step("red", west, 1.0, x_shift=8.0, y_shift=10.0)
    assert ambiguous.state == "red"
    assert ambiguous.signal_map_verified is False
    assert ambiguous.signal_track_id is None
    assert ambiguous.distance_m is not None
    assert braking < 10.0
    assert planner._red_light_world_position is not None
    assert planner._red_light_signal_track_id is None

    crossing, constrained = step("green", south, 1.1)
    assert crossing.state == "unknown"
    assert crossing.signal_map_verified is False
    assert planner.last_red_light_release is None
    assert planner._red_light_world_position is not None
    assert constrained <= braking

    actual_green, resumed = step("green", west, 1.2)
    assert actual_green.state == "green"
    assert actual_green.signal_map_verified is True
    assert actual_green.signal_track_id == west["id"]
    # A green at the same stop line is not enough to identify the earlier
    # ambiguous red. The planner must fail closed until the red's identity
    # has been independently established (or explicitly released).
    assert planner.last_red_light_release is None
    assert planner._red_light_world_position is not None
    assert resumed <= braking


def test_verified_same_site_red_then_green_releases_planner():
    """A previously verified RED can be cleared by the same map site's GREEN."""
    from group2_autonomy.planning.basic_planner import BasicPlanner

    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    vehicle = ego(x=-205.0, y=13.53119, heading=0.0)
    west = next(s for s in matcher.sites if s["name"] == "TL_B3_W")

    def step(colour, timestamp):
        current = replace(vehicle, timestamp=timestamp)
        frame = replace(FRAME, timestamp=timestamp)
        observed = matcher.apply(
            current, frame, PerceptionResult(
                timestamp=timestamp,
                traffic_conditions=(signal(west, colour, current),),
            )
        )
        return observed.traffic_conditions[0], planner._speed_from_traffic_conditions(
            observed, current
        )

    red, capped = step("red", 1.0)
    assert red.signal_map_verified is True
    assert red.signal_track_id == west["id"]
    assert capped < 10.0

    green, resumed = step("green", 1.1)
    assert green.signal_map_verified is True
    assert green.signal_track_id == red.signal_track_id
    assert planner.last_red_light_release is not None
    assert planner.last_red_light_release["reason"] == "map_verified_same_signal_green"
    assert planner._red_light_world_position is None
    assert resumed == pytest.approx(10.0)



def test_city_phase_diagnostic_distinguishes_ego_and_cross_green():
    """Authoritative simulator schedule is diagnostic, not planner clearance."""
    matcher = CityTrafficLightMatcher.from_file()
    # B2: east/west is RED for the first 7 s, while N/S is GREEN.
    west_approach = ego(x=-205.0, y=-139.96881, heading=0.0)
    at_start = matcher.expected_approach_phase(
        replace(west_approach, timestamp=1.0)
    )
    assert at_start["site"] == "TL_B2_W"
    assert at_start["expected_colour"] == "red"
    assert at_start["cross_colour"] == "green"

    # At t=8 s the same west inbound signal is GREEN.
    at_green = matcher.expected_approach_phase(
        replace(west_approach, timestamp=8.0)
    )
    assert at_green["site"] == "TL_B2_W"
    assert at_green["expected_colour"] == "green"
    assert at_green["cross_colour"] == "red"


def test_lit_bulb_cross_approach_cannot_authorize_ego_green():
    """Actual illuminated pixels, not a wide housing box, identify the lamp."""
    matcher = CityTrafficLightMatcher.from_file()
    north = next(site for site in matcher.sites if site["name"] == "TL_B3_N")
    east = next(site for site in matcher.sites if site["name"] == "TL_B3_E")
    stop_x, stop_y = north["stop"]
    vehicle = ego(x=stop_x, y=stop_y + 20.0, heading=-math.pi / 2)
    ego_green = light_bbox(vehicle, north, "green")
    cross_green = light_bbox(vehicle, east, "green")
    nx = (ego_green[0] + ego_green[2]) / 2
    ny = (ego_green[1] + ego_green[3]) / 2
    ex = (cross_green[0] + cross_green[2]) / 2
    ey = (cross_green[1] + cross_green[3]) / 2
    wide_box = (
        min(nx, ex) - 16, min(ny, ey) - 18,
        max(nx, ex) + 16, max(ny, ey) + 18,
    )
    cross = TrafficCondition(
        "traffic_light", "green", 0.9,
        bounding_box=wide_box, signal_lit_pixel=(ex, ey),
    )
    result, = matcher.apply(
        vehicle, FRAME,
        PerceptionResult(timestamp=1.0, traffic_conditions=(cross,)),
    ).traffic_conditions
    assert result.state == "unknown"
    assert result.signal_map_verified is False

    own = replace(cross, signal_lit_pixel=(nx, ny))
    own_result, = matcher.apply(
        vehicle, FRAME,
        PerceptionResult(timestamp=1.0, traffic_conditions=(own,)),
    ).traffic_conditions
    assert own_result.state == "green"
    assert own_result.signal_track_id == north["id"]
    assert own_result.signal_map_verified


def test_lit_pixel_offset_does_not_discard_valid_red_braking():
    """Unreliable bulb-pixel calibration may block GREEN but not a valid RED."""
    matcher = CityTrafficLightMatcher.from_file()
    north = next(site for site in matcher.sites if site["name"] == "TL_B3_N")
    stop_x, stop_y = north["stop"]
    vehicle = ego(x=stop_x, y=stop_y + 20.0, heading=-math.pi / 2)
    red = signal(north, "red", vehicle)
    # A noisy lit-pixel estimate must not erase an otherwise clear red
    # current-approach map match and its stopping distance.
    shifted = replace(red, signal_lit_pixel=(0.0, 0.0))
    observed, = matcher.apply(
        vehicle, FRAME,
        PerceptionResult(timestamp=1.0, traffic_conditions=(shifted,)),
    ).traffic_conditions
    assert observed.state == "red"
    assert observed.signal_map_verified
    assert observed.signal_track_id == north["id"]
    assert observed.distance_m == pytest.approx(20.0)


def test_green_lit_pixel_can_recover_moderate_projection_drift():
    """A real same-direction green must not be lost to small camera offsets."""
    matcher = CityTrafficLightMatcher.from_file()
    site = next(item for item in matcher.sites if item["name"] == "TL_B3_S")
    vehicle = ego()
    raw = signal(site, "green", vehicle)
    x1, y1, x2, y2 = raw.bounding_box
    center = ((x1 + x2) / 2, (y1 + y2) / 2)
    offset = replace(
        raw, signal_lit_pixel=(center[0] + 6.0, center[1] + 4.0),
    )
    observed, = matcher.apply(
        vehicle, FRAME,
        PerceptionResult(timestamp=1.0, traffic_conditions=(offset,)),
    ).traffic_conditions
    assert observed.state == "green"
    assert observed.signal_map_verified
    assert observed.signal_track_id == site["id"]



def _d2_logged_frame(timestamp: float) -> ImageFrame:
    """Match the 1280x720 camera from the real D2 console evidence.

    The global FRAME fixture is only 320x180, and using 1280-pixel offsets
    with its 320-pixel projections would incorrectly reject the initial RED.
    """
    return replace(
        FRAME,
        image=np.zeros((720, 1280, 3), dtype=np.uint8),
        timestamp=timestamp,
    )


def _d2_logged_verified_red(matcher: CityTrafficLightMatcher):
    """Replay the physically tracked D2_W RED at simulated t=49.0 s."""
    site = next(item for item in matcher.sites if item["name"] == "TL_D2_W")
    vehicle = replace(
        ego(x=104.315, y=-137.751, heading=-0.0001), timestamp=49.0,
    )
    red = TrafficCondition(
        "traffic_light", "red", 0.69,
        bounding_box=(487.0, 169.3, 525.7, 270.6),
        signal_track_id=296,
        signal_lit_pixel=(504.5, 188.5),
    )
    mapped, = matcher.apply(
        vehicle,
        _d2_logged_frame(49.0),
        PerceptionResult(timestamp=49.0, traffic_conditions=(red,)),
    ).traffic_conditions
    assert mapped.state == "red"
    assert mapped.signal_map_verified
    assert mapped.signal_track_id == site["id"]
    assert matcher._visual_red_tracks[296]["map_id"] == site["id"]
    return site


def _d2_logged_green(source_id: int) -> TrafficCondition:
    """Replay the green crop and lit pixel from t=50.5 s."""
    return TrafficCondition(
        "traffic_light", "green", 0.84,
        bounding_box=(446.6, 116.3, 494.5, 245.3),
        signal_track_id=source_id,
        signal_lit_pixel=(467.5, 218.5),
    )


def test_d2_verified_red_pixel_bias_same_physical_green_recovers():
    """D2_W: real 1280x720 red and green observations of physical track 296."""
    matcher = CityTrafficLightMatcher.from_file()
    site = _d2_logged_verified_red(matcher)
    green = _d2_logged_green(296)
    for i in range(3):
        t = 50.5 + i * 0.06
        vehicle = replace(
            ego(x=108.992, y=-137.751, heading=0.0),
            timestamp=t,
        )
        observed, = matcher.apply(
            vehicle,
            _d2_logged_frame(t),
            PerceptionResult(timestamp=t, traffic_conditions=(green,)),
        ).traffic_conditions
        if i < 2:
            assert observed.state == "unknown"
            assert not observed.signal_map_verified
        else:
            assert observed.state == "green"
            assert observed.signal_map_verified
            assert observed.signal_track_id == site["id"]


def test_d2_different_physical_track_cannot_release_verified_red():
    """A cross-road alias with a DIFFERENT IoU track cannot borrow D2_W."""
    matcher = CityTrafficLightMatcher.from_file()
    _d2_logged_verified_red(matcher)
    impostor = _d2_logged_green(999)
    for i in range(5):
        t = 50.5 + i * 0.06
        vehicle = replace(
            ego(x=108.992, y=-137.751, heading=0.0),
            timestamp=t,
        )
        observed, = matcher.apply(
            vehicle,
            _d2_logged_frame(t),
            PerceptionResult(timestamp=t, traffic_conditions=(impostor,)),
        ).traffic_conditions
        assert observed.state == "unknown"
        assert not observed.signal_map_verified


def test_d3_cross_track_green_does_not_release_after_old_three_second_expiry():
    """D3 incident: foreign GREEN must not inherit a RED after >3 seconds.

    Regression for the old 3 s visual-red-history expiry at t=73.3, which
    allowed a camera GREEN track distinct from the authenticated RED to
    receive the same map ID. Here both crops project to the SAME lamp:
    geometric match alone must not grant clearance to a new physical track.
    """
    matcher = CityTrafficLightMatcher.from_file()
    site = next(item for item in matcher.sites if item["name"] == "TL_D3_S")
    vehicle = ego(x=141.254, y=-70.0, heading=math.pi / 2)
    frame = replace(FRAME, timestamp=65.0)
    red = signal(site, "red", vehicle, signal_track_id=517)
    x1, y1, x2, y2 = red.bounding_box
    red = replace(
        red,
        signal_lit_pixel=((x1 + x2) / 2, (y1 + y2) / 2),
    )
    mapped, = matcher.apply(
        replace(vehicle, timestamp=65.0), frame,
        PerceptionResult(timestamp=65.0, traffic_conditions=(red,)),
    ).traffic_conditions
    assert mapped.state == "red"
    assert mapped.signal_map_verified
    assert mapped.signal_track_id == site["id"]
    assert 517 in matcher._visual_red_tracks

    for i in range(8):
        t = 69.0 + i * 0.1
        green = signal(site, "green", vehicle, signal_track_id=518)
        gx1, gy1, gx2, gy2 = green.bounding_box
        green = replace(
            green,
            signal_lit_pixel=((gx1 + gx2) / 2, (gy1 + gy2) / 2),
        )
        observed, = matcher.apply(
            replace(vehicle, timestamp=t),
            replace(FRAME, timestamp=t),
            PerceptionResult(timestamp=t, traffic_conditions=(green,)),
        ).traffic_conditions
        assert observed.state == "unknown"
        assert not observed.signal_map_verified
    assert 517 in matcher._visual_red_tracks


def test_b2_logged_red_to_green_same_track_does_not_hit_false_cross_veto():
    """B2 logged 1280x720 lamp 117 changes from RED to GREEN at t=21.5.

    The perpendicular projected lamp falls well below the actual green
    detection housing; copying the ego RED camera offset onto that other
    physical pole used to create a spurious cross-lamp veto.
    """
    matcher = CityTrafficLightMatcher.from_file()
    site = next(item for item in matcher.sites if item["name"] == "TL_B2_W")
    frame = replace(
        FRAME,
        image=np.zeros((720, 1280, 3), dtype=np.uint8),
        timestamp=20.0,
    )
    state = ego(x=-189.56, y=-144.75, heading=-0.0001)
    red = TrafficCondition(
        "traffic_light", "red", 0.84,
        bounding_box=(450.6, 96.4, 503.8, 236.6),
        signal_track_id=117,
        signal_lit_pixel=(475.5, 121.5),
    )
    recognized, = matcher.apply(
        replace(state, timestamp=20.0), frame,
        PerceptionResult(timestamp=20.0, traffic_conditions=(red,)),
    ).traffic_conditions
    assert recognized.state == "red"
    assert recognized.signal_map_verified
    assert recognized.signal_track_id == site["id"]
    assert 117 in matcher._visual_red_tracks

    green = TrafficCondition(
        "traffic_light", "green", 0.86,
        bounding_box=(446.9, 89.4, 501.5, 232.6),
        signal_track_id=117,
        signal_lit_pixel=(471.5, 203.5),
    )
    cleared = False
    for i in range(8):
        t = 21.5 + 0.05 * i
        updated, = matcher.apply(
            replace(ego(x=-189.19, y=-144.75, heading=0.0005),
                    timestamp=t),
            replace(frame, timestamp=t),
            PerceptionResult(timestamp=t, traffic_conditions=(green,)),
        ).traffic_conditions
        if updated.state == "green":
            assert updated.signal_map_verified
            assert updated.signal_track_id == site["id"]
            cleared = True
            break
    assert cleared, "same physical B2 green must not be falsely cross-vetoed"


def _b2_stopped_real_red_and_green_replay():
    """Same physical B2_W camera head at t=20.55 RED and t=22.05 GREEN."""
    frame = replace(
        FRAME, image=np.zeros((720, 1280, 3), dtype=np.uint8),
        timestamp=20.55,
    )
    vehicle = replace(
        ego(x=-189.056, y=-148.25, heading=0.0001),
        timestamp=20.55, speed_mps=0.0,
    )
    red = TrafficCondition(
        "traffic_light", "red", 0.87,
        bounding_box=(172.0, 88.2, 235.6, 232.7),
        signal_track_id=21, signal_lit_pixel=(197.0, 113.7),
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.86,
        bounding_box=(172.0, 87.9, 235.6, 232.9),
        signal_track_id=21, signal_lit_pixel=(196.7, 202.2),
    )
    return frame, vehicle, red, green


def test_b2_stale_conflicting_red_group_does_not_trap_real_green():
    """Real B2_W stop: an old second RED track must not pin the latch."""
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    frame, vehicle, red, green = _b2_stopped_real_red_and_green_replay()
    initial, = matcher.apply(
        vehicle, frame,
        PerceptionResult(timestamp=20.55, traffic_conditions=(red,)),
    ).traffic_conditions
    assert initial.signal_map_verified and initial.signal_track_id == site["id"]
    assert 21 in matcher._visual_red_tracks

    # The wrong physical group was last seen several seconds earlier
    # during the approach, not in the current green phase. Regression:
    # retaining it for 45 seconds previously vetoed all valid greens.
    matcher._visual_red_tracks[10] = {
        "map_id": site["id"],
        "time": 15.0,
        "physical_group": 10,
        "offset_px": (40.0, 20.0),
        "box_size": (18.0, 40.0),
    }
    seen_green = False
    for i in range(6):
        t = 22.05 + 0.05 * i
        matched, = matcher.apply(
            replace(vehicle, timestamp=t),
            replace(frame, timestamp=t),
            PerceptionResult(timestamp=t, traffic_conditions=(green,)),
        ).traffic_conditions
        if matched.state == "green":
            assert matched.signal_map_verified
            assert matched.signal_track_id == site["id"]
            seen_green = True
            break
    assert seen_green, "verified same physical B2_W green never released"


def test_b2_contemporaneous_second_red_group_still_blocks_green():
    """A genuinely recent independent RED remains a hard-stop ambiguity."""
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    frame, vehicle, red, green = _b2_stopped_real_red_and_green_replay()
    initial, = matcher.apply(
        vehicle, frame,
        PerceptionResult(timestamp=20.55, traffic_conditions=(red,)),
    ).traffic_conditions
    assert initial.signal_map_verified and initial.signal_track_id == site["id"]
    matcher._visual_red_tracks[10] = {
        "map_id": site["id"],
        "time": 21.99,
        "physical_group": 10,
        "offset_px": (40.0, 20.0),
        "box_size": (18.0, 40.0),
    }
    for i in range(5):
        t = 22.05 + 0.05 * i
        mapped, = matcher.apply(
            replace(vehicle, timestamp=t),
            replace(frame, timestamp=t),
            PerceptionResult(timestamp=t, traffic_conditions=(green,)),
        ).traffic_conditions
        assert mapped.state == "unknown"
        assert not mapped.signal_map_verified


def test_reacquired_red_tracker_id_joins_only_spatially_continuous_lamp():
    """B2 real-world tracker 102 -> 108 is not a second physical RED bulb."""
    matcher = CityTrafficLightMatcher.from_file()
    site = next(item for item in matcher.sites if item["name"] == "TL_B2_W")
    vehicle = ego(x=-205.0, y=-144.75, heading=0.0)

    def red_at(track_id, t, dx=0.0):
        raw = signal(site, "red", vehicle, signal_track_id=track_id)
        x1, y1, x2, y2 = raw.bounding_box
        return matcher.apply(
            replace(vehicle, timestamp=t),
            replace(FRAME, timestamp=t),
            PerceptionResult(
                timestamp=t,
                traffic_conditions=(
                    replace(raw, signal_lit_pixel=(
                        (x1 + x2) / 2 + dx, (y1 + y2) / 2,
                    )),
                ),
            ),
        ).traffic_conditions[0]

    first = red_at(102, 1.0)
    second = red_at(108, 1.1, dx=2.0)
    assert first.signal_map_verified
    assert second.signal_map_verified
    assert matcher._visual_red_tracks[102]["physical_group"] == (
        matcher._visual_red_tracks[108]["physical_group"]
    )

    # A substantially different illuminated bulb must stay a distinct
    # physical group even if geometry still associates its red housing
    # with the same map signal.
    third = red_at(517, 1.2, dx=20.0)
    assert third.signal_map_verified
    assert matcher._visual_red_tracks[517]["physical_group"] != (
        matcher._visual_red_tracks[102]["physical_group"]
    )


def test_d3_displaced_cross_red_does_not_get_ego_map_identity():
    """D3 real log: red from x=428 is not D3_S at projected x=493."""
    matcher = CityTrafficLightMatcher.from_file()
    state = ego(x=141.296, y=-66.647, heading=1.587)
    frame = _d2_logged_frame(66.25)
    raw = TrafficCondition(
        "traffic_light", "red", 0.61,
        bounding_box=(426.1, 307.9, 439.6, 340.2),
        signal_track_id=516, signal_lit_pixel=(428.0, 314.5),
    )
    # The off-axis RED is rejected only because the independently observed
    # GREEN matches the ego lamp much more closely. A lonely uncertain RED
    # must not be discarded by a global pixel-offset cutoff.
    own_green = TrafficCondition(
        "traffic_light", "green", 0.48,
        bounding_box=(494.3, 270.3, 512.5, 321.4),
        signal_track_id=515, signal_lit_pixel=(502.5, 311.5),
    )
    red_result, green_result = matcher.apply(
        replace(state, timestamp=66.25), frame,
        PerceptionResult(
            timestamp=66.25, traffic_conditions=(raw, own_green),
        ),
    ).traffic_conditions
    assert red_result.state == "unknown"
    assert not red_result.signal_map_verified
    assert red_result.signal_track_id is None
    # With the world-derived head geometry the observed bulb uniquely
    # belongs to D3_S. This is only a map identity: no D3_S red was ever
    # latched, so the Planner has nothing to release.
    d3_south = next(s for s in matcher.sites if s["name"] == "TL_D3_S")
    assert green_result.state == "green"
    assert green_result.signal_map_verified
    assert green_result.signal_track_id == d3_south["id"]


def test_b2_real_red_housing_drift_retains_conservative_braking():
    """B2 valid red bulb x=522 vs projected x=475 is not discarded."""
    matcher = CityTrafficLightMatcher.from_file()
    state = ego(x=-195.702, y=-144.75, heading=0.0001)
    raw = TrafficCondition(
        "traffic_light", "red", 0.82,
        bounding_box=(504.9, 169.8, 542.3, 270.4),
        signal_track_id=108, signal_lit_pixel=(522.0, 188.5),
    )
    frame = _d2_logged_frame(18.1)
    observed, = matcher.apply(
        replace(state, timestamp=18.1), frame,
        PerceptionResult(timestamp=18.1, traffic_conditions=(raw,)),
    ).traffic_conditions
    assert observed.state == "red"
    assert observed.distance_m is not None


def test_traffic_light_recognizer_uses_largest_connected_luminous_region():
    """Scattered green reflections must not outweigh one real red bulb."""
    from group2_autonomy.core import Detection
    from group2_autonomy.perception.traffic_light import TrafficLightRecognizer

    image = np.zeros((90, 60, 3), dtype=np.uint8)
    image[14:24, 22:32] = (255, 0, 0)  # contiguous 100px red
    # 120 isolated green pixels, each too small to be a bulb.
    for index in range(120):
        row, col = divmod(index, 20)
        image[40 + 2 * row, 2 + 2 * col] = (0, 255, 0)
    condition = TrafficLightRecognizer().recognize(
        image, Detection((0, 0, 60, 90), "traffic_light", 0.95),
    )
    assert condition.state == "red"
    assert condition.signal_lit_pixel == pytest.approx((27.0, 19.0))


def test_traffic_light_recognizer_rejects_two_similar_luminous_bulbs():
    """A box covering two equal lamps cannot identify either as the ego."""
    from group2_autonomy.core import Detection
    from group2_autonomy.perception.traffic_light import TrafficLightRecognizer

    image = np.zeros((80, 80, 3), dtype=np.uint8)
    image[10:20, 10:20] = (255, 0, 0)
    image[40:50, 40:50] = (0, 255, 0)
    observed = TrafficLightRecognizer().recognize(
        image, Detection((0, 0, 80, 80), "traffic_light", 0.95),
    )
    assert observed.state == "unknown"
    assert observed.signal_lit_pixel is None


def test_d3_sustained_ego_green_competes_with_displaced_red_identity():
    """Reproduce D3 67.75: ego green track 521 vs cross red track 499.

    A single image must not grant clearance. Four fresh samples with
    independently distinct tracker identities and a much closer green
    projection may revoke only the displaced red's map identity.
    """
    matcher = CityTrafficLightMatcher.from_file()
    site = next(item for item in matcher.sites if item["name"] == "TL_D3_S")
    red = TrafficCondition(
        "traffic_light", "red", 0.58,
        bounding_box=(352.2, 290.3, 368.6, 328.1),
        signal_track_id=499, signal_lit_pixel=(354.7, 297.2),
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.55,
        bounding_box=(405.9, 226.7, 433.6, 298.4),
        signal_track_id=521, signal_lit_pixel=(417.5, 283.8),
    )
    for i in range(4):
        t = 67.75 + i * 0.1
        vehicle = replace(
            ego(x=141.222, y=-54.721, heading=1.5656), timestamp=t,
        )
        frame = _d2_logged_frame(t)
        mapped = matcher.apply(
            vehicle, frame, PerceptionResult(
                timestamp=t, traffic_conditions=(red, green),
            ),
        ).traffic_conditions
        red_result, green_result = mapped
        assert not red_result.signal_map_verified
        # The real D3_S head geometry makes this bulb unambiguous on every
        # frame. The displaced cross RED never acquires D3_S identity, so
        # there is no latched signal to release here.
        assert green_result.state == "green"
        assert green_result.signal_map_verified
        assert green_result.signal_track_id == site["id"]


def test_d3_cross_green_cannot_dispute_true_red_by_detection_box():
    """Cross approach green alone cannot disprove a map-verified ego red."""
    matcher = CityTrafficLightMatcher.from_file()
    north = next(item for item in matcher.sites if item["name"] == "TL_B3_N")
    east = next(item for item in matcher.sites if item["name"] == "TL_B3_E")
    stop_x, stop_y = north["stop"]
    vehicle = ego(x=stop_x, y=stop_y + 20.0, heading=-math.pi / 2)
    red = signal(north, "red", vehicle, signal_track_id=20)
    cross = signal(east, "green", vehicle, signal_track_id=21)
    for i in range(6):
        t = 1.0 + i * 0.1
        mapped = matcher.apply(
            replace(vehicle, timestamp=t),
            replace(FRAME, timestamp=t),
            PerceptionResult(timestamp=t, traffic_conditions=(red, cross)),
        ).traffic_conditions
        assert mapped[0].state == "red"
        assert mapped[0].signal_map_verified
        assert mapped[1].state == "unknown"
        assert not mapped[1].signal_map_verified


def test_b3_stopped_same_tracker_housing_release_and_foreign_green_rejection():
    """B3 review regression: 720p housing identity, not a widened bulb gate.

    This deterministic Matcher -> Planner replay models a stopped camera
    whose red-to-green bulb residual is > 58 px. It is not a Webots run.
    """
    from group2_autonomy.planning.basic_planner import BasicPlanner

    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0,
                           traffic_comfort_deceleration_mps2=1.5,
                           traffic_stop_buffer_m=3.0)
    site = next(s for s in matcher.sites if s["name"] == "TL_B3_S")
    state = ego(x=-160.03119, y=-48.0, heading=math.pi / 2)
    frame = replace(FRAME, image=np.zeros((720, 1280, 3), dtype=np.uint8),
                    timestamp=1.0)
    mapped_geometry = matcher._candidate_geometry(state, frame, TrafficCondition(
        "traffic_light", "red", 0.9, bounding_box=(0, 0, 1280, 720),
        signal_track_id=123, signal_lit_pixel=(400, 200),
    ))[0]
    projected = next(item for item in mapped_geometry[2]
                     if item["site"]["id"] == site["id"])
    px, py = projected["pixel"]
    red = TrafficCondition("traffic_light", "red", 0.9,
                           bounding_box=(px - 28, py - 30, px + 28, py + 110),
                           signal_track_id=123,
                           signal_lit_pixel=(px, py))
    result = matcher.apply(replace(state, timestamp=1.0), frame,
        PerceptionResult(timestamp=1.0, traffic_conditions=(red,)))
    assert result.traffic_conditions[0].signal_map_verified
    assert planner._speed_from_traffic_conditions(result, replace(state, timestamp=1.0)) < 10
    green = TrafficCondition("traffic_light", "green", 0.92,
                             bounding_box=red.bounding_box,
                             signal_track_id=123,
                             signal_lit_pixel=(px, py + 88))
    foreign = replace(green, signal_track_id=456)
    for i in range(4):
        t = 1.1 + 0.06*i
        current = replace(state, timestamp=t)
        perception = matcher.apply(current, replace(frame, timestamp=t),
            PerceptionResult(timestamp=t, traffic_conditions=(foreign,)))
        assert perception.traffic_conditions[0].state == "unknown"
        assert planner._speed_from_traffic_conditions(perception, current) < 10
        assert planner.last_red_light_release is None
    released = False
    for i in range(5):
        t = 1.4 + 0.06*i
        current = replace(state, timestamp=t)
        perception = matcher.apply(current, replace(frame, timestamp=t),
            PerceptionResult(timestamp=t, traffic_conditions=(green,)))
        speed = planner._speed_from_traffic_conditions(perception, current)
        if perception.traffic_conditions[0].state == "green":
            assert perception.traffic_conditions[0].signal_track_id == site["id"]
            assert speed > 0
            released = True
            break
    assert released
