"""Issue #47: one logical signal, multiple physical heads.

The production world owns several physical signal heads per inbound approach.
The matcher must bind all of them to the same stable logical signal ID, while
still requiring independent geometry and freshness before a sibling head can
release a latched red. These tests use the real checked-in world layout and
the public BasicPlanner.plan() entry point.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace

import numpy as np
import pytest
from examples.webots_demo.controllers.group2_demo.traffic_light_map import (
    DEFAULT_LAYOUT,
    LAMP_HEIGHTS_M,
    CityTrafficLightMatcher,
)
from examples.webots_demo.tools.extract_traffic_light_layout import (
    DEFAULT_WORLDS,
    build_layout,
    parse_world_heads,
    world_inventory_mismatch,
)

from group2_autonomy.core import (
    ImageFrame,
    PerceptionResult,
    TrafficCondition,
    VehicleState,
)
from group2_autonomy.planning.basic_planner import BasicPlanner

W, H = 1280, 720
FOV = 1.0
CAMERA_HEIGHT_M = 1.7178
CAMERA_FORWARD_M = 1.72
CAMERA = {
    "projection_model": "perspective",
    "camera_height_m": CAMERA_HEIGHT_M,
    "camera_pitch_rad": 0.0,
    "camera_forward_offset_m": CAMERA_FORWARD_M,
    "horizontal_fov_rad": FOV,
    "vertical_fov_rad": 2 * math.atan((H / W) * math.tan(FOV / 2)),
}


def frame(timestamp: float = 1.0, camera=CAMERA) -> ImageFrame:
    return ImageFrame(
        image=np.zeros((H, W, 3), dtype=np.uint8),
        timestamp=timestamp,
        frame_id=1,
        camera_info=camera,
    )


def ego(x: float, y: float, heading: float, timestamp: float = 1.0) -> VehicleState:
    return VehicleState(
        speed_mps=0.0,
        position=(x, y),
        heading_rad=heading,
        yaw_rate_rad_s=0.0,
        timestamp=timestamp,
    )


def site_named(matcher: CityTrafficLightMatcher, name: str) -> dict:
    return next(site for site in matcher.sites if site["name"] == name)


def primary_head(site: dict) -> dict:
    return site["heads"][0]


def sibling_head(site: dict) -> dict:
    """Return a physical head at a different position from the primary."""
    primary = primary_head(site)
    return next(
        head for head in site["heads"][1:]
        if head["position"] != primary["position"]
    )


def pose(site: dict, distance_before_stop_m: float, lane_offset_m: float = 1.75):
    hx, hy = site["heading"]
    left_x, left_y = -hy, hx
    x = site["stop"][0] - hx * distance_before_stop_m + left_x * lane_offset_m
    y = site["stop"][1] - hy * distance_before_stop_m + left_y * lane_offset_m
    return ego(x, y, math.atan2(hy, hx))


def project(state: VehicleState, head: dict, colour: str) -> tuple[float, float]:
    hx, hy = math.cos(state.heading_rad), math.sin(state.heading_rad)
    dx = head["position"][0] - state.position[0]
    dy = head["position"][1] - state.position[1]
    forward = dx * hx + dy * hy - CAMERA_FORWARD_M
    lateral = -dx * hy + dy * hx
    fx = W / (2 * math.tan(FOV / 2))
    fy = H / (2 * math.tan(CAMERA["vertical_fov_rad"] / 2))
    u = W / 2.0 - fx * lateral / forward
    v = H / 2.0 - fy * math.tan(
        math.atan2(LAMP_HEIGHTS_M[colour] - CAMERA_HEIGHT_M, forward)
    )
    return u, v


def detection(
    state: VehicleState,
    head: dict,
    colour: str,
    *,
    track_id: int = 25,
    confidence: float = 0.9,
    is_fresh: bool = True,
    lit_pixel: tuple[float, float] | None = None,
    bbox: tuple[float, float, float, float] | None = None,
) -> TrafficCondition:
    u, v = project(state, head, colour)
    if bbox is None:
        if colour == "green":
            # The green bulb sits in the lower part of the housing, matching
            # the matcher's same-track housing gate.
            bbox = (u - 30, v - 90, u + 30, v + 40)
        else:
            bbox = (u - 30, v - 40, u + 30, v + 100)
    if lit_pixel is None:
        lit_pixel = (u, v)
    return TrafficCondition(
        "traffic_light",
        colour,
        confidence,
        distance_m=3.0,
        bounding_box=bbox,
        signal_track_id=track_id,
        signal_lit_pixel=lit_pixel,
        is_fresh=is_fresh,
    )


def observe(
    matcher: CityTrafficLightMatcher,
    state: VehicleState,
    *conditions,
    camera=CAMERA,
):
    return matcher.apply(
        state,
        frame(state.timestamp, camera=camera),
        PerceptionResult(
            timestamp=state.timestamp,
            traffic_conditions=tuple(conditions),
        ),
    )


def plan_once(
    planner: BasicPlanner,
    matcher: CityTrafficLightMatcher,
    state: VehicleState,
    *conditions,
    camera=CAMERA,
):
    perception = observe(matcher, state, *conditions, camera=camera)
    planner.plan(state, perception)
    return perception.traffic_conditions


def drive_to_verified_red(
    matcher: CityTrafficLightMatcher,
    planner: BasicPlanner,
    site: dict,
    *,
    distance_m: float = 20.0,
    colour: str = "red",
    track_id: int = 100,
):
    state = pose(site, distance_m)
    red = detection(state, primary_head(site), colour, track_id=track_id)
    mapped, = plan_once(planner, matcher, state, red)
    assert mapped.state == colour
    assert planner._red_light_world_position is not None
    return state, mapped


def legacy_single_head_layout(layout: dict) -> dict:
    """Return a layout with only the primary head on each logical signal."""
    legacy = json.loads(json.dumps(layout))
    for junction in legacy["junctions"]:
        for signal in junction["signals"]:
            if "heads" in signal:
                signal["heads"] = [signal["heads"][0]]
            # position is already the primary head
    return legacy


# ---------------------------------------------------------------------------
# Real world inventory and stable identity
# ---------------------------------------------------------------------------


def test_layout_inventory_matches_both_production_worlds():
    layout = json.loads(DEFAULT_LAYOUT.read_text(encoding="utf-8"))
    reference = parse_world_heads(DEFAULT_WORLDS[0])
    assert world_inventory_mismatch(layout, reference) == []
    for world in DEFAULT_WORLDS[1:]:
        other = parse_world_heads(world)
        assert {
            head["head_id"]: head["position"] for head in other
        } == {
            head["head_id"]: head["position"] for head in reference
        }


def test_world_has_36_logical_signals_and_54_physical_heads():
    layout = json.loads(DEFAULT_LAYOUT.read_text(encoding="utf-8"))
    signals = [
        signal
        for junction in layout["junctions"]
        for signal in junction["signals"]
    ]
    assert len(signals) == 36
    assert len({signal["name_prefix"] for signal in signals}) == 36
    assert sum(len(signal["heads"]) for signal in signals) == 54
    assert sum(len(signal["heads"]) - 1 for signal in signals) == 18
    d2_w = next(s for s in signals if s["name_prefix"] == "TL_D2_W")
    assert [head["head_id"] for head in d2_w["heads"]] == [
        "TL_D2_W", "TL_D2_W(1)"
    ]
    assert d2_w["position"] == d2_w["heads"][0]["position"]


def test_adding_heads_does_not_renumber_signals_or_stop_lines():
    layout = json.loads(DEFAULT_LAYOUT.read_text(encoding="utf-8"))
    full = CityTrafficLightMatcher(layout)
    legacy = CityTrafficLightMatcher(legacy_single_head_layout(layout))
    strip = lambda matcher: [
        (site["id"], site["name"], site["arm"], site["stop"], site["heading"])
        for site in matcher.sites
    ]
    assert strip(full) == strip(legacy)
    assert site_named(full, "TL_D2_W")["id"] == 1026
    assert site_named(full, "TL_C3_S")["id"] == 1016


def test_duplicate_physical_head_identity_is_rejected():
    layout = json.loads(DEFAULT_LAYOUT.read_text(encoding="utf-8"))
    layout["junctions"][0]["signals"][0]["heads"][0]["head_id"] = "TL_D2_W"
    with pytest.raises(ValueError, match="duplicate physical signal head"):
        CityTrafficLightMatcher(layout)


def test_primary_position_must_be_the_first_head():
    layout = json.loads(DEFAULT_LAYOUT.read_text(encoding="utf-8"))
    layout["junctions"][0]["signals"][0]["position"] = [0.0, 0.0, 0.158]
    with pytest.raises(ValueError, match="primary head"):
        CityTrafficLightMatcher(layout)


def test_layout_builder_preserves_identity_and_adds_world_heads():
    layout = json.loads(DEFAULT_LAYOUT.read_text(encoding="utf-8"))
    heads = parse_world_heads(DEFAULT_WORLDS[0])
    rebuilt = build_layout(layout, heads)
    assert rebuilt == layout


def test_a_map_verified_red_carries_the_sites_stop_line():
    """Lamp identity and painted stop-line geometry travel together."""
    matcher = CityTrafficLightMatcher.from_file()
    site = site_named(matcher, "TL_D2_W")
    state = pose(site, 20.0)
    mapped, = observe(
        matcher, state, detection(state, primary_head(site), "red")
    ).traffic_conditions

    assert mapped.signal_map_verified is True
    assert mapped.signal_track_id == site["id"]
    assert mapped.signal_stop_line_position_m == site["stop"]


def test_default_planner_releases_on_the_real_matcher_stop_line():
    """The shared default planner, not just road-only mode, uses the map line."""
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        front_overhang_m=3.6775,
        traffic_comfort_deceleration_mps2=2.5,
        traffic_stop_buffer_m=1.0,
    )
    site = site_named(matcher, "TL_D2_W")
    state, mapped = drive_to_verified_red(
        matcher, planner, site, distance_m=20.0, track_id=100
    )
    assert mapped.signal_map_verified is True
    assert planner._red_light_map_stop_line_position == site["stop"]

    hx, hy = site["heading"]
    sx, sy = site["stop"]
    front_past_m = 0.10
    past = ego(
        sx - hx * (planner.front_overhang_m - front_past_m),
        sy - hy * (planner.front_overhang_m - front_past_m),
        math.atan2(hy, hx),
        timestamp=state.timestamp + 0.1,
    )
    planner.plan(past, PerceptionResult(timestamp=past.timestamp))

    assert planner._red_light_world_position is None
    assert planner.last_red_light_release["reason"] == (
        "map_verified_stop_line_passed")


# ---------------------------------------------------------------------------
# Issue #47 primary regression: D2 close stop, only the sibling head visible
# ---------------------------------------------------------------------------


def test_d2_primary_red_then_secondary_green_releases_public_planner():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    site = site_named(matcher, "TL_D2_W")
    primary, secondary = primary_head(site), sibling_head(site)

    # Recorded approach pose: the original head is visible and verifies RED.
    far = ego(104.315, -137.751, -0.0001, timestamp=49.0)
    red = detection(far, primary, "red", track_id=296)
    mapped_red, = plan_once(planner, matcher, far, red)
    assert mapped_red.state == "red"
    assert mapped_red.signal_map_verified is True
    assert mapped_red.signal_track_id == site["id"] == 1026
    assert planner._red_light_world_position is not None
    assert planner._red_light_signal_track_id == 1026
    assert planner._red_light_map_verified is True

    # Stopped at the line in the issue pose. The original head is now far to
    # the left/outside the frame; only the second physical head is visible.
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    release = None
    for index in range(4):
        t = 50.5 + index * 0.1
        current = replace(stop, timestamp=t)
        green = detection(current, secondary, "green", track_id=999)
        mapped_green, = plan_once(planner, matcher, current, green)
        if index < 2:
            assert mapped_green.state == "unknown"
            assert planner._red_light_world_position is not None
        else:
            assert mapped_green.state == "green"
            assert mapped_green.signal_map_verified is True
            assert mapped_green.signal_track_id == site["id"]
            if planner._red_light_world_position is None:
                release = dict(planner.last_red_light_release)
                break

    assert planner._red_light_world_position is None
    assert release is not None
    assert release["reason"] == "map_verified_same_signal_green"
    assert release["signal_id"] == 1026
    assert planner.last_speed_limit_sources["red_light_latched"] is False
    assert planner.last_speed_limit_sources["traffic_mps"] > 0.0


def test_single_head_layout_fails_the_same_d2_regression():
    """Discriminating check: removing the mapped sibling must reproduce #47."""
    layout = json.loads(DEFAULT_LAYOUT.read_text(encoding="utf-8"))
    matcher = CityTrafficLightMatcher(legacy_single_head_layout(layout))
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    site = site_named(matcher, "TL_D2_W")
    primary = primary_head(site)

    far = ego(104.315, -137.751, -0.0001, timestamp=49.0)
    red = detection(far, primary, "red", track_id=296)
    plan_once(planner, matcher, far, red)
    assert planner._red_light_world_position is not None

    # A green exactly where the real second head is now has no map entry.
    real_layout = json.loads(DEFAULT_LAYOUT.read_text(encoding="utf-8"))
    real = CityTrafficLightMatcher(real_layout)
    secondary = sibling_head(site_named(real, "TL_D2_W"))
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    for index in range(6):
        current = replace(stop, timestamp=50.5 + index * 0.1)
        green = detection(current, secondary, "green", track_id=999)
        mapped, = plan_once(planner, matcher, current, green)
        assert mapped.state == "unknown"
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None


def test_red_on_either_physical_head_latches_the_same_signal_group():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    primary, secondary = primary_head(site), sibling_head(site)

    far = ego(104.315, -137.751, -0.0001, timestamp=1.0)
    primary_red, = plan_once(
        planner, matcher, far,
        detection(far, primary, "red", track_id=10),
    )
    assert primary_red.signal_track_id == site["id"]
    assert planner._red_light_world_position is not None

    # A second matcher/planner sees only the sibling head's RED at the line.
    matcher2 = CityTrafficLightMatcher.from_file()
    planner2 = BasicPlanner(cruise_speed_mps=10.0)
    stop = ego(110.945, -148.25, 0.0, timestamp=1.0)
    secondary_red, = plan_once(
        planner2, matcher2, stop,
        detection(stop, secondary, "red", track_id=11),
    )
    assert secondary_red.state == "red"
    assert secondary_red.signal_map_verified is True
    assert secondary_red.signal_track_id == site["id"]
    assert planner2._red_light_world_position is not None
    assert planner2._red_light_signal_track_id == site["id"]


# ---------------------------------------------------------------------------
# Cross-approach, conflict and staleness
# ---------------------------------------------------------------------------


def test_sibling_green_on_a_cross_approach_cannot_release_d2():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    d2_w = site_named(matcher, "TL_D2_W")
    d2_n = site_named(matcher, "TL_D2_N")
    _state, _mapped = drive_to_verified_red(matcher, planner, d2_w)
    assert planner._red_light_world_position is not None

    stop = ego(110.945, -148.25, 0.0, timestamp=2.8)
    cross = detection(stop, sibling_head(d2_n), "green", track_id=777)
    for index in range(5):
        current = replace(stop, timestamp=2.8 + index * 0.1)
        mapped, = plan_once(planner, matcher, current, cross)
        assert mapped.signal_track_id != d2_w["id"] or not mapped.signal_map_verified
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None


def test_same_signal_fresh_red_and_green_conflict_keeps_the_latch():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    primary, secondary = primary_head(site), sibling_head(site)
    far = ego(104.315, -137.751, -0.0001, timestamp=1.0)
    plan_once(
        planner, matcher, far,
        detection(far, primary, "red", track_id=296),
    )
    assert planner._red_light_world_position is not None

    stop = ego(110.945, -148.25, 0.0, timestamp=1.3)
    red = detection(stop, primary, "red", track_id=296)
    green = detection(stop, secondary, "green", track_id=999)
    mapped_red, mapped_green = plan_once(planner, matcher, stop, red, green)
    assert mapped_red.state == "red"
    assert mapped_red.signal_map_verified is True
    assert mapped_green.state == "unknown"
    assert mapped_green.signal_map_verified is False
    assert planner._red_light_world_position is not None
    assert planner.last_red_light_release is None

    # The stale RED must not remain a permanent same-frame conflict.
    for index in range(4):
        current = replace(stop, timestamp=2.7 + index * 0.1)
        _mapped, = plan_once(
            planner, matcher, current,
            detection(current, secondary, "green", track_id=999),
        )
        if planner._red_light_world_position is None:
            break
    assert planner._red_light_world_position is None
    assert planner.last_red_light_release is not None


def test_expired_red_record_does_not_block_a_later_sibling_green():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    primary, secondary = primary_head(site), sibling_head(site)
    far = ego(104.315, -137.751, -0.0001, timestamp=1.0)
    plan_once(
        planner, matcher, far,
        detection(far, primary, "red", track_id=296),
    )
    # An old independent detector split must not veto the real green.
    matcher._visual_red_tracks[55] = {
        "map_id": site["id"],
        "head_id": primary["head_id"],
        "time": 0.0,
        "physical_group": 55,
        "offset_px": (50.0, 20.0),
        "box_size": (18.0, 40.0),
    }
    stop = ego(110.945, -148.25, 0.0, timestamp=2.7)
    for index in range(4):
        current = replace(stop, timestamp=2.7 + index * 0.1)
        _mapped, = plan_once(
            planner, matcher, current,
            detection(current, secondary, "green", track_id=999),
        )
        if planner._red_light_world_position is None:
            break
    assert planner._red_light_world_position is None
    assert planner.last_red_light_release is not None


def test_tracker_id_reuse_does_not_migrate_head_calibration():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    primary, secondary = primary_head(site), sibling_head(site)

    far = ego(104.315, -137.751, -0.0001, timestamp=1.0)
    first_red = detection(far, primary, "red", track_id=10)
    first_red = replace(
        first_red,
        signal_lit_pixel=(
            first_red.signal_lit_pixel[0] + 4.0,
            first_red.signal_lit_pixel[1] + 6.0,
        ),
    )
    plan_once(planner, matcher, far, first_red)
    first = dict(matcher._visual_red_tracks[10])
    assert first["head_id"] == primary["head_id"]

    # The tracker ID is reused by the other physical head. It must not keep
    # the primary head's calibration or physical group.
    stop = ego(110.945, -148.25, 0.0, timestamp=1.5)
    plan_once(
        planner, matcher, stop,
        detection(stop, secondary, "red", track_id=10),
    )
    reused = matcher._visual_red_tracks[10]
    assert reused["head_id"] == secondary["head_id"]
    assert reused["physical_group"] == 10
    assert reused["offset_px"] != first["offset_px"]

    # A green on the primary head from a new tracker is not authenticated.
    blocked, = plan_once(
        planner, matcher,
        replace(stop, timestamp=2.8),
        detection(replace(stop, timestamp=2.8), primary, "green", track_id=11),
    )
    assert blocked.state == "unknown"
    assert planner._red_light_world_position is not None

    # A green on the reused head itself is allowed after confirmation.
    for index in range(4):
        current = replace(stop, timestamp=2.9 + index * 0.1)
        _mapped, = plan_once(
            planner, matcher, current,
            detection(current, secondary, "green", track_id=10),
        )
        if planner._red_light_world_position is None:
            break
    assert planner._red_light_world_position is None


# ---------------------------------------------------------------------------
# Fail-closed inputs
# ---------------------------------------------------------------------------


def test_low_confidence_green_cannot_release_a_latched_red():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    primary, secondary = primary_head(site), sibling_head(site)
    far = ego(104.315, -137.751, -0.0001, timestamp=1.0)
    plan_once(planner, matcher, far,
              detection(far, primary, "red", track_id=296))
    stop = ego(110.945, -148.25, 0.0, timestamp=2.8)
    for index in range(6):
        current = replace(stop, timestamp=2.8 + index * 0.1)
        mapped, = plan_once(
            planner, matcher, current,
            detection(current, secondary, "green", track_id=999,
                      confidence=0.1),
        )
        assert mapped.state == "unknown"
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None


def test_stale_green_or_missing_camera_cannot_release():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    primary, secondary = primary_head(site), sibling_head(site)
    far = ego(104.315, -137.751, -0.0001, timestamp=1.0)
    plan_once(planner, matcher, far,
              detection(far, primary, "red", track_id=296))
    stop = ego(110.945, -148.25, 0.0, timestamp=2.8)
    stale = detection(stop, secondary, "green", track_id=999, is_fresh=False)
    for index in range(4):
        current = replace(stop, timestamp=2.8 + index * 0.1)
        mapped, = plan_once(planner, matcher, current, stale)
        assert mapped.state == "unknown"
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None

    no_camera = detection(stop, secondary, "green", track_id=999)
    mapped, = plan_once(
        planner, matcher, replace(stop, timestamp=3.4),
        no_camera, camera=None,
    )
    assert mapped.state == "unknown"
    assert planner._red_light_world_position is not None


def test_cross_approach_bulb_near_the_lit_pixel_is_not_permission():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    south = site_named(matcher, "TL_B3_S")
    north = site_named(matcher, "TL_B3_N")
    state = ego(-160.03119, -85.0, math.pi / 2, timestamp=1.0)
    red = detection(state, primary_head(south), "red", track_id=10)
    mapped_red, = plan_once(planner, matcher, state, red)
    assert mapped_red.state == "red"
    assert (
        mapped_red.signal_track_id == south["id"]
        or mapped_red.signal_candidate_id == south["id"]
    )
    assert planner._red_light_world_position is not None

    # The nearby cross head projects closer to this lit pixel than the ego
    # lamp does. It must veto instead of authorising the cached red.
    u, v = project(state, north["heads"][1], "green")
    green = TrafficCondition(
        "traffic_light", "green", 0.9,
        bounding_box=(u - 30, v - 40, u + 30, v + 100),
        signal_track_id=999, signal_lit_pixel=(u, v),
    )
    for index in range(4):
        current = replace(state, timestamp=1.2 + index * 0.1)
        mapped, = plan_once(planner, matcher, current, green)
        assert mapped.signal_map_verified is False
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None


# ---------------------------------------------------------------------------
# Same-group multiple heads in one frame
# ---------------------------------------------------------------------------


def test_two_visible_heads_of_one_signal_share_the_logical_id():
    matcher = CityTrafficLightMatcher.from_file()
    site = site_named(matcher, "TL_D2_W")
    primary, secondary = primary_head(site), sibling_head(site)
    state = pose(site, 20.0)
    first = detection(state, primary, "green", track_id=10)
    second = detection(state, secondary, "green", track_id=11)
    mapped = observe(matcher, state, first, second)
    ids = {
        condition.signal_track_id
        for condition in mapped.traffic_conditions
        if condition.signal_map_verified
    }
    assert ids == {site["id"]}
    assert [c.state for c in mapped.traffic_conditions] == ["green", "green"]


def test_same_group_heads_are_not_cross_site_ambiguity():
    same_site = {"id": 1026, "name": "TL_D2_W"}
    other_site = {"id": 1027, "name": "TL_D2_E"}
    same_a = {
        "site": same_site, "head": {"index": 0, "head_id": "TL_D2_W"},
        "edge_error_px": (0.0, 0.0),
    }
    same_b = {
        "site": same_site, "head": {"index": 1, "head_id": "TL_D2_W(1)"},
        "edge_error_px": (0.5, 0.0),
    }
    other = {
        "site": other_site, "head": {"index": 0, "head_id": "TL_D2_E"},
        "edge_error_px": (40.0, 0.0),
    }
    assert CityTrafficLightMatcher._pick_unique(
        [same_a, same_b, other], 10.0, 10.0
    ) is same_a
    close_other = dict(other, edge_error_px=(1.0, 0.0))
    assert CityTrafficLightMatcher._pick_unique(
        [same_a, close_other], 10.0, 10.0
    ) is None


# ---------------------------------------------------------------------------
# Other duplicate-head entries and surrounding constraints
# ---------------------------------------------------------------------------


def _multi_head_site_names() -> list[str]:
    matcher = CityTrafficLightMatcher.from_file()
    return [
        site["name"] for site in matcher.sites if len(site["heads"]) > 1
    ]


def _close_sibling_distance(matcher: CityTrafficLightMatcher, site: dict) -> int:
    sibling = sibling_head(site)
    for distance in range(3, 13):
        state = pose(site, distance)
        u, v = project(state, sibling, "green")
        if 0.0 <= u <= W and 0.0 <= v <= H:
            return distance
    raise AssertionError("sibling head is never visible: " + site["name"])


@pytest.mark.parametrize("site_name", _multi_head_site_names())
def test_every_duplicate_head_entry_can_release_without_a_permanent_stop(site_name):
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, site_name)
    primary, secondary = primary_head(site), sibling_head(site)
    latch = pose(site, 20.0)
    red = detection(latch, primary, "red", track_id=100)
    mapped_red, = plan_once(planner, matcher, latch, red)
    assert mapped_red.state == "red"
    assert (
        mapped_red.signal_track_id == site["id"]
        or mapped_red.signal_candidate_id == site["id"]
    )
    assert planner._red_light_world_position is not None

    close_distance = _close_sibling_distance(matcher, site)
    close = pose(site, close_distance)
    released = False
    for index in range(7):
        current = replace(close, timestamp=2.8 + index * 0.1)
        green = detection(current, secondary, "green", track_id=200)
        mapped, = plan_once(planner, matcher, current, green)
        if planner._red_light_world_position is None:
            assert mapped.signal_track_id == site["id"]
            assert planner.last_red_light_release is not None
            released = True
            break
    assert released, "permanent stop at " + site_name


def test_green_release_does_not_clear_an_independent_stop_sign():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_stop_buffer_m=3.0,
    )
    site = site_named(matcher, "TL_D2_W")
    primary, secondary = primary_head(site), sibling_head(site)
    far = ego(104.315, -137.751, -0.0001, timestamp=1.0)
    plan_once(planner, matcher, far,
              detection(far, primary, "red", track_id=296))
    assert planner._red_light_world_position is not None

    stop = ego(110.945, -148.25, 0.0, timestamp=2.8)
    stop_sign = TrafficCondition(
        "stop_sign", "active", 0.9, distance_m=5.0,
    )
    released = False
    for index in range(5):
        current = replace(stop, timestamp=2.8 + index * 0.1)
        green = detection(current, secondary, "green", track_id=999)
        _mapped_green, _mapped_stop = plan_once(
            planner, matcher, current, green, stop_sign,
        )
        if planner._red_light_world_position is None:
            released = True
            break
    assert released
    assert planner._stop_sign_stop_active is True
    assert planner.last_speed_limit_sources["traffic_mps"] == 0.0
    assert planner.last_speed_limit_sources["stop_sign_latched"] is True


def test_legacy_single_head_layout_still_maps_red_and_green():
    layout = json.loads(DEFAULT_LAYOUT.read_text(encoding="utf-8"))
    matcher = CityTrafficLightMatcher(legacy_single_head_layout(layout))
    site = site_named(matcher, "TL_B3_W")
    state = ego(-205.0, 13.53119, 0.0, timestamp=1.0)
    red, = observe(
        matcher, state, detection(state, primary_head(site), "red")
    ).traffic_conditions
    assert red.state == "red"
    assert red.signal_track_id == site["id"]
    assert red.signal_map_verified is True
    green = None
    for index in range(3):
        current = replace(state, timestamp=1.1 + index * 0.06)
        green, = observe(
            matcher, current,
            detection(current, primary_head(site), "green"),
        ).traffic_conditions
    assert green.state == "green"
    assert green.signal_track_id == site["id"]
    assert green.signal_map_verified is True



# ---------------------------------------------------------------------------
# Compatible TrafficCondition extension and trace evidence
# ---------------------------------------------------------------------------


def test_traffic_condition_head_id_is_optional_and_backward_compatible():
    legacy = TrafficCondition(
        "traffic_light", "green", 0.9, 3.0, (0, 0, 10, 10), None, True,
        7, True, None, (1.0, 2.0),
    )
    assert legacy.signal_head_id is None
    extended = replace(legacy, signal_head_id="TL_D2_W(1)")
    assert extended.signal_head_id == "TL_D2_W(1)"
    assert extended.signal_track_id == 7
    with pytest.raises(ValueError, match="signal_head_id"):
        replace(legacy, signal_head_id="")


def test_d2_secondary_green_reports_the_physical_head_id():
    matcher = CityTrafficLightMatcher.from_file()
    site = site_named(matcher, "TL_D2_W")
    secondary = sibling_head(site)
    state = ego(110.945, -148.25, 0.0, timestamp=1.0)
    green = detection(state, secondary, "green", track_id=999)
    mapped = None
    for index in range(3):
        current = replace(state, timestamp=1.0 + index * 0.06)
        green = detection(current, secondary, "green", track_id=999)
        mapped, = observe(matcher, current, green).traffic_conditions
    # No red is latched in this test, so the ordinary green path maps the
    # physical head immediately.
    assert mapped.state == "green"
    assert mapped.signal_head_id == secondary["head_id"]


def test_scoring_trace_records_traffic_latch_and_head_evidence(tmp_path):
    from types import SimpleNamespace

    from group2_autonomy.scoring import ScoringTraceRecorder

    path = tmp_path / "trace.jsonl"
    recorder = ScoringTraceRecorder(path)
    state = SimpleNamespace(
        timestamp=3.5, position=(-10.0, 2.0), heading_rad=0.1,
        speed_mps=4.0, yaw_rate_rad_s=0.02,
    )
    path_obj = SimpleNamespace(
        waypoints=((0.0, 0.0), (1.0, 0.0)), target_speed_mps=5.0,
    )
    command = SimpleNamespace(steering=0.1, throttle=0.2, brake=0.0)
    recorder.record(
        state, path_obj, command, cycle_ms=10.0,
        extra={
            "red_light_latched": True,
            "red_light_signal_track_id": 1026,
            "traffic_conditions": [{
                "state": "red",
                "signal_track_id": 1026,
                "signal_head_id": "TL_D2_W",
                "signal_map_verified": True,
            }],
        },
    )
    recorder.close()
    row = json.loads(path.read_text(encoding="utf-8").splitlines()[0])
    assert row["timestamp"] == 3.5
    assert row["red_light_latched"] is True
    assert row["traffic_conditions"][0]["signal_head_id"] == "TL_D2_W"



# ---------------------------------------------------------------------------
# Green authorization gate (confidence / freshness) on every path
# ---------------------------------------------------------------------------


def _red_condition(
    distance: float,
    *,
    track_id: int | None = None,
    verified: bool = False,
    candidate_id: int | None = None,
) -> TrafficCondition:
    return TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=distance,
        signal_track_id=track_id, signal_map_verified=verified,
        signal_candidate_id=candidate_id,
    )


def _latch_d2_red(matcher, planner, *, state=None, track_id=296):
    site = site_named(matcher, "TL_D2_W")
    if state is None:
        state = ego(110.945, -148.25, 0.0, timestamp=1.0)
    red = detection(state, sibling_head(site), "red", track_id=track_id)
    mapped, = plan_once(planner, matcher, state, red)
    assert mapped.state == "red"
    assert mapped.signal_map_verified is True
    assert mapped.signal_track_id == 1026
    assert planner._red_light_signal_track_id == 1026
    return state


@pytest.mark.parametrize("timestamp", [2.5, 45.9, 46.0, 46.2, 60.0])
def test_low_confidence_green_never_authorizes_release(timestamp):
    """The gate must not widen when the 45 s red-history cache expires."""
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    _latch_d2_red(matcher, planner)

    state = ego(110.945, -148.25, 0.0, timestamp=timestamp)
    green = detection(
        state, sibling_head(site), "green", track_id=999, confidence=0.1,
    )
    mapped, = plan_once(planner, matcher, state, green)
    assert mapped.state == "unknown"
    assert mapped.signal_map_verified is False
    assert planner._red_light_world_position is not None
    assert planner.last_red_light_release is None
    assert not matcher._mapped_head_green_votes
    assert not matcher._visual_green_votes


@pytest.mark.parametrize("head_kind", ["primary", "sibling"])
def test_low_confidence_green_rejected_on_both_heads(head_kind):
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    _latch_d2_red(matcher, planner)
    head = primary_head(site) if head_kind == "primary" else sibling_head(site)
    state = ego(110.945, -148.25, 0.0, timestamp=2.5)
    green = detection(state, head, "green", track_id=999, confidence=0.1)
    mapped, = plan_once(planner, matcher, state, green)
    assert mapped.state == "unknown"
    assert planner._red_light_world_position is not None


@pytest.mark.parametrize("confidence,released", [
    (0.29, False), (0.30, True), (0.90, True),
])
def test_green_confidence_threshold_after_history_expiry(confidence, released):
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    _latch_d2_red(matcher, planner)
    state = ego(110.945, -148.25, 0.0, timestamp=46.5)
    green = detection(
        state, sibling_head(site), "green", track_id=999,
        confidence=confidence,
    )
    mapped = None
    for index in range(3):
        current = replace(state, timestamp=46.5 + index * 0.06)
        green = detection(
            current, sibling_head(site), "green", track_id=999,
            confidence=confidence,
        )
        mapped, = plan_once(planner, matcher, current, green)
    if released:
        assert mapped.state == "green"
        assert mapped.signal_map_verified is True
        assert planner._red_light_world_position is None
    else:
        assert mapped.state == "unknown"
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None


def test_stale_green_never_authorizes_after_history_expiry():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    _latch_d2_red(matcher, planner)
    state = ego(110.945, -148.25, 0.0, timestamp=46.5)
    green = detection(
        state, sibling_head(site), "green", track_id=999, is_fresh=False,
    )
    mapped, = plan_once(planner, matcher, state, green)
    assert mapped.state == "unknown"
    assert planner._red_light_world_position is not None


def test_low_confidence_green_cannot_disprove_a_verified_red():
    """The green used to contradict a red must pass the same gate."""
    matcher = CityTrafficLightMatcher.from_file()
    site = site_named(matcher, "TL_D2_W")
    state = ego(110.945, -148.25, 0.0, timestamp=1.0)
    head = sibling_head(site)
    red = detection(state, head, "red", track_id=296)
    # Displace the red bulb so an independently seen green on the same head
    # would otherwise win the relative-pixel contradiction test.
    u, v = red.signal_lit_pixel
    red = replace(red, signal_lit_pixel=(u + 70.0, v))
    green = detection(state, head, "green", track_id=999, confidence=0.1)
    mapped_red, mapped_green = observe(
        matcher, state, red, green,
    ).traffic_conditions
    assert mapped_red.state == "red"
    assert mapped_red.signal_map_verified is True
    assert mapped_red.signal_track_id == 1026
    assert mapped_green.state == "unknown"
    assert not matcher._competing_green_votes
    assert not matcher._disputed_cross_red_tracks


def test_low_confidence_green_cannot_accumulate_release_votes():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    _latch_d2_red(matcher, planner)
    state = ego(110.945, -148.25, 0.0, timestamp=2.5)
    for index in range(8):
        current = replace(state, timestamp=2.5 + index * 0.1)
        green = detection(
            current, sibling_head(site), "green", track_id=999,
            confidence=0.1,
        )
        mapped, = plan_once(planner, matcher, current, green)
        assert mapped.state == "unknown"
        assert planner._red_light_world_position is not None
    assert not matcher._mapped_head_green_votes
    assert not matcher._visual_green_votes


def test_high_confidence_cross_approach_green_still_cannot_release():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    d2_w = site_named(matcher, "TL_D2_W")
    d2_n = site_named(matcher, "TL_D2_N")
    _latch_d2_red(matcher, planner)
    state = ego(110.945, -148.25, 0.0, timestamp=2.5)
    cross = detection(state, sibling_head(d2_n), "green", track_id=888)
    for index in range(5):
        current = replace(state, timestamp=2.5 + index * 0.1)
        mapped, = plan_once(planner, matcher, current, cross)
        assert mapped.signal_track_id != d2_w["id"] or not mapped.signal_map_verified
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None


# ---------------------------------------------------------------------------
# Red identity binding: order-independent, conservative, anchor-aware
# ---------------------------------------------------------------------------


def test_verified_and_ambiguous_red_same_distance_are_order_independent():
    for observations in (
        (_red_condition(10.0, track_id=1026, verified=True),
         _red_condition(10.0, candidate_id=1026)),
        (_red_condition(10.0, candidate_id=1026),
         _red_condition(10.0, track_id=1026, verified=True)),
    ):
        planner = BasicPlanner(cruise_speed_mps=10.0)
        state = ego(0.0, 0.0, 0.0, timestamp=1.0)
        planner.plan(state, PerceptionResult(
            timestamp=1.0,
            traffic_conditions=(_red_condition(10.0, track_id=1026, verified=True),),
        ))
        assert planner._red_light_signal_track_id == 1026
        planner.plan(replace(state, timestamp=1.1), PerceptionResult(
            timestamp=1.1, traffic_conditions=observations,
        ))
        assert planner._red_light_signal_track_id == 1026
        assert planner._red_light_map_verified is True
        assert planner._red_light_candidate_id is None
        assert planner._red_light_world_position is not None


def test_repeated_red_observation_permutations_keep_verified_identity():
    import itertools

    verified = _red_condition(10.0, track_id=1026, verified=True)
    ambiguous = _red_condition(10.0, candidate_id=1026)
    identityless = _red_condition(10.0)
    for permutation in itertools.permutations((verified, ambiguous, identityless)):
        planner = BasicPlanner(cruise_speed_mps=10.0)
        state = ego(0.0, 0.0, 0.0, timestamp=1.0)
        planner.plan(state, PerceptionResult(
            timestamp=1.0,
            traffic_conditions=(_red_condition(10.0, track_id=1026, verified=True),),
        ))
        planner.plan(replace(state, timestamp=1.1), PerceptionResult(
            timestamp=1.1, traffic_conditions=permutation,
        ))
        assert planner._red_light_signal_track_id == 1026
        assert planner._red_light_map_verified is True


def test_ambiguous_copy_within_tolerance_does_not_erase_verified_identity():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    state = ego(0.0, 0.0, 0.0, timestamp=1.0)
    planner.plan(state, PerceptionResult(
        timestamp=1.0,
        traffic_conditions=(_red_condition(10.0, track_id=1026, verified=True),),
    ))
    planner.plan(replace(state, timestamp=1.1), PerceptionResult(
        timestamp=1.1,
        traffic_conditions=(
            _red_condition(10.2, candidate_id=1026),
            _red_condition(10.0, track_id=1026, verified=True),
        ),
    ))
    assert planner._red_light_signal_track_id == 1026
    assert planner._red_light_map_verified is True


def test_only_ambiguous_red_never_becomes_verified_identity():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    state = ego(0.0, 0.0, 0.0, timestamp=1.0)
    planner.plan(state, PerceptionResult(
        timestamp=1.0,
        traffic_conditions=(_red_condition(10.0, candidate_id=1026),),
    ))
    assert planner._red_light_world_position is not None
    assert planner._red_light_signal_track_id is None
    assert planner._red_light_map_verified is False
    assert planner._red_light_candidate_id == 1026

    planner.plan(replace(state, timestamp=1.1), PerceptionResult(
        timestamp=1.1,
        traffic_conditions=(_red_condition(10.0, track_id=1026, verified=True),),
    ))
    assert planner._red_light_signal_track_id == 1026
    assert planner._red_light_map_verified is True


def test_conflicting_verified_identities_at_one_anchor_clear_identity():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    state = ego(0.0, 0.0, 0.0, timestamp=1.0)
    planner.plan(state, PerceptionResult(
        timestamp=1.0,
        traffic_conditions=(_red_condition(10.0, track_id=1026, verified=True),),
    ))
    planner.plan(replace(state, timestamp=1.1), PerceptionResult(
        timestamp=1.1,
        traffic_conditions=(
            _red_condition(10.0, track_id=1027, verified=True),
            _red_condition(10.0, candidate_id=1026),
            _red_condition(10.0, track_id=1026, verified=True),
        ),
    ))
    assert planner._red_light_world_position is not None
    assert planner._red_light_signal_track_id is None
    assert planner._red_light_map_verified is False
    assert planner._red_light_candidate_id is None


def test_new_closer_anchor_does_not_inherit_the_old_identity():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    state = ego(0.0, 0.0, 0.0, timestamp=1.0)
    planner.plan(state, PerceptionResult(
        timestamp=1.0,
        traffic_conditions=(_red_condition(20.0, track_id=1026, verified=True),),
    ))
    assert planner._red_light_signal_track_id == 1026
    planner.plan(replace(state, timestamp=1.1), PerceptionResult(
        timestamp=1.1,
        traffic_conditions=(_red_condition(5.0, candidate_id=1026),),
    ))
    assert planner._red_light_world_position is not None
    assert planner._red_light_signal_track_id is None
    assert planner._red_light_map_verified is False
    assert planner._red_light_candidate_id == 1026


def test_new_closer_verified_red_replaces_the_old_identity_with_its_own():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    state = ego(0.0, 0.0, 0.0, timestamp=1.0)
    planner.plan(state, PerceptionResult(
        timestamp=1.0,
        traffic_conditions=(_red_condition(20.0, track_id=1026, verified=True),),
    ))
    planner.plan(replace(state, timestamp=1.1), PerceptionResult(
        timestamp=1.1,
        traffic_conditions=(_red_condition(5.0, track_id=1030, verified=True),),
    ))
    assert planner._red_light_signal_track_id == 1030
    assert planner._red_light_map_verified is True


def test_distant_red_does_not_replace_nearer_anchor_identity():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    state = ego(0.0, 0.0, 0.0, timestamp=1.0)
    planner.plan(state, PerceptionResult(
        timestamp=1.0,
        traffic_conditions=(_red_condition(10.0, track_id=1026, verified=True),),
    ))
    planner.plan(replace(state, timestamp=1.1), PerceptionResult(
        timestamp=1.1,
        traffic_conditions=(_red_condition(30.0, track_id=1030, verified=True),),
    ))
    assert planner._red_light_signal_track_id == 1026
    assert planner._red_light_map_verified is True
    assert planner._red_light_last_distance_m == pytest.approx(10.0)


def test_a9_shaped_same_frame_verified_and_candidate_keeps_identity():
    """Reproduce the a9 t=4.0 observation shape in both orders."""
    for observations in (
        (_red_condition(75.72, candidate_id=1026),
         _red_condition(75.72, track_id=1026, verified=True)),
        (_red_condition(75.72, track_id=1026, verified=True),
         _red_condition(75.72, candidate_id=1026)),
    ):
        planner = BasicPlanner(cruise_speed_mps=10.0)
        state = ego(41.859, -148.251, 0.0, timestamp=3.9)
        planner.plan(state, PerceptionResult(
            timestamp=3.9,
            traffic_conditions=(_red_condition(76.44, track_id=1026, verified=True),),
        ))
        assert planner._red_light_signal_track_id == 1026
        planner.plan(replace(state, timestamp=4.0), PerceptionResult(
            timestamp=4.0, traffic_conditions=observations,
        ))
        assert planner._red_light_signal_track_id == 1026
        assert planner._red_light_map_verified is True
        assert planner._red_light_candidate_id is None


def test_green_release_leaves_no_entry_restriction_active():
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(cruise_speed_mps=10.0)
    site = site_named(matcher, "TL_D2_W")
    _latch_d2_red(matcher, planner)
    state = ego(110.945, -148.25, 0.0, timestamp=46.5)
    no_entry = TrafficCondition("no_entry", "active", 0.9)
    released = False
    for index in range(3):
        current = replace(state, timestamp=46.5 + index * 0.06)
        green = detection(current, sibling_head(site), "green", track_id=999)
        _mapped_green, mapped_no_entry = plan_once(
            planner, matcher, current, green, no_entry,
        )
        if planner._red_light_world_position is None:
            released = True
            break
    assert released
    assert mapped_no_entry is no_entry
    assert planner.last_speed_limit_sources["traffic_mps"] == 0.0
