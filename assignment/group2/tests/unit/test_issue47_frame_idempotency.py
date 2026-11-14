"""Issue #47: one observation frame advances a green confirmation once.

The matcher collects multi-frame GREEN evidence before it may release a
latched RED. That evidence must be a property of *observation frames*:

* repeated apply() of one frame is one confirmation, not three;
* a diagnostic query must not advance, reset or discard votes;
* two trackers on the same physical lamp still provide one confirmation;
* two physical heads of one signal keep separate confirmation state;
* a rewound clock, an observation gap and a new simulation each start a new
  episode instead of borrowing the old count.

The control assertions use the real checked-in multi-head layout, the real
CityTrafficLightMatcher and the public BasicPlanner.plan().
"""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest
from examples.webots_demo.controllers.group2_demo.traffic_light_map import (
    CityTrafficLightMatcher,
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
LAMP_HEIGHTS_M = {"red": 4.978, "yellow": 4.408, "green": 3.838}


def frame(timestamp: float) -> ImageFrame:
    return ImageFrame(
        image=np.zeros((H, W, 3), dtype=np.uint8),
        timestamp=timestamp,
        frame_id=1,
        camera_info=CAMERA,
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
    lit_offset: tuple[float, float] = (0.0, 0.0),
    bbox_shift: tuple[float, float] = (0.0, 0.0),
) -> TrafficCondition:
    u, v = project(state, head, colour)
    lx, ly = u + lit_offset[0], v + lit_offset[1]
    x, y = bbox_shift
    if colour == "green":
        bbox = (u - 30 + x, v - 90 + y, u + 30 + x, v + 40 + y)
    else:
        bbox = (u - 30 + x, v - 40 + y, u + 30 + x, v + 100 + y)
    return TrafficCondition(
        "traffic_light",
        colour,
        confidence,
        distance_m=3.0,
        bounding_box=bbox,
        signal_track_id=track_id,
        signal_lit_pixel=(lx, ly),
        is_fresh=is_fresh,
    )


def observe(
    matcher: CityTrafficLightMatcher,
    state: VehicleState,
    *conditions,
):
    return matcher.apply(
        state,
        frame(state.timestamp),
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
):
    perception = observe(matcher, state, *conditions)
    planner.plan(state, perception)
    return perception.traffic_conditions


def d2_latched() -> tuple[CityTrafficLightMatcher, BasicPlanner, dict]:
    """Return the recorded D2 pose with a map-verified RED latch on 1026."""
    matcher = CityTrafficLightMatcher.from_file()
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    site = site_named(matcher, "TL_D2_W")
    far = ego(104.315, -137.751, -0.0001, timestamp=49.0)
    mapped, = plan_once(
        planner, matcher, far,
        detection(far, site["heads"][0], "red", track_id=296),
    )
    assert mapped.state == "red"
    assert mapped.signal_map_verified is True
    assert mapped.signal_track_id == site["id"] == 1026
    assert planner._red_light_world_position is not None
    assert planner._red_light_signal_track_id == 1026
    return matcher, planner, site


def mapped_head_record(matcher, site: dict, head: dict):
    return matcher._mapped_head_green_votes.get((site["id"], head["head_id"]))


def run_sibling_release(diagnose_after_apply: bool):
    """Run the D2 sibling-head GREEN sequence and return per-frame evidence."""
    matcher, planner, site = d2_latched()
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    sibling = site["heads"][1]
    evidence = []
    for index in range(6):
        timestamp = 50.5 + index * 0.1
        state = replace(stop, timestamp=timestamp)
        green = detection(state, sibling, "green", track_id=999)
        mapped, = plan_once(planner, matcher, state, green)
        if diagnose_after_apply:
            # The recorded demo queries the association after apply() at the
            # same timestamp. Call it repeatedly to model several log fields.
            for _ in range(3):
                matcher.matching_site_detail(state, frame(timestamp), green)
        record = mapped_head_record(matcher, site, sibling)
        evidence.append({
            "frame": index,
            "timestamp": timestamp,
            "state": mapped.state,
            "signal_id": mapped.signal_track_id,
            "verified": mapped.signal_map_verified,
            "count": None if record is None else record["count"],
            "first_time": None if record is None else record["first_time"],
            "latched": planner._red_light_world_position is not None,
            "release": planner.last_red_light_release,
        })
    return matcher, planner, evidence


# ---------------------------------------------------------------------------
# 1-2. Same-frame diagnostic queries and repeated apply()
# ---------------------------------------------------------------------------


def test_diagnostic_query_after_apply_matches_the_undiagnosed_release_sequence():
    _matcher, _planner, plain = run_sibling_release(False)
    _matcher2, _planner2, diagnosed = run_sibling_release(True)

    # Byte-for-byte the same effective match, latch and release decisions.
    assert plain == diagnosed
    assert [entry["state"] for entry in plain] == [
        "unknown", "unknown", "green", "green", "green", "green",
    ]
    assert [entry["count"] for entry in plain] == [1, 2, 3, 4, 5, 6]
    assert plain[2]["release"] is not None
    assert plain[2]["release"]["reason"] == "map_verified_same_signal_green"
    assert plain[2]["signal_id"] == 1026
    # Nothing before the third fresh frame may release.
    assert plain[0]["latched"] is True and plain[1]["latched"] is True


def test_repeated_apply_of_one_frame_is_a_single_confirmation():
    matcher, planner, site = d2_latched()
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    sibling = site["heads"][1]
    green = detection(stop, sibling, "green", track_id=999)

    for _repeat in range(5):
        mapped, = plan_once(planner, matcher, stop, green)
        record = mapped_head_record(matcher, site, sibling)
        assert record["count"] == 1
        assert record["first_time"] == 50.5
        assert mapped.state == "unknown"
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None

    # Only genuinely new observation timestamps may advance the counter.
    for index, timestamp in enumerate((50.6, 50.7)):
        state = replace(stop, timestamp=timestamp)
        mapped, = plan_once(
            planner, matcher, state,
            detection(state, sibling, "green", track_id=999),
        )
        record = mapped_head_record(matcher, site, sibling)
        assert record["count"] == index + 2
        if index == 0:
            assert mapped.state == "unknown"
            assert planner._red_light_world_position is not None
    assert mapped.state == "green"
    assert planner._red_light_world_position is None
    assert planner.last_red_light_release["reason"] == (
        "map_verified_same_signal_green"
    )


def test_repeated_apply_does_not_inflate_the_learned_yellow_pair():
    matcher = CityTrafficLightMatcher.from_file()
    site = site_named(matcher, "TL_D2_W")
    approach = ego(95.0, -148.25, 0.0, timestamp=5.0)
    primary, sibling = site["heads"]
    for _repeat in range(3):
        observe(
            matcher, approach,
            detection(approach, primary, "yellow", track_id=11),
            detection(approach, sibling, "yellow", track_id=12),
        )
        # One frame is one vote, even when apply() is called repeatedly and
        # even though both physical heads are observed in it.
        assert matcher._paired_approach_heads[11]["count"] == 1
        assert matcher._paired_approach_heads[12]["count"] == 1
    later = replace(approach, timestamp=5.1)
    observe(
        matcher, later,
        detection(later, primary, "yellow", track_id=11),
        detection(later, sibling, "yellow", track_id=12),
    )
    assert matcher._paired_approach_heads[11]["count"] == 2
    assert matcher._paired_approach_heads[12]["count"] == 2


# ---------------------------------------------------------------------------
# 3-5. Duplicate trackers, order and repeated detections
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("order", [(0, 1), (1, 0)])
def test_two_trackers_on_one_physical_head_confirm_once_per_frame(order):
    matcher, planner, site = d2_latched()
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    sibling = site["heads"][1]
    trackers = (800, 801)
    release = None
    for index in range(4):
        timestamp = 50.5 + index * 0.1
        state = replace(stop, timestamp=timestamp)
        # Two detector identities on the same physical lamp. The second one
        # adds a small jitter, as a real duplicate detection would.
        pair = tuple(
            detection(
                state, sibling, "green",
                track_id=trackers[slot],
                lit_offset=((0.0, 0.0) if slot == 0 else (2.0, 1.0)),
                bbox_shift=((0.0, 0.0) if slot == 0 else (4.0, 2.0)),
            )
            for slot in order
        )
        mapped_first, mapped_second = plan_once(planner, matcher, state, *pair)
        record = mapped_head_record(matcher, site, sibling)
        assert record["count"] == index + 1
        if index < 2:
            for mapped in (mapped_first, mapped_second):
                assert mapped.state == "unknown"
                assert mapped.signal_map_verified is False
            assert planner._red_light_world_position is not None
        else:
            for mapped in (mapped_first, mapped_second):
                assert mapped.state == "green"
                assert mapped.signal_map_verified is True
                assert mapped.signal_track_id == site["id"]
                assert mapped.signal_head_id == sibling["head_id"]
        if planner.last_red_light_release is not None:
            release = planner.last_red_light_release
            assert index == 2
    assert planner._red_light_world_position is None
    assert release is not None
    assert release["reason"] == "map_verified_same_signal_green"


def test_same_track_green_confirmation_survives_diagnostic_queries():
    def run(diagnose_after_apply):
        matcher, planner, site = d2_latched()
        primary = site["heads"][0]
        states = []
        for index in range(5):
            timestamp = 49.1 + index * 0.1
            state = ego(104.315, -137.751, -0.0001, timestamp=timestamp)
            green = detection(state, primary, "green", track_id=296)
            mapped, = plan_once(planner, matcher, state, green)
            if diagnose_after_apply:
                for _ in range(3):
                    matcher.matching_site_detail(state, frame(timestamp), green)
            record = matcher._visual_green_votes.get(296)
            states.append((
                mapped.state,
                mapped.signal_track_id,
                None if record is None else record["count"],
                planner._red_light_world_position is None,
            ))
        return matcher, planner, states

    _m1, _p1, plain = run(False)
    _m2, _p2, diagnosed = run(True)
    assert plain == diagnosed
    assert [entry[2] for entry in plain] == [1, 2, 3, 4, 5]
    assert plain[0][0] == "unknown" and plain[1][0] == "unknown"
    assert plain[2][0] == "green" and plain[2][3] is True


# ---------------------------------------------------------------------------
# 6. Different physical heads keep independent confirmation state
# ---------------------------------------------------------------------------


def test_two_physical_heads_do_not_share_confirmation_counters():
    matcher, planner, site = d2_latched()
    primary, sibling = site["heads"][0], site["heads"][1]
    stop = ego(95.0, -148.25, 0.0, timestamp=50.5)
    release = None
    for index in range(3):
        timestamp = 50.5 + index * 0.1
        state = replace(stop, timestamp=timestamp)
        # The primary head uses the tracker that emitted its RED, so it takes
        # the authenticated same-track path; the sibling head has no RED
        # history and takes the mapped-head path. Separate counters mean two
        # confirmations per frame cannot look like four.
        mapped_primary, mapped_sibling = plan_once(
            planner, matcher, state,
            detection(state, primary, "green", track_id=296),
            detection(state, sibling, "green", track_id=902),
        )
        primary_record = matcher._visual_green_votes[296]
        sibling_record = mapped_head_record(matcher, site, sibling)
        assert primary_record["count"] == index + 1
        assert sibling_record["count"] == index + 1
        assert (site["id"], primary["head_id"]) != (
            site["id"], sibling["head_id"]
        )
        if index < 2:
            for mapped in (mapped_primary, mapped_sibling):
                assert mapped.state == "unknown"
            assert planner._red_light_world_position is not None
        if planner.last_red_light_release is not None:
            release = planner.last_red_light_release
            assert index == 2
    assert planner._red_light_world_position is None
    assert release is not None
    assert release["reason"] == "map_verified_same_signal_green"


# ---------------------------------------------------------------------------
# 7. Rewind, gap and restart cannot lend old votes to a new episode
# ---------------------------------------------------------------------------


def test_rewound_clock_clears_old_confirmation_votes():
    matcher, planner, site = d2_latched()
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    sibling = site["heads"][1]
    for index in range(2):
        timestamp = 50.5 + index * 0.1
        state = replace(stop, timestamp=timestamp)
        plan_once(
            planner, matcher, state,
            detection(state, sibling, "green", track_id=999),
        )
    assert mapped_head_record(matcher, site, sibling)["count"] == 2

    # The simulation clock jumps back. The matcher must drop the red history
    # and both green counters instead of carrying two votes into the new
    # episode. A RED at the rewound time re-establishes the map evidence.
    rewound = replace(stop, timestamp=40.0)
    mapped_red, = plan_once(
        planner, matcher, rewound,
        detection(rewound, site["heads"][0], "red", track_id=296),
    )
    assert mapped_red.state == "red"
    assert mapped_red.signal_map_verified is True
    assert mapped_head_record(matcher, site, sibling) is None
    assert matcher._visual_green_votes == {}
    assert set(matcher._red_sites) == {site["id"]}
    assert matcher._red_sites[site["id"]] == 40.0

    # Three genuinely new frames are required again; the old two votes must
    # not turn the first frame into a confirmation. Waiting past the 1.25 s
    # physical RED conflict window keeps this a normal release sequence.
    release = None
    for index in range(3):
        timestamp = 41.3 + index * 0.1
        state = replace(stop, timestamp=timestamp)
        mapped, = plan_once(
            planner, matcher, state,
            detection(state, sibling, "green", track_id=999),
        )
        record = mapped_head_record(matcher, site, sibling)
        assert record["count"] == index + 1
        assert record["first_time"] == 41.3
        if index < 2:
            assert mapped.state == "unknown"
            assert planner._red_light_world_position is not None
        else:
            assert mapped.state == "green"
            release = planner.last_red_light_release
    assert release is not None
    assert release["reason"] == "map_verified_same_signal_green"


def test_observation_gap_restarts_the_sibling_confirmation():
    matcher, planner, site = d2_latched()
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    sibling = site["heads"][1]
    for index, timestamp in enumerate((50.5, 50.6)):
        state = replace(stop, timestamp=timestamp)
        plan_once(
            planner, matcher, state,
            detection(state, sibling, "green", track_id=999),
        )
        assert mapped_head_record(matcher, site, sibling)["count"] == index + 1

    late = replace(stop, timestamp=51.2)  # 0.6 s > the 0.5 s sibling gap
    mapped, = plan_once(
        planner, matcher, late,
        detection(late, sibling, "green", track_id=999),
    )
    record = mapped_head_record(matcher, site, sibling)
    assert mapped.state == "unknown"
    assert record["count"] == 1
    assert record["first_time"] == 51.2
    assert planner._red_light_world_position is not None


def test_restarted_simulation_does_not_inherit_confirmation_votes():
    _matcher, _planner, site = d2_latched()
    fresh = CityTrafficLightMatcher.from_file()
    snapshot = fresh.control_state_snapshot()
    assert snapshot["mapped_head_green_votes"] == {}
    assert snapshot["visual_green_votes"] == {}
    assert fresh._red_sites == {}
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    restart_planner = BasicPlanner(cruise_speed_mps=10.0)
    mapped, = plan_once(
        restart_planner, fresh, stop,
        detection(stop, site["heads"][1], "green", track_id=999),
    )
    # With no cached RED there is nothing to release: the visible GREEN is a
    # fresh ordinary association, never a continuation of a vote count. A
    # restarted matcher owns no inherited confirmation state.
    assert mapped.state == "green"
    assert mapped.signal_map_verified is True
    assert fresh._mapped_head_green_votes == {}
    assert fresh._visual_green_votes == {}
    assert restart_planner._red_light_world_position is None
    assert restart_planner.last_red_light_release is None


# ---------------------------------------------------------------------------
# 8. Same-signal fresh RED still vetoes a repeated GREEN in one frame
# ---------------------------------------------------------------------------


def test_repeated_conflicting_red_green_frame_never_releases():
    matcher, planner, site = d2_latched()
    primary, sibling = site["heads"][0], site["heads"][1]
    # Both heads are visible here, so the two colours are a real same-frame
    # same-signal conflict rather than a geometry dropout.
    stop = ego(95.0, -148.25, 0.0, timestamp=50.0)
    red = detection(stop, primary, "red", track_id=300)
    green = detection(stop, sibling, "green", track_id=999)
    for _repeat in range(5):
        mapped_red, mapped_green = plan_once(planner, matcher, stop, red, green)
        assert mapped_red.state == "red"
        assert mapped_red.signal_map_verified is True
        assert mapped_red.signal_track_id == site["id"]
        assert mapped_green.state == "unknown"
        assert mapped_green.signal_map_verified is False
        # A conflicting fresh RED is rejected before any GREEN vote exists.
        assert mapped_head_record(matcher, site, sibling) is None
        assert planner._red_light_world_position is not None
        assert planner.last_red_light_release is None

    # After the 1.25 s physical RED conflict window, only three genuinely new
    # GREEN frames may confirm. Repeating the conflicting frame did not.
    release = None
    for index in range(3):
        timestamp = 51.3 + index * 0.1
        state = replace(stop, timestamp=timestamp)
        mapped, = plan_once(
            planner, matcher, state,
            detection(state, sibling, "green", track_id=999),
        )
        record = mapped_head_record(matcher, site, sibling)
        assert record["count"] == index + 1
        if index < 2:
            assert mapped.state == "unknown"
            assert planner._red_light_world_position is not None
        else:
            assert mapped.state == "green"
            release = planner.last_red_light_release
    assert release is not None
    assert release["reason"] == "map_verified_same_signal_green"


# ---------------------------------------------------------------------------
# 9. Read-only diagnostics
# ---------------------------------------------------------------------------


def test_diagnose_and_snapshot_are_read_only():
    matcher, planner, site = d2_latched()
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    sibling = site["heads"][1]
    green = detection(stop, sibling, "green", track_id=999)
    plan_once(planner, matcher, stop, green)

    release = planner.last_red_light_release
    sources = dict(planner.last_speed_limit_sources)
    before = matcher.control_state_snapshot()
    confirmations = matcher.green_confirmation_state()
    assert before["mapped_head_green_votes"][
        f"{site['id']}|{sibling['head_id']}"
    ]["count"] == 1

    probes = (
        green,
        detection(stop, sibling, "red", track_id=300),
        detection(stop, sibling, "green", track_id=998, confidence=0.29),
        detection(stop, sibling, "green", track_id=997, is_fresh=False),
    )
    for probe in probes:
        for _ in range(2):
            matcher.diagnose(stop, frame(50.5), probe)
            matcher.diagnose(stop, frame(50.5), probe)
        matcher.expected_approach_phase(stop)

    assert matcher.control_state_snapshot() == before
    assert matcher.green_confirmation_state() == confirmations
    assert planner._red_light_world_position is not None
    assert planner.last_red_light_release is release
    assert planner.last_speed_limit_sources == sources

    # The control entry point itself is idempotent for the same frame: a
    # caller that logs through matching_site_detail cannot delay release.
    matcher.matching_site_detail(stop, frame(50.5), green)
    matcher.matching_site_detail(stop, frame(50.5), green)
    assert matcher.control_state_snapshot() == before


def test_snapshot_returns_copies_not_control_records():
    matcher, _planner, site = d2_latched()
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    sibling = site["heads"][1]
    observe(
        matcher, stop,
        detection(stop, sibling, "green", track_id=999),
    )
    snapshot = matcher.control_state_snapshot()
    key = f"{site['id']}|{sibling['head_id']}"
    snapshot["mapped_head_green_votes"][key]["count"] = 99
    assert mapped_head_record(matcher, site, sibling)["count"] == 1


# ---------------------------------------------------------------------------
# 10. Every confirmation counter shares the same advancement rule
# ---------------------------------------------------------------------------


def test_every_confirmation_counter_advances_once_per_observation():
    matcher = CityTrafficLightMatcher.from_file()
    cases = (
        ("_mapped_head_green_votes", {"map_id": 1026, "head_id": "TL_D2_W"}, 0.5),
        ("_visual_green_votes", {"map_id": 1026, "head_id": "TL_D2_W"}, 0.3),
        ("_paired_green_votes", {"map_id": 1026}, 0.4),
        ("_paired_approach_heads", {"map_id": 1026}, 20.0),
        ("_competing_green_votes", {"site_id": 1026, "red_source_id": 7}, 0.65),
    )
    for name, identity, gap in cases:
        store = getattr(matcher, name)
        key = (name, 1)
        first = matcher._advance_confirmation(store, key, 10.0, identity, gap)
        assert first["count"] == 1
        duplicate = matcher._advance_confirmation(store, key, 10.0, identity, gap)
        assert duplicate["count"] == 1
        assert store[key]["count"] == 1
        second = matcher._advance_confirmation(store, key, 10.1, identity, gap)
        assert second["count"] == 2
        preview = matcher._advance_confirmation(
            store, key, 10.2, identity, gap, commit=False
        )
        assert preview["count"] == 3
        assert store[key]["count"] == 2
        late = 10.2 + gap + 0.01
        restarted = matcher._advance_confirmation(store, key, late, identity, gap)
        assert restarted["count"] == 1
        assert restarted["first_time"] == late
        rewound = matcher._advance_confirmation(store, key, 9.0, identity, gap)
        assert rewound["count"] == 1
        changed = matcher._advance_confirmation(
            store, key, 9.5, {"map_id": 2}, gap
        )
        assert changed["count"] == 1
