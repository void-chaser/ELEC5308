"""Visual stop contract: path start, reference point and body front.

Measured on a real north-route cycle (20261107-round7/path-contract-01):
the executed path started 7.326 m ahead of the reference point and ended
22.604 m ahead; its arc length was 15.278 m.  "usable" is first point to last
point, not reference to end, and the 7.326 m lead-in is already larger than the
3.6775 m front extent.  That is why "no front subtraction" is not a fixed
3.68 m of slack: the lead-in covers the body, and subtracting the full extent
again would double-count it.

The contract: the reference budget is usable - margin - deficit, where
deficit = max(front_extent - lead_in, 0).  The body then stops at least margin
before the path end, and no length is credited beyond the real path.
"""

from __future__ import annotations

import pytest

from group2_autonomy.planning.basic_planner import BasicPlanner

DELAY_S = 0.3
DECEL_MPS2 = 1.5
MARGIN_M = 2.0
FRONT_EXTENT_M = 3.6775
USABLE_M = 15.278


def _planner() -> BasicPlanner:
    return BasicPlanner(
        road_only_vision=True,
        front_overhang_m=FRONT_EXTENT_M,
        road_only_stop_margin_m=MARGIN_M,
        road_only_stop_decel_mps2=DECEL_MPS2,
        road_only_control_delay_s=DELAY_S,
    )


def _stop_distance(speed_mps: float) -> float:
    return speed_mps * DELAY_S + speed_mps * speed_mps / (2.0 * DECEL_MPS2)


def _cap(planner: BasicPlanner, usable_m: float, lead_in_m: float,
         front_extent_m: float) -> float:
    return planner._road_only_visual_speed_cap(
        usable_m, 0.0, margin_m=MARGIN_M, lead_in_m=lead_in_m,
        front_extent_m=front_extent_m)


def test_forward_length_runs_from_the_first_point_to_the_last() -> None:
    planner = _planner()
    assert planner._road_only_forward_length_m(
        ((7.326, 0.0), (22.604, 0.0))) == pytest.approx(15.278, abs=1e-9)
    # The same fixed world end after the ego moved 3 m: the path's own length
    # is unchanged; the reference-to-end distance is what shrinks.
    assert planner._road_only_forward_length_m(
        ((3.0, 0.0), (18.278, 0.0))) == pytest.approx(15.278, abs=1e-9)


@pytest.mark.parametrize("lead_in_m", [0.0, 1.6775, 3.0, 7.326])
def test_the_body_keeps_the_declared_margin_before_the_path_end(lead_in_m: float) -> None:
    planner = _planner()
    speed = _cap(planner, USABLE_M, lead_in_m, FRONT_EXTENT_M)
    travelled = _stop_distance(speed)
    # Independent geometry: end is lead_in + usable ahead of the reference, and
    # the body front is FRONT_EXTENT ahead of the reference.
    front_remaining = lead_in_m + USABLE_M - FRONT_EXTENT_M - travelled
    assert front_remaining == pytest.approx(
        max(lead_in_m + MARGIN_M - FRONT_EXTENT_M, MARGIN_M), abs=1e-6)
    assert front_remaining >= MARGIN_M - 1e-6


def test_a_path_starting_at_the_reference_keeps_exactly_two_metres() -> None:
    planner = _planner()
    speed = _cap(planner, USABLE_M, 0.0, FRONT_EXTENT_M)
    assert _stop_distance(speed) + FRONT_EXTENT_M + MARGIN_M == pytest.approx(
        USABLE_M, abs=1e-9)


def test_without_any_front_extent_the_body_crosses_the_end() -> None:
    planner = _planner()
    speed = _cap(planner, USABLE_M, 0.0, 0.0)
    crossing = _stop_distance(speed) + FRONT_EXTENT_M - USABLE_M
    assert crossing == pytest.approx(FRONT_EXTENT_M - MARGIN_M, abs=1e-9)
    assert crossing > 0.0


def test_the_front_offset_is_accounted_for_exactly_once_at_zero_lead_in() -> None:
    planner = _planner()
    speed = _cap(planner, USABLE_M, 0.0, FRONT_EXTENT_M)
    route_reference_distance = _stop_distance(speed) + FRONT_EXTENT_M + MARGIN_M
    assert route_reference_distance == pytest.approx(USABLE_M, abs=1e-9)
    assert USABLE_M - MARGIN_M - FRONT_EXTENT_M == pytest.approx(
        _stop_distance(speed), abs=1e-9)


def test_a_large_lead_in_is_not_credited_and_needs_no_extra_reduction() -> None:
    planner = _planner()
    with_front = _cap(planner, USABLE_M, 7.326, FRONT_EXTENT_M)
    without_front = _cap(planner, USABLE_M, 7.326, 0.0)
    # The real lead-in already covers the body, so the body rule changes nothing
    # here; the cap is still the accepted usable - margin curve.
    assert with_front == pytest.approx(without_front, abs=1e-9)
    assert USABLE_M - MARGIN_M == pytest.approx(_stop_distance(with_front), abs=1e-9)


def test_a_small_lead_in_reduces_the_cap() -> None:
    planner = _planner()
    assert _cap(planner, USABLE_M, 0.0, FRONT_EXTENT_M) < _cap(
        planner, USABLE_M, 7.326, FRONT_EXTENT_M)


def test_a_short_path_cannot_offer_a_positive_visual_cap() -> None:
    planner = _planner()
    assert _cap(planner, MARGIN_M + FRONT_EXTENT_M - 0.01, 0.0,
                FRONT_EXTENT_M) == 0.0
    positive = _cap(planner, MARGIN_M + FRONT_EXTENT_M + 1.0, 0.0,
                    FRONT_EXTENT_M)
    assert positive > 0.0
    assert _stop_distance(positive) <= 1.0 + 1e-9
