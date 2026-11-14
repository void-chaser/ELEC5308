"""Regression: a crossing-road green cannot inherit the ego red signal ID."""

import sys
from pathlib import Path
from types import SimpleNamespace

CONTROLLERS = Path(__file__).resolve().parents[1] / "controllers" / "group2_demo"
sys.path.insert(0, str(CONTROLLERS))

from traffic_light_map import CityTrafficLightMatcher


def test_cross_approach_green_cannot_inherit_prior_red_identity(monkeypatch):
    matcher = CityTrafficLightMatcher.__new__(CityTrafficLightMatcher)
    matcher._red_sites = {1004: 1.0}
    ego_site = {"id": 1004, "name": "TL_B3_S"}
    crossing_site = {"id": 1005, "name": "TL_B3_W"}
    # The crossing lamp projects onto the very same image region. It must
    # compete for ambiguity despite not facing the ego direction.
    candidates = [
        {"site": ego_site, "eligible": True, "distance": 25.0,
         "pixel": (600.0, 300.0), "edge_error_px": (0.0, 0.0)},
        {"site": crossing_site, "eligible": False, "distance": 22.0,
         "pixel": (600.0, 300.0), "edge_error_px": (0.0, 0.0)},
    ]
    monkeypatch.setattr(
        matcher, "_candidate_geometry",
        lambda state, frame, condition: ((1280, 720, candidates), "projected"),
    )
    frame = SimpleNamespace(timestamp=2.0)
    condition = SimpleNamespace(
        state="green",
        bounding_box=(590, 290, 610, 310),
        signal_lit_pixel=None,
    )
    match, info = matcher.matching_site_detail(None, frame, condition)
    assert match is None
    assert info["reason"] == "green_not_same_map_signal"
