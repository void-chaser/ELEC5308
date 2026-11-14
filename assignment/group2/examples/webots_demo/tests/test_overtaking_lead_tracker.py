"""Unit checks for fail-closed lead perception integration."""
import ast
from pathlib import Path
from types import SimpleNamespace

from examples.webots_demo.controllers.group2_demo.overtaking_lead_tracker import (
    OvertakingLeadTracker,
)


def det(*, distance=20, t=1.0, lateral=(-0.4, 0.4), visible=True, fresh=True, track=7):
    return SimpleNamespace(class_name="car", tracking_id=track, distance_m=distance,
                           lateral_bounds_m=lateral, observed_at=t,
                           ground_contact_visible=visible, is_fresh=fresh)


def test_lead_distance_and_speed_from_two_fresh_frames():
    tracker = OvertakingLeadTracker()
    first = tracker.update([det()], now_s=1.0, ego_speed_mps=10)
    second = tracker.update([det(distance=19.5, t=1.1)], now_s=1.1, ego_speed_mps=10)
    assert first.speed_mps is None
    assert second.lead_id == "7"
    assert abs(second.speed_mps - 5) < 1e-6


def test_reject_untrusted_geometry_and_stale_observations():
    tracker = OvertakingLeadTracker()
    assert tracker.update([det(visible=False)], now_s=1, ego_speed_mps=10) is None
    assert tracker.update([det(lateral=(-2, 0.3))], now_s=1, ego_speed_mps=10) is None
    assert tracker.update([det()], now_s=2, ego_speed_mps=10) is None
    assert tracker.update([det(fresh=False)], now_s=1, ego_speed_mps=10) is None


def test_reused_frame_does_not_fabricate_speed():
    tracker = OvertakingLeadTracker()
    tracker.update([det()], now_s=1, ego_speed_mps=10)
    assert tracker.update([det()], now_s=1.05, ego_speed_mps=10).speed_mps is None


def test_main_hook_keeps_overtaking_route_disabled():
    path = Path(__file__).resolve().parents[1] / "controllers/group2_demo/group2_demo.py"
    text = path.read_text()
    ast.parse(text)
    assert "overtaking_lead_tracker.update(" in text
    assert "outbound_route_authorized=False" in text
    assert "return_route_authorized=False" in text
    assert "lead_passed_with_clearance=False" in text
    assert "submit_overtaking_handoff(" not in text
