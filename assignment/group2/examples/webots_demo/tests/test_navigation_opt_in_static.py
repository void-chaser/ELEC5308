"""Static guard against making the shared Webots controller nav-only by default."""

from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]


def test_city_world_selects_the_native_demo_entry():
    """Opening the promoted world must be enough; no script or variable is needed."""
    city = (WEBOTS / "worlds" / "group2_city_demo.wbt")
    if not city.exists():
        pytest.skip("City World is not present in this incremental patch workspace")
    text = city.read_text(encoding="utf-8")
    assert '"vision_navigation"' in text
    assert '"demo"' in text
    assert "navigation_guidance" not in text
    assert 'window "group2_navigation_map"' in text


def test_legacy_world_keeps_the_navigation_guidance_opt_in():
    """The preserved baseline still opts into the older navigation_guidance mode."""
    legacy = WEBOTS / "worlds" / "group2_city_demo_baseline.wbt"
    if not legacy.exists():
        pytest.skip("Legacy city world is not present in this workspace")
    text = legacy.read_text(encoding="utf-8")
    assert '"navigation_guidance"' in text
    assert 'window "group2_navigation_map"' in text


def test_shared_controller_does_not_force_bridge_in_old_worlds():
    controller = WEBOTS / "controllers" / "group2_demo" / "group2_demo.py"
    if not controller.exists():
        pytest.skip("Integrated group2_demo.py is owned by the local merged repo")
    text = controller.read_text(encoding="utf-8")
    # Navigation stays opt-in from the world's controller arguments. The decision moved from an
    # inline expression to the shared run-mode function when road-only was added, so the guard
    # follows the wiring instead of one literal expression.
    assert "resolve_run_mode(sys.argv[1:])" in text
    assert 'navigation_enabled = run_mode["navigation_enabled"]' in text
    assert "if navigation_enabled" in text
    assert "else planner" in text
    assert "if navigation_advisor is not None:" in text
    assert "navigation_planner = NavigationPlannerBridge(planner)" not in text
