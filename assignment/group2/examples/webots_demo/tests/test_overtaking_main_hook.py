"""Regression checks for the conservative Webots overtaking hook."""
import ast
from pathlib import Path


def test_main_overtaking_hook_is_fail_closed():
    path = Path(__file__).resolve().parents[1] / "controllers/group2_demo/group2_demo.py"
    source = path.read_text()
    ast.parse(source)
    assert "overtaking_planner.update(" in source
    assert "outbound_route_authorized=False" in source
    assert "return_route_authorized=False" in source
    assert "lead_passed_with_clearance=False" in source
    assert "submit_overtaking_handoff(" not in source
