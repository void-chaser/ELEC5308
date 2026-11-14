"""Unit tests for conservative, read-only execution status."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

PATH = (Path(__file__).resolve().parents[1] / "controllers" / "group2_demo"
        / "overtaking_execution_monitor.py")
spec = importlib.util.spec_from_file_location("overtaking_execution_monitor", PATH)
import sys

mod = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = mod
spec.loader.exec_module(mod)


def advisor(stage="OUTBOUND_ACTIVE", epoch=5):
    return SimpleNamespace(_overtaking_stage=stage, route_epoch=epoch,
                           route={"edges": [{"type": "change_left", "edge_key": "5:1"}]},
                           completed_edge_keys=set())


def test_no_fabricated_completion():
    result = mod.observe_overtaking_execution(advisor())
    assert not result.completion_verified
    assert result.reason == "waiting_for_bridge_feedback"


def test_wrong_epoch_rejected():
    a = advisor()
    a.completed_edge_keys.add("5:1")
    result = mod.observe_overtaking_execution(a, completed_change_edge={"route_epoch": 4, "edge_key": "5:1"})
    assert not result.completion_verified


def test_trusted_feedback_recognized():
    a = advisor()
    a.completed_edge_keys.add("5:1")
    result = mod.observe_overtaking_execution(a, completed_change_edge={"route_epoch": 5, "edge_key": "5:1"})
    assert result.completion_verified


def test_no_active_route_cannot_complete():
    result = mod.observe_overtaking_execution(advisor(stage="AWAITING_RETURN"), completed_change_edge={"route_epoch": 5, "edge_key": "5:1"})
    assert not result.completion_verified
