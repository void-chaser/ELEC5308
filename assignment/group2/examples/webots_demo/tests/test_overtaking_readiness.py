import importlib.util
from pathlib import Path
from types import SimpleNamespace

PATH = Path(__file__).resolve().parents[1] / 'controllers' / 'group2_demo' / 'overtaking_readiness.py'
spec = importlib.util.spec_from_file_location('overtaking_readiness', PATH)
mod = importlib.util.module_from_spec(spec)
import sys

sys.modules[spec.name] = mod
spec.loader.exec_module(mod)


def advisor(stage='READY', valid=True):
    return SimpleNamespace(_overtaking_stage=stage, graph={'lane_change_map': {'valid': valid}})


def lead():
    return SimpleNamespace(lead_id='car1', distance_m=18.0, speed_mps=3.0)


def test_missing_authority_fails_closed():
    result = mod.audit_overtaking_readiness(advisor=advisor(), lead=lead(), now_s=10.0)
    assert not result.ready
    assert 'production_route_candidate_missing' in result.blockers
    assert 'target_lane_observation_missing' in result.blockers


def test_missing_lead_fails_closed():
    result = mod.audit_overtaking_readiness(advisor=advisor(), lead=None, now_s=10.0)
    assert not result.ready
    assert 'tracked_lead_missing' in result.blockers


def test_invalid_map_fails_closed():
    result = mod.audit_overtaking_readiness(advisor=advisor(valid=False), lead=lead(),
        route_candidate=object(), target_observation=object(), now_s=10.0)
    assert not result.ready
    assert 'validated_lane_change_map_missing' in result.blockers


def test_return_requires_clearance():
    result = mod.audit_overtaking_readiness(advisor=advisor('AWAITING_RETURN'), lead=lead(),
        route_candidate=object(), target_observation=object(), now_s=10.0)
    assert not result.ready
    assert 'passing_clearance_unverified' in result.blockers


def test_ready_is_diagnostic_only():
    result = mod.audit_overtaking_readiness(advisor=advisor(), lead=lead(),
        route_candidate=object(), target_observation=object(), now_s=10.0)
    assert result.ready
    assert result.blockers == ()
