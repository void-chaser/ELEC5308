from types import SimpleNamespace

from examples.webots_demo.controllers.group2_demo.overtaking_lifecycle_coordinator import (
    OvertakingLifecycleCoordinator,
)


def advisor(stage, epoch=1, key="edge", completed=()):
    return SimpleNamespace(_overtaking_stage=stage, route_epoch=epoch,
        route={"edges": [{"type":"change_left", "edge_key":key}]},
        completed_edge_keys=set(completed))

def bridge(active=None):
    return SimpleNamespace(active_change_request=active)

def test_ready_fail_closed():
    c=OvertakingLifecycleCoordinator()
    assert not c.update(advisor("READY"), bridge()).blocked
    assert c.update(advisor("BOGUS"), bridge()).blocked

def test_outbound_completion_requires_exact_bridge_feedback():
    c=OvertakingLifecycleCoordinator()
    c.update(advisor("OUTBOUND_ACTIVE"), bridge())
    result=c.update(advisor("AWAITING_RETURN", completed={"edge"}), bridge(),
                    completed_change_edge={"route_epoch":99,"edge_key":"edge"})
    assert result.blocked and not result.outbound_completed

def test_outbound_and_return_sequence():
    c=OvertakingLifecycleCoordinator()
    c.update(advisor("OUTBOUND_ACTIVE"), bridge())
    result=c.update(advisor("AWAITING_RETURN", completed={"edge"}), bridge(),
                    completed_change_edge={"route_epoch":1,"edge_key":"edge"})
    assert result.outbound_completed and not result.blocked
    result=c.update(advisor("RETURN_ACTIVE",epoch=2,key="return"), bridge(
        {"route_epoch":2,"edge_key":"return"}))
    assert result.executing
    result=c.update(advisor("READY",epoch=2,completed={"return"}),bridge(),
                    completed_change_edge={"route_epoch":2,"edge_key":"return"})
    assert result.return_completed

def test_return_without_outbound_is_blocked():
    c=OvertakingLifecycleCoordinator()
    assert c.update(advisor("RETURN_ACTIVE"), bridge()).blocked

def test_missing_active_route_is_blocked():
    c=OvertakingLifecycleCoordinator()
    a=advisor("OUTBOUND_ACTIVE"); a.route=None
    assert c.update(a,bridge()).blocked
