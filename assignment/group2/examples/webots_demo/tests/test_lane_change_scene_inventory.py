"""R2025a-shaped Supervisor probes for the city vehicle inventory."""
from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

CONTROLLER_DIR = Path(__file__).resolve().parents[1] / "controllers" / "lane_change_truth"
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

from lane_change_truth import (
    ActorFieldCache,
    SceneInventoryCache,
    StaticParkedActorCache,
    discover_scene_vehicle_ids,
    make_snapshot,
)


class Proto:
    """Webots Proto API shape: type name plus a parent Proto, not a Node."""

    def __init__(self, name, parent=None):
        self.name = name
        self.parent = parent

    def getTypeName(self):
        return self.name

    def getParent(self):
        return self.parent


class Field:
    def __init__(self, name, type_name, nodes=(), value=None):
        self.name = name
        self.type_name = type_name
        self.nodes = tuple(nodes)
        self.value = value

    def getName(self):
        return self.name

    def getTypeName(self):
        return self.type_name

    def getCount(self):
        return len(self.nodes)

    def getMFNode(self, index):
        return self.nodes[index]

    def getSFNode(self):
        return self.nodes[0] if self.nodes else None

    def getSFString(self):
        if not isinstance(self.value, str):
            raise TypeError("not an SFString")
        return self.value

    def getSFVec3f(self):
        return self.value

    def getSFRotation(self):
        return self.value


class Node:
    def __init__(self, node_id, type_name, base_type, def_name="", *,
                 fields=(), model=None, proto=None):
        self.node_id = node_id
        self.type_name = type_name
        self.base_type = base_type
        self.def_name = def_name
        self.fields = list(fields)
        self.model = model
        self.proto = proto

    def getId(self):
        return self.node_id

    def getDef(self):
        return self.def_name

    def getTypeName(self):
        return self.type_name

    def getBaseTypeName(self):
        return self.base_type

    def getProto(self):
        return self.proto

    def getNumberOfFields(self):
        return len(self.fields)

    def getFieldByIndex(self, index):
        return self.fields[index]

    def getField(self, name):
        if name == "model":
            return Field("model", "SFString", value=self.model)
        if name == "translation":
            return Field(name, "SFVec3f", value=(float(self.node_id), 0.0, 0.4))
        if name == "rotation":
            return Field(name, "SFRotation", value=(0.0, 0.0, 1.0, 0.0))
        return None

    def getVelocity(self):
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def vehicle(node_id, name, *, def_name=None, base="Vehicle", model=None):
    return Node(node_id, name, base, name if def_name is None else def_name, model=model)


class Supervisor:
    def __init__(self, nodes):
        self.nodes = list(nodes)

    def getRoot(self):
        children = Field("children", "MFNode", nodes=self.nodes)
        return SimpleNamespace(getField=lambda name: children if name == "children" else None)

    def getFromDef(self, def_name):
        return next((node for node in self.nodes if node.getDef() == def_name), None)

    def getTime(self):
        return 7.0


def test_city_registry_of_58_supported_top_level_vehicles_is_complete():
    ids = [f"GRID_PARKED_{index:03d}" for index in range(1, 59)]
    nodes = [vehicle(index, "ToyotaPriusSimple", def_name=def_name)
             for index, def_name in enumerate(ids, 1)]
    scene_ids, error = discover_scene_vehicle_ids(Supervisor(nodes))
    assert scene_ids == tuple(ids)
    assert error is None
    snapshot = make_snapshot(Supervisor(nodes), ids, 4)
    assert snapshot["coverage_valid"]
    assert snapshot["actor_ids"] == ids


def test_no_def_vehicle_is_reported_by_node_id_and_invalidates_coverage():
    registered = vehicle(1, "ToyotaPriusSimple", def_name="GRID_PARKED_001")
    no_def = vehicle(77, "TeslaModel3Simple", def_name="")
    snapshot = make_snapshot(Supervisor([registered, no_def]), ["GRID_PARKED_001"], 5)
    assert not snapshot["coverage_valid"]
    assert snapshot["inventory_error"] == "scene_vehicle_missing_def"
    assert snapshot["unregistered_actor_ids"] == ["UNDEF_NODE_ID:77@children[1]"]


def test_nested_supported_vehicle_is_counted_and_unregistered():
    nested = vehicle(3, "ToyotaPriusSimple", def_name="EXTRA_NESTED")
    group = Node(2, "Group", "Group", fields=[Field("children", "MFNode", [nested])])
    expected = vehicle(1, "ToyotaPriusSimple", def_name="GRID_PARKED_001")
    snapshot = make_snapshot(Supervisor([expected, group]), ["GRID_PARKED_001"], 6)
    assert not snapshot["coverage_valid"]
    assert snapshot["unregistered_actor_ids"] == ["EXTRA_NESTED"]


def test_unknown_vehicle_base_type_is_not_silently_ignored():
    registered = vehicle(1, "ToyotaPriusSimple", def_name="GRID_PARKED_001")
    unknown = vehicle(19, "TeslaModel3", def_name="EXTRA_TESLA", base="Vehicle")
    snapshot = make_snapshot(Supervisor([registered, unknown]), ["GRID_PARKED_001"], 7)
    assert not snapshot["coverage_valid"]
    assert "scene_vehicle_type_unclassified" in snapshot["inventory_error"]
    assert snapshot["unregistered_actor_ids"] == ["EXTRA_TESLA"]


def test_container_decoration_is_not_counted_and_duplicate_node_reference_is_deduped():
    parked = vehicle(5, "ToyotaPriusSimple", def_name="GRID_PARKED_001")
    art = Node(6, "Shape", "Shape")
    left = Node(2, "Group", "Group", fields=[Field("children", "MFNode", [parked, art])])
    right = Node(3, "Pose", "Pose", fields=[Field("children", "MFNode", [parked])])
    scene_ids, error = discover_scene_vehicle_ids(Supervisor([left, right]))
    assert scene_ids == ("GRID_PARKED_001",)
    assert error is None


def test_dynamic_actor_marker_is_supported_and_inventory_revalidates_after_removal():
    static = vehicle(1, "ToyotaPriusSimple", def_name="GRID_PARKED_001")
    dynamic = vehicle(
        9, "Solid", def_name="ISSUE22_DYNAMIC_REAR", base="Solid",
        model="Issue22DynamicVehicle",
    )
    supervisor = Supervisor([static, dynamic])
    assert make_snapshot(supervisor, ["GRID_PARKED_001", "ISSUE22_DYNAMIC_REAR"], 8)[
        "coverage_valid"
    ]
    supervisor.nodes.remove(dynamic)
    removed = make_snapshot(supervisor, ["GRID_PARKED_001", "ISSUE22_DYNAMIC_REAR"], 9)
    assert not removed["coverage_valid"]
    assert removed["missing_actor_ids"] == ["ISSUE22_DYNAMIC_REAR"]
    supervisor.nodes.append(dynamic)
    restored = make_snapshot(supervisor, ["GRID_PARKED_001", "ISSUE22_DYNAMIC_REAR"], 10)
    assert restored["coverage_valid"]

def test_inventory_cache_reuses_a_static_scene_within_its_budget():
    """The static city topology must not be re-walked on every control step."""
    static = vehicle(1, "ToyotaPriusSimple", def_name="GRID_PARKED_001")
    supervisor = Supervisor([static])
    cache = SceneInventoryCache(supervisor, max_age_s=5.0)

    first = cache.read(1.0)
    second = cache.read(1.01)

    assert first == second == (("GRID_PARKED_001",), None)
    assert cache.refreshes == 1
    assert cache.reuses == 1


def test_inventory_cache_invalidates_on_a_root_level_insertion():
    """A harness-inserted vehicle must be seen in the same control step."""
    static = vehicle(1, "ToyotaPriusSimple", def_name="GRID_PARKED_001")
    supervisor = Supervisor([static])
    cache = SceneInventoryCache(supervisor, max_age_s=5.0)
    cache.read(1.0)

    supervisor.nodes.append(vehicle(2, "ToyotaPriusSimple", def_name="EXTRA_INSERTED"))
    refreshed = cache.read(1.02)

    assert refreshed[0] == ("EXTRA_INSERTED", "GRID_PARKED_001")
    assert cache.refreshes == 2


def test_inventory_cache_refreshes_when_a_registered_actor_disappears():
    """A missing registered actor is never reported as complete coverage."""
    static = vehicle(1, "ToyotaPriusSimple", def_name="GRID_PARKED_001")
    supervisor = Supervisor([static])
    cache = SceneInventoryCache(supervisor, max_age_s=5.0)

    assert make_snapshot(supervisor, ["GRID_PARKED_001"], 1, inventory_cache=cache)[
        "coverage_valid"
    ]
    supervisor.nodes.remove(static)

    removed = make_snapshot(supervisor, ["GRID_PARKED_001"], 2, inventory_cache=cache)

    assert not removed["coverage_valid"]
    assert removed["missing_actor_ids"] == ["GRID_PARKED_001"]
    assert cache.refreshes == 2


def test_inventory_cache_expires_after_its_max_age():
    """Nested scene edits are bounded by the configured refresh interval."""
    static = vehicle(1, "ToyotaPriusSimple", def_name="GRID_PARKED_001")
    cache = SceneInventoryCache(Supervisor([static]), max_age_s=0.5)

    cache.read(1.0)
    cache.read(1.4)
    assert cache.refreshes == 1

    cache.read(1.5)
    assert cache.refreshes == 2



def test_actor_field_cache_preserves_live_velocity_and_pose_between_packets():
    class MutableField:
        def __init__(self, kind):
            self.kind = kind
        def getSFVec3f(self):
            return tuple(actor.pose)
        def getSFRotation(self):
            return (0.0, 0.0, 1.0, actor.yaw)

    class ChangingActor(Node):
        def __init__(self):
            super().__init__(101, "ToyotaPriusSimple", "Vehicle", "GRID_PARKED_001")
            self.pose = [1.0, 2.0, 0.4]
            self.yaw = 0.0
            self.velocity = [0.0] * 6
            self.field_lookups = 0
            self.trans_field = MutableField("translation")
            self.rot_field = MutableField("rotation")
        def getField(self, name):
            self.field_lookups += 1
            return {
                "translation": self.trans_field, "rotation": self.rot_field,
            }.get(name)
        def getVelocity(self):
            return tuple(self.velocity)

    actor = ChangingActor()
    supervisor = Supervisor([actor])
    cache = ActorFieldCache()
    coverage = SceneInventoryCache(supervisor, max_age_s=10.0)
    first = make_snapshot(supervisor, ["GRID_PARKED_001"], 1,
                          inventory_cache=coverage, actor_field_cache=cache)
    assert first["coverage_valid"]
    assert first["actors"][0]["x_m"] == 1.0
    actor.pose[0] = 12.0
    actor.yaw = 0.8
    actor.velocity[0] = 4.0
    second = make_snapshot(supervisor, ["GRID_PARKED_001"], 2,
                           inventory_cache=coverage, actor_field_cache=cache)
    assert second["coverage_valid"]
    assert second["actors"][0]["x_m"] == 12.0
    assert second["actors"][0]["yaw_rad"] == 0.8
    assert second["actors"][0]["vx_mps"] == 4.0
    # Scene inventory may request other fields, but our two pose fields are
    # only looked up once each even when both snapshots are emitted.
    assert cache.hits == 1 and cache.misses == 1


def test_actor_field_cache_invalidates_on_removed_or_replaced_def():
    first = vehicle(101, "ToyotaPriusSimple", def_name="GRID_PARKED_001")
    supervisor = Supervisor([first])
    cache = ActorFieldCache()
    coverage = SceneInventoryCache(supervisor, max_age_s=10.0)
    assert make_snapshot(supervisor, ["GRID_PARKED_001"], 1,
                         inventory_cache=coverage, actor_field_cache=cache)["coverage_valid"]
    supervisor.nodes.clear()
    missing = make_snapshot(supervisor, ["GRID_PARKED_001"], 2,
                            inventory_cache=coverage, actor_field_cache=cache)
    assert not missing["coverage_valid"]
    assert missing["missing_actor_ids"] == ["GRID_PARKED_001"]
    supervisor.nodes.append(vehicle(202, "ToyotaPriusSimple", def_name="GRID_PARKED_001"))
    restored = make_snapshot(supervisor, ["GRID_PARKED_001"], 3,
                             inventory_cache=coverage, actor_field_cache=cache)
    assert restored["coverage_valid"]
    assert restored["actors"][0]["x_m"] == 202.0
    assert cache.misses == 2



def test_normal_city_static_cache_reads_all_58_only_on_first_snapshot():
    class CountingSupervisor(Supervisor):
        def __init__(self, nodes):
            super().__init__(nodes)
            self.actor_lookups = 0
        def getFromDef(self, name):
            self.actor_lookups += 1
            return super().getFromDef(name)
    ids = [f"GRID_PARKED_{i:03d}" for i in range(1, 59)]
    sup = CountingSupervisor([
        vehicle(i, "ToyotaPriusSimple", def_name=name)
        for i, name in enumerate(ids, 1)
    ])
    cache = StaticParkedActorCache(ids)
    inventory = SceneInventoryCache(sup, max_age_s=10.0)
    initial = make_snapshot(sup, ids, 0, static_actor_cache=cache,
                            inventory_cache=inventory)
    assert initial["coverage_valid"]
    assert len(initial["actors"]) == 58
    assert cache.initial_reads == 58
    assert sup.actor_lookups == 58
    for seq in range(1, 10):
        later = make_snapshot(sup, ids, seq, static_actor_cache=cache,
                              inventory_cache=inventory)
        assert later["coverage_valid"]
        assert later["actors"] == initial["actors"]
        assert later["timestamp_s"] == initial["timestamp_s"]
    assert sup.actor_lookups == 58  # no per-actor Webots reads after startup
    assert cache.hits == 9
    assert inventory.refreshes == 1


def test_static_cache_falls_back_to_live_when_root_changes():
    ids = [f"GRID_PARKED_{i:03d}" for i in range(1, 59)]
    sup = Supervisor([
        vehicle(i, "ToyotaPriusSimple", def_name=name)
        for i, name in enumerate(ids, 1)
    ])
    cache = StaticParkedActorCache(ids)
    inv = SceneInventoryCache(sup, max_age_s=10.0)
    assert make_snapshot(sup, ids, 0, static_actor_cache=cache,
                         inventory_cache=inv)["coverage_valid"]
    sup.nodes.append(vehicle(900, "ToyotaPriusSimple", def_name="EXTRA_VEHICLE"))
    changed = make_snapshot(sup, ids, 1, static_actor_cache=cache,
                            inventory_cache=inv)
    assert not changed["coverage_valid"]
    assert changed["unregistered_actor_ids"] == ["EXTRA_VEHICLE"]
    assert cache.disabled_reason is not None
    sup.nodes.pop()
    recovered = make_snapshot(sup, ids, 2, static_actor_cache=cache,
                              inventory_cache=inv)
    assert recovered["coverage_valid"]
    assert cache.hits == 0   # fallback is permanent after topology change


def test_static_cache_disables_itself_for_moving_registered_vehicle():
    class MovingVehicle(Node):
        def getVelocity(self):
            return (1.5, 0, 0, 0, 0, 0)
    ids = [f"GRID_PARKED_{i:03d}" for i in range(1, 59)]
    nodes = [vehicle(i, "ToyotaPriusSimple", def_name=name)
             for i, name in enumerate(ids, 1)]
    nodes[0] = MovingVehicle(1, "ToyotaPriusSimple", "Vehicle", ids[0])
    sup = Supervisor(nodes)
    cache = StaticParkedActorCache(ids)
    inv = SceneInventoryCache(sup)
    assert make_snapshot(sup, ids, 0, static_actor_cache=cache,
                         inventory_cache=inv)["coverage_valid"]
    assert cache.disabled_reason == "parked_actor_moving_at_start"
    assert cache.initial_reads == 0


def test_static_cache_rejects_non_city_actor_registry():
    import pytest
    with pytest.raises(ValueError, match="exact 58"):
        StaticParkedActorCache(["GRID_PARKED_001"])



def test_static_city_longer_inventory_audit_preserves_root_invalidation(monkeypatch):
    from lane_change_truth import _static_city_inventory_age_s
    monkeypatch.delenv("GROUP2_STATIC_INVENTORY_AGE_S", raising=False)
    assert _static_city_inventory_age_s(static_cache_enabled=True) == 2.0
    assert _static_city_inventory_age_s(static_cache_enabled=False) == 0.5
    ids = [f"GRID_PARKED_{i:03d}" for i in range(1, 59)]
    supervisor = Supervisor([
        vehicle(i, "ToyotaPriusSimple", def_name=name)
        for i, name in enumerate(ids, 1)
    ])
    cache = SceneInventoryCache(supervisor, max_age_s=2.0)
    cache.read(1.0)
    for n in range(1, 40):
        cache.read(1.0 + n * .05)
    assert cache.refreshes == 1
    cache.read(3.0)
    assert cache.refreshes == 2
    supervisor.nodes.append(vehicle(999, "ToyotaPriusSimple", def_name="EXTRA"))
    present, error = cache.read(3.01)
    assert "EXTRA" in present
    assert error is None
    assert cache.refreshes == 3


def test_dynamic_and_invalid_static_inventory_config(monkeypatch):
    import pytest
    from lane_change_truth import _static_city_inventory_age_s
    for invalid in ("0.1", "5.1", "nan", "inf", "bad"):
        monkeypatch.setenv("GROUP2_STATIC_INVENTORY_AGE_S", invalid)
        with pytest.raises(ValueError, match="GROUP2_STATIC_INVENTORY_AGE_S"):
            _static_city_inventory_age_s(static_cache_enabled=True)
        assert _static_city_inventory_age_s(static_cache_enabled=False) == .5
