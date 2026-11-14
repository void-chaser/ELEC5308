"""Publish Webots-only actor truth for the city lane-change demonstration.

This is an omniscient simulation adapter, not a reusable road-perception
output. Its complete actor list is generated alongside the city world. Missing
scene nodes are reported as incomplete coverage so the receiver can fail shut.
"""
from __future__ import annotations

import ctypes
import json
import math
import os
import sys
import time
import traceback
import uuid
from pathlib import Path

from group2_autonomy.perf import NULL_PROFILER, profiler_from_env

try:
    from issue22_startup import record_controller_stage
except ImportError:
    def record_controller_stage(_controller_name: str, _stage: str, **_fields) -> None:
        return None

record_controller_stage("lane_change_truth", "python_script_started")
record_controller_stage("lane_change_truth", "production_module_imports_complete")


SCHEMA_VERSION = 2
CHANNEL = 42
EGO_DEF = "EGO_GROUP2_RED_CAR"
SUPPORTED_VEHICLE_TYPES = {
    "BmwX5", "ToyotaPriusSimple", "LincolnMKZSimple", "TeslaModel3Simple",
    "RangeRoverSportSVRSimple", "CitroenCZeroSimple",
    # A Physics-backed Solid inserted by the Issue #22 Supervisor harness. It
    # has an explicit model marker and is never used by the normal city demo.
    "Issue22DynamicVehicle",
}
POSSIBLE_VEHICLE_HINTS = (
    "vehicle", "automobile", "car", "tesla", "toyota", "bmw", "lincoln",
    "citroen", "range_rover", "rangeroversport", "mercedes", "audi",
    "volkswagen", "sedan", "suv", "truck", "bus", "van", "motorcycle",
)
VEHICLE_BASE_TYPES = {"Car", "Vehicle", "PassengerCar", "Automobile"}
SCENE_CONTAINER_BASE_TYPES = {"Group", "Pose", "Transform", "Solid", "Slot"}
MAX_SCENE_NODES = 20000
MAX_SCENE_DEPTH = 32
# Upper bound on how long a cached scene inventory may be reused. Root-level
# insertions/removals (the only edits the scenario harness performs) and
# missing registered actors invalidate it in the same step; this bound only
# covers hypothetical nested scene edits made by a future test fault.
INVENTORY_MAX_AGE_S = 0.50

# Normal city demos do not need physics-rate snapshots of stationary vehicles.
# Issue #22 scenarios and fault injection still require one packet per step.
NORMAL_TRUTH_PUBLISH_PERIOD_MS = 50
# Static city only: fewer expensive full-scene deep scans while continuing
# to check the root child count on every published truth snapshot.
STATIC_CITY_INVENTORY_MAX_AGE_S = 2.0


def _static_city_inventory_age_s(*, static_cache_enabled: bool) -> float:
    if not static_cache_enabled:
        return INVENTORY_MAX_AGE_S
    value = os.environ.get("GROUP2_STATIC_INVENTORY_AGE_S",
                           str(STATIC_CITY_INVENTORY_MAX_AGE_S))
    try:
        age = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError("GROUP2_STATIC_INVENTORY_AGE_S must be numeric") from error
    if not math.isfinite(age) or not INVENTORY_MAX_AGE_S <= age <= 5.0:
        raise ValueError(
            "GROUP2_STATIC_INVENTORY_AGE_S must be in [0.5, 5.0] seconds"
        )
    return age


def truth_publish_stride(basic_timestep_ms: int, *, test_mode: bool = False) -> int:
    """Physics steps between publishes; preserve step-rate in test mode."""
    if (not isinstance(basic_timestep_ms, int) or isinstance(basic_timestep_ms, bool)
            or basic_timestep_ms <= 0):
        raise ValueError("basic_timestep_ms must be a positive integer")
    if test_mode:
        return 1
    return max(1, math.ceil(NORMAL_TRUTH_PUBLISH_PERIOD_MS / basic_timestep_ms))


def truth_step_ms(basic_timestep_ms: int, *, test_mode: bool = False) -> int:
    """Return the Supervisor's requested step for one publish period.

    Normal mode rendezvous with the simulator once per published packet
    (basic_timestep_ms * publish_stride = 50 ms at the city's 10 ms step)
    instead of once per physics step. The Supervisor is a synchronising
    controller: every 10 ms wake-up blocked the whole scene even on the nine
    steps that published nothing, and the ego driver's own step call grew
    from 3.0 ms to 7.9 ms because of it. The published packet still carries
    the same simulation timestamps at the same 20 Hz cadence.

    Test mode keeps the physics step so the issue-21/22 acceptance matrices,
    which require exactly one packet per physics step, are unchanged.
    """
    stride = truth_publish_stride(basic_timestep_ms, test_mode=test_mode)
    return basic_timestep_ms * stride


def _yaw_from_axis_angle(rotation: list[float]) -> float:
    ax, ay, az, angle = map(float, rotation)
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if not all(math.isfinite(v) for v in (ax, ay, az, angle)) or norm < 1e-9:
        raise ValueError("invalid actor rotation")
    ax, ay, az = ax / norm, ay / norm, az / norm
    c, s, one_minus_c = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    r00 = c + ax * ax * one_minus_c
    r10 = ay * ax * one_minus_c + az * s
    return math.atan2(r10, r00)


def _read_sf_string(node, field_name: str) -> str | None:
    try:
        field = node.getField(field_name)
        return field.getSFString() if field is not None else None
    except (AttributeError, RuntimeError, TypeError):
        return None


def _node_type_names(node) -> set[str]:
    """Collect concrete/base node and inherited PROTO names using the R2025 API.

    In Webots R2025a, ``Node.getProto()`` returns a ``Proto`` object whose
    parent chain is traversed with ``Proto.getParent()``. There is no
    ``Node.getProtoNode()`` API in that SDK.
    """
    names = set()
    for method_name in ("getTypeName", "getBaseTypeName"):
        try:
            type_name = getattr(node, method_name)()
        except (AttributeError, RuntimeError, TypeError):
            continue
        if isinstance(type_name, str) and type_name:
            names.add(type_name)
    try:
        proto = node.getProto()
    except (AttributeError, RuntimeError, TypeError):
        proto = None
    if proto is not None and isinstance(getattr(proto, "_ref", None), int):
        # R2025a's Python Proto wrapper declares return types but omits pointer
        # argument types. ctypes otherwise treats the 64-bit ref as c_int.
        from controller.wb import wb
        wb.wb_supervisor_proto_get_type_name.argtypes = [ctypes.c_void_p]
        wb.wb_supervisor_proto_get_parent.argtypes = [ctypes.c_void_p]
    visited = set()
    for _ in range(16):
        if proto is None:
            break
        try:
            proto_name = proto.getTypeName()
        except (AttributeError, RuntimeError, TypeError):
            break
        if not isinstance(proto_name, str) or not proto_name or proto_name in visited:
            break
        visited.add(proto_name)
        names.add(proto_name)
        try:
            proto = proto.getParent()
        except (AttributeError, RuntimeError, TypeError):
            break
    return names


def _node_identity(node, path: str) -> str:
    try:
        node_id = node.getId()
    except (AttributeError, RuntimeError, TypeError):
        try:
            node_id = node.id
        except (AttributeError, RuntimeError, TypeError):
            node_id = None
    return f"UNDEF_NODE_ID:{node_id}@{path}"


def _node_model(node) -> str | None:
    return _read_sf_string(node, "model")


def _vehicle_classification(node) -> tuple[str, str | None, str | None]:
    """Return (kind, DEF, diagnostic) for one node without inspecting internals."""
    try:
        def_name = node.getDef()
    except (AttributeError, RuntimeError, TypeError):
        def_name = None
    if not isinstance(def_name, str) or not def_name:
        def_name = None

    names = _node_type_names(node)
    model = _node_model(node)
    lowered = " ".join(names | ({model} if isinstance(model, str) else set())).casefold()
    if names & SUPPORTED_VEHICLE_TYPES or model in SUPPORTED_VEHICLE_TYPES:
        return "supported_vehicle", def_name, None
    try:
        base_type = node.getBaseTypeName()
    except (AttributeError, RuntimeError, TypeError):
        base_type = None
    likely_vehicle = base_type in VEHICLE_BASE_TYPES or any(
        hint in lowered for hint in POSSIBLE_VEHICLE_HINTS
    )
    if likely_vehicle:
        return "unclassified_vehicle", def_name, None
    if base_type is None and not names:
        return "unknown", def_name, "scene_node_type_unavailable"
    return "other", def_name, None


def _node_field_children(node, path: str):
    """Yield child Nodes from Webots SFNode/MFNode fields, with field paths."""
    try:
        field_count = int(node.getNumberOfFields())
    except (AttributeError, RuntimeError, TypeError, ValueError):
        raise ValueError("scene_container_fields_unavailable")
    for field_index in range(field_count):
        try:
            field = node.getFieldByIndex(field_index)
            if field is None:
                continue
            field_type = field.getTypeName()
            field_name = field.getName()
            if field_type == "SFNode":
                child = field.getSFNode()
                if child is not None:
                    yield child, f"{path}.{field_name}"
            elif field_type == "MFNode":
                for child_index in range(int(field.getCount())):
                    child = field.getMFNode(child_index)
                    if child is not None:
                        yield child, f"{path}.{field_name}[{child_index}]"
        except (AttributeError, RuntimeError, TypeError, ValueError, IndexError) as error:
            raise ValueError("scene_container_traversal_failed") from error


def discover_scene_vehicle_ids(supervisor, stats: dict | None = None,
                               ) -> tuple[tuple[str, ...], str | None]:
    """Inventory supported vehicles through explicitly allowed city containers.

    Traversal stops at vehicle candidates, so a car's chassis, wheels, sensors,
    and meshes cannot be counted as separate traffic actors. Scene nodes are
    de-duplicated by Webots node ID and bounded by depth/node limits. Only
    Group, Pose, Transform, Solid, and Slot structures are traversed; unknown
    possible vehicle types invalidate the inventory rather than disappearing.
    """
    try:
        root = supervisor.getRoot()
        children = root.getField("children")
        count = int(children.getCount())
    except (AttributeError, RuntimeError, TypeError, ValueError):
        return (), "scene_vehicle_inventory_unavailable"

    found = set()
    errors = set()
    visited = set()
    stack = [(children.getMFNode(index), f"children[{index}]", 0)
             for index in reversed(range(count))]
    scanned = 0
    while stack:
        node, path, depth = stack.pop()
        if node is None:
            continue
        scanned += 1
        if scanned > MAX_SCENE_NODES or depth > MAX_SCENE_DEPTH:
            errors.add("scene_inventory_traversal_limit")
            break
        try:
            try:
                node_key = ("node", int(node.getId()))
            except (AttributeError, RuntimeError, TypeError, ValueError):
                node_key = ("python", id(node))
            if node_key in visited:
                continue
            visited.add(node_key)
            kind, def_name, diagnostic = _vehicle_classification(node)
            if def_name == EGO_DEF:
                continue
            if kind in ("supported_vehicle", "unclassified_vehicle"):
                identity = def_name or _node_identity(node, path)
                found.add(identity)
                if def_name is None:
                    errors.add("scene_vehicle_missing_def")
                if kind == "unclassified_vehicle":
                    errors.add("scene_vehicle_type_unclassified")
                continue
            if diagnostic:
                errors.add(diagnostic)
                continue
            try:
                base_type = node.getBaseTypeName()
            except (AttributeError, RuntimeError, TypeError):
                base_type = None
            if base_type in SCENE_CONTAINER_BASE_TYPES:
                stack.extend((child, child_path, depth + 1)
                             for child, child_path in _node_field_children(node, path))
        except (AttributeError, RuntimeError, TypeError, ValueError):
            errors.add("scene_vehicle_inventory_incomplete")
    if stats is not None:
        stats.clear()
        stats.update({"scanned_nodes": scanned, "found_vehicles": len(found),
                      "errors": ";".join(sorted(errors)) or None})
    return tuple(sorted(found)), ";".join(sorted(errors)) if errors else None


class SceneInventoryCache:
    """Reuse the scene inventory while the live scene topology is unchanged.

    Walking the whole scene graph through the Supervisor API costs far more
    than one 10 ms physics step, while the city topology is static except when
    the scenario harness inserts or removes a node at the root. The cache is
    invalidated by:

    * a registered actor that getFromDef() can no longer find (same-step),
    * a change in the root children count (root-level insert/remove),
    * INVENTORY_MAX_AGE_S elapsing (bounds staleness for nested edits).

    Coverage validity is still recomputed for every packet from the cached
    inventory plus this step actor list, so a removal is never reported as
    complete truth.
    """

    def __init__(self, supervisor, *, max_age_s: float = INVENTORY_MAX_AGE_S):
        self.supervisor = supervisor
        self.max_age_s = float(max_age_s)
        self.scan_stats: dict = {}
        self.refreshes = 0
        self.reuses = 0
        self._cached: tuple[tuple[str, ...], str | None] | None = None
        self._cached_at_s = -math.inf
        self._cached_children = -1

    def _root_child_count(self) -> int:
        try:
            return int(self.supervisor.getRoot().getField("children").getCount())
        except (AttributeError, RuntimeError, TypeError, ValueError):
            return -1

    def read(self, now_s: float, *, force: bool = False,
             ) -> tuple[tuple[str, ...], str | None]:
        """Return the cached inventory, refreshing only when it may have changed."""
        children = self._root_child_count()
        needs_refresh = (
            self._cached is None
            or force
            or children < 0
            or children != self._cached_children
            or not math.isfinite(now_s)
            or now_s - self._cached_at_s >= self.max_age_s
        )
        if needs_refresh:
            self._cached = discover_scene_vehicle_ids(self.supervisor, self.scan_stats)
            self._cached_at_s = now_s
            self._cached_children = children
            self.refreshes += 1
        else:
            self.reuses += 1
        assert self._cached is not None
        return self._cached


class ActorFieldCache:
    """Cache stable Webots field handles, NOT vehicle positions or speeds.

    getFromDef is still checked on *every* emitted snapshot, so a deleted
    registered vehicle fails coverage in the same sample. getId detects a
    removed-and-replaced DEF and forces new field handles. These handles are
    cheap to read but expensive to look up 58 times on every truth packet.
    """

    def __init__(self) -> None:
        self._fields: dict[str, tuple[int, object, object]] = {}
        self.hits = 0
        self.misses = 0

    def fields(self, def_name: str, node):
        node_id = int(node.getId())
        cached = self._fields.get(def_name)
        if cached is not None and cached[0] == node_id:
            self.hits += 1
            return cached[1], cached[2]
        translation = node.getField("translation")
        rotation = node.getField("rotation")
        if translation is None or rotation is None:
            self.invalidate(def_name)
            raise ValueError("required actor field missing")
        self._fields[def_name] = (node_id, translation, rotation)
        self.misses += 1
        return translation, rotation

    def invalidate(self, def_name: str) -> None:
        self._fields.pop(def_name, None)


class StaticParkedActorCache:
    """One-time pose snapshot for the 58 *fixed* parking PROTOs in the city.

    Never enable in scripted/fault tests or for physics-backed moving actors.
    This stores actual initial pose/velocity values, unlike ActorFieldCache
    which only stores Webots Field handles. No per-actor Webots calls occur
    after the successful first snapshot in the unmodified normal city world.

    Root child-count or simulation-time discontinuities disable reuse for the
    rest of the run. Periodic scene inventory still validates actor registry
    coverage. Ordinary body motion without scene modification is NOT observable
    from a static snapshot: only enable for genuinely non-moving parking PROTOs.
    """

    EXPECTED_DEFS = tuple(f"GRID_PARKED_{i:03d}" for i in range(1, 59))

    def __init__(self, actor_ids: list[str]) -> None:
        if tuple(sorted(actor_ids)) != self.EXPECTED_DEFS:
            raise ValueError("static parking cache needs the exact 58 parked vehicle DEFs")
        self._entries: tuple[dict, ...] | None = None
        self._root_children: int | None = None
        self._last_time_s: float | None = None
        self.disabled_reason: str | None = None
        self.hits = 0
        self.initial_reads = 0

    def reuse(self, now_s: float, root_children: int) -> tuple[dict, ...] | None:
        if self.disabled_reason is not None or self._entries is None:
            return None
        if root_children < 0 or root_children != self._root_children:
            self.invalidate("scene_root_topology_changed")
            return None
        if not math.isfinite(now_s) or (
            self._last_time_s is not None and now_s < self._last_time_s
        ):
            self.invalidate("simulation_time_rewound")
            return None
        self._last_time_s = now_s
        self.hits += 1
        return self._entries

    def prime(self, actors: list[dict], now_s: float, root_children: int) -> None:
        if self.disabled_reason is not None or self._entries is not None:
            return
        if root_children < 0 or not math.isfinite(now_s):
            self.invalidate("invalid_initial_scene")
            return
        if tuple(sorted(a["def"] for a in actors)) != self.EXPECTED_DEFS:
            self.invalidate("static_registry_mismatch")
            return
        # The generated parking PROTOs have no commanded motion. If even one
        # has nonzero velocity at startup, this is not our static world.
        if any(
            not all(math.isfinite(float(a[k])) for k in
                    ("x_m", "y_m", "yaw_rad", "vx_mps", "vy_mps"))
            or abs(a["vx_mps"]) > 0.02 or abs(a["vy_mps"]) > 0.02
            for a in actors
        ):
            self.invalidate("parked_actor_moving_at_start")
            return
        self._entries = tuple(dict(a) for a in actors)
        self._root_children = root_children
        self._last_time_s = now_s
        self.initial_reads += len(actors)

    def invalidate(self, reason: str) -> None:
        self.disabled_reason = reason
        self._entries = None


def make_snapshot(supervisor, actor_ids: list[str], sequence: int,
                  session_id: str = "publisher-test-session",
                  profiler=NULL_PROFILER, inventory_cache: SceneInventoryCache | None = None,
                  actor_field_cache: ActorFieldCache | None = None,
                  static_actor_cache: StaticParkedActorCache | None = None,
                  ) -> dict:
    """Read every registered city vehicle and compare with the live scene inventory.

    ``inventory_cache`` is optional so direct callers keep the legacy behaviour
    of walking the scene graph on every call; the city controller passes a
    cache so the static topology is not re-derived 100 times per second.
    """
    valid_registry = (
        isinstance(actor_ids, (list, tuple)) and bool(actor_ids)
        and all(isinstance(name, str) and name for name in actor_ids)
        and len(set(actor_ids)) == len(actor_ids)
    )
    declared_ids = tuple(sorted(actor_ids)) if valid_registry else ()
    actors = []
    missing = []
    snapshot_time_s = float(supervisor.getTime())
    # A single root-count query per publish catches normal root-level
    # insertions/removals without revisiting the 58 vehicle nodes.
    root_children = (
        inventory_cache._root_child_count()
        if inventory_cache is not None else -1
    )
    cached_actors = (
        static_actor_cache.reuse(snapshot_time_s, root_children)
        if static_actor_cache is not None else None
    )
    if cached_actors is not None:
        with profiler.stage("truth.static_actor_reuse"):
            actors = list(cached_actors)
    else:
        with profiler.stage("truth.actor_reads"):
            for def_name in declared_ids:
                try:
                    node = supervisor.getFromDef(def_name)
                    if node is None:
                        if actor_field_cache is not None:
                            actor_field_cache.invalidate(def_name)
                        missing.append(def_name)
                        continue
                    if actor_field_cache is None:
                        translation_field = node.getField("translation")
                        rotation_field = node.getField("rotation")
                    else:
                        translation_field, rotation_field = actor_field_cache.fields(
                            def_name, node
                        )
                    position = translation_field.getSFVec3f()
                    rotation = rotation_field.getSFRotation()
                    velocity = node.getVelocity()
                    x, y = float(position[0]), float(position[1])
                    yaw = _yaw_from_axis_angle(list(rotation))
                    vx, vy = float(velocity[0]), float(velocity[1])
                    if not all(math.isfinite(v) for v in (x, y, yaw, vx, vy)):
                        raise ValueError("non-finite supervisor actor state")
                except (AttributeError, IndexError, TypeError, ValueError, RuntimeError):
                    if actor_field_cache is not None:
                        actor_field_cache.invalidate(def_name)
                    missing.append(def_name)
                    continue
                actors.append({"def": def_name, "x_m": x, "y_m": y,
                               "yaw_rad": yaw, "vx_mps": vx, "vy_mps": vy})
    with profiler.stage("truth.inventory"):
        if inventory_cache is None:
            scene_actor_ids, inventory_error = discover_scene_vehicle_ids(supervisor)
        else:
            scene_actor_ids, inventory_error = inventory_cache.read(
                snapshot_time_s, force=bool(missing)
            )
        # When a nested actor appears or disappears, the periodic inventory
        # detects it even if the number of root children stays unchanged.
        # Fail closed for the current packet; disable static cache from then
        # onwards so future snapshots return to live actor measurements.
        if static_actor_cache is not None and (
            inventory_error is not None or tuple(scene_actor_ids) != declared_ids
        ):
            static_actor_cache.invalidate("scene_inventory_changed")
        unregistered = sorted(set(scene_actor_ids) - set(declared_ids))
        missing.extend(sorted(set(declared_ids) - set(scene_actor_ids)))
        missing = sorted(set(missing))
    if (
        static_actor_cache is not None
        and not missing and not unregistered and inventory_error is None
        and valid_registry and len(actors) == len(declared_ids)
    ):
        static_actor_cache.prime(actors, snapshot_time_s, root_children)
    return {
        "schema_version": SCHEMA_VERSION,
        "source": "webots_supervisor_world_truth",
        "session_id": session_id,
        "sequence": int(sequence),
        "timestamp_s": snapshot_time_s,
        "coverage_valid": (valid_registry and inventory_error is None and not missing
                            and not unregistered and len(actors) == len(declared_ids)),
        "actor_ids": sorted(actor["def"] for actor in actors),
        "expected_actor_ids": list(declared_ids),
        "scene_actor_ids": list(scene_actor_ids),
        "missing_actor_ids": missing,
        "unregistered_actor_ids": unregistered,
        "inventory_error": inventory_error,
        "actors": actors,
    }


def main() -> None:
    record_controller_stage("lane_change_truth", "before_controller_import")
    from controller import Supervisor
    record_controller_stage("lane_change_truth", "after_controller_import")
    record_controller_stage("lane_change_truth", "before_scenario_runtime_import")
    from lane_change_scenario_runtime import LaneChangeScenarioRuntime
    record_controller_stage("lane_change_truth", "after_scenario_runtime_import")

    record_controller_stage("lane_change_truth", "before_supervisor_init")
    supervisor = Supervisor()
    record_controller_stage("lane_change_truth", "after_supervisor_init",
                            basic_timestep_ms=int(supervisor.getBasicTimeStep()))
    actor_ids = list(sys.argv[1:])
    emitter = supervisor.getDevice("lane_change_truth_emitter")
    if emitter is None or not actor_ids or len(set(actor_ids)) != len(actor_ids):
        print("[lane-change-truth] missing emitter or invalid generated actor registry; "
              "coverage disabled",
              file=sys.stderr)
    else:
        print(f"[lane-change-truth] Webots-only world truth; {len(actor_ids)} actors; channel {CHANNEL}")

    profiler = profiler_from_env("lane_change_truth")
    # Only the normal city demo opts in. Fault-injection/replay scenarios
    # preserve the legacy, fully fresh field lookup contract.
    normal_mode = os.environ.get("LANE_CHANGE_TEST_MODE") != "1"
    actor_field_cache = ActorFieldCache() if normal_mode else None
    static_cache_setting = os.environ.get("GROUP2_STATIC_PARKED_CACHE", "1")
    if static_cache_setting not in ("0", "1"):
        raise ValueError("GROUP2_STATIC_PARKED_CACHE must be 0 or 1")
    static_actor_cache = (
        StaticParkedActorCache(actor_ids)
        if (normal_mode and static_cache_setting == "1"
            and tuple(sorted(actor_ids)) == StaticParkedActorCache.EXPECTED_DEFS)
        else None
    )
    print("[lane-change-truth] static parked actor caching:",
          "enabled" if static_actor_cache else "disabled",
          "(dynamic test mode always reads live states)")
    audit_interval = _static_city_inventory_age_s(
        static_cache_enabled=static_actor_cache is not None
    )
    inventory_cache = SceneInventoryCache(
        supervisor, max_age_s=audit_interval
    )
    print("[lane-change-truth] full inventory audit interval:",
          audit_interval, "simulated seconds")
    test_mode = os.environ.get("LANE_CHANGE_TEST_MODE") == "1"
    step_ms = int(supervisor.getBasicTimeStep())
    publish_stride = truth_publish_stride(step_ms, test_mode=test_mode)
    # One Supervisor rendezvous per publish: the 10 ms wake-ups that published
    # nothing still blocked every other controller in the scene.
    controller_step_ms = truth_step_ms(step_ms, test_mode=test_mode)
    step_count = 0
    print(f"[lane-change-truth] publish every {publish_stride} physics step(s); "
          f"period approximately {publish_stride * step_ms} ms")
    print(f"[lane-change-truth] Supervisor step {controller_step_ms} ms "
          f"(basic time step {step_ms} ms, publish stride {publish_stride}); "
          f"publish period {publish_stride * step_ms} ms")
    sequence = 0
    session_id = uuid.uuid4().hex
    scenario_path = os.environ.get("LANE_CHANGE_SCENARIO_CONFIG")
    runtime = None
    packet_log = None
    if scenario_path and os.environ.get("LANE_CHANGE_TEST_MODE") == "1":
        try:
            runtime = LaneChangeScenarioRuntime(
                supervisor,
                emitter,
                actor_ids,
                config_path=scenario_path,
                run_dir=os.environ["LANE_CHANGE_RUN_DIR"],
                navigation_dir=os.environ["LANE_CHANGE_NAV_RUNTIME_DIR"],
                trace_path=os.environ["LANE_CHANGE_TRACE_PATH"],
                basic_timestep_ms=step_ms,
            )
            packet_log = (Path(os.environ["LANE_CHANGE_RUN_DIR"])
                          / "publisher_packets.jsonl").open(
                              "x", encoding="utf-8", newline="\n"
                          )
            print(f"[lane-change-scenario] configured {runtime.scenario_id}; "
                  "runtime placement/fault mode is explicitly enabled")
        except (KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
            print("[lane-change-scenario] initialization failed:", error, file=sys.stderr)
            supervisor.simulationQuit(2)
            return
    elif scenario_path:
        print("[lane-change-scenario] ignored scenario config; explicit test mode is disabled")

    first_step = True
    try:
        while True:
            if first_step:
                record_controller_stage("lane_change_truth", "before_first_step")
            profiler.step_begin()
            step_block_start = time.perf_counter()
            step_result = supervisor.step(controller_step_ms)
            profiler.add("truth.supervisor.step", time.perf_counter() - step_block_start)
            if first_step:
                record_controller_stage("lane_change_truth", "first_step_returned",
                                        result=step_result, simulation_time_s=float(supervisor.getTime()))
                first_step = False
            if step_result == -1:
                break
            simulation_time = float(supervisor.getTime())
            if runtime is not None:
                with profiler.stage("truth.runtime.tick"):
                    runtime.tick(simulation_time)
            if sequence == 0 and step_count == 0:
                record_controller_stage("lane_change_truth", "first_runtime_tick_complete",
                                        simulation_time_s=simulation_time)
            # Every wake-up now publishes: in normal mode the requested step
            # already is the 20 Hz publish period, and test mode has a stride
            # of one. Sequence numbers and timestamps stay consecutive and
            # monotonic, so the receiver freshness bound is unchanged.
            with profiler.stage("truth.snapshot"):
                snapshot = make_snapshot(supervisor, actor_ids, sequence, session_id,
                                         profiler=profiler,
                                         inventory_cache=inventory_cache,
                                         actor_field_cache=actor_field_cache,
                                         static_actor_cache=static_actor_cache)
            if sequence == 0:
                record_controller_stage("lane_change_truth", "first_snapshot_complete",
                                        simulation_time_s=simulation_time,
                                        coverage_valid=snapshot.get("coverage_valid"))
                record_controller_stage("lane_change_truth", "scene_inventory_cached",
                                        **inventory_cache.scan_stats,
                                        max_age_s=inventory_cache.max_age_s)
            if runtime is None:
                packets = [snapshot]
            else:
                with profiler.stage("truth.runtime.publisher_action"):
                    packets = runtime.publisher_action(snapshot, sequence, simulation_time)
            if emitter is not None:
                for packet in packets:
                    try:
                        with profiler.stage("truth.serialize"):
                            payload = json.dumps(packet, separators=(",", ":"), allow_nan=False)
                        with profiler.stage("truth.emit"):
                            emitter.send(payload.encode("utf-8"))
                        if sequence == 0:
                            record_controller_stage("lane_change_truth", "first_channel_42_send",
                                                    channel=runtime.current_channel if runtime is not None else CHANNEL,
                                                    simulation_time_s=simulation_time,
                                                    payload_bytes=len(payload.encode("utf-8")))
                        if packet_log is not None:
                            with profiler.stage("truth.packet_log"):
                                packet_log.write(json.dumps({
                                    "simulation_time_s": simulation_time,
                                    "channel": runtime.current_channel,
                                    "payload": packet,
                                }, separators=(",", ":"), allow_nan=False) + "\n")
                                packet_log.flush()
                    except (AttributeError, RuntimeError, TypeError, ValueError) as error:
                        print("[lane-change-truth] emitter send failed:", error, file=sys.stderr)
            if runtime is not None:
                # Measure -> publish -> command: the packet above carries the
                # same physical sample that actor_motion.jsonl recorded.
                with profiler.stage("truth.runtime.after_publish"):
                    runtime.after_publish(simulation_time)
            if not snapshot["coverage_valid"]:
                print("[lane-change-truth] incomplete actor coverage:", {
                    "missing": snapshot["missing_actor_ids"],
                    "unregistered": snapshot["unregistered_actor_ids"],
                    "inventory_error": snapshot["inventory_error"],
                }, file=sys.stderr)
            profiler.step_end(sim_time_s=simulation_time)
            sequence += 1
            step_count += 1
    except Exception as error:  # noqa: BLE001 - log controller failures before Webots exits
        record_controller_stage("lane_change_truth", "controller_runtime_error",
                                error_type=type(error).__name__, error=str(error),
                                traceback=traceback.format_exc()[-4000:])
        print("[lane-change-scenario] runtime failed:", error, file=sys.stderr)
        supervisor.simulationQuit(2)
    finally:
        profiler.close(actor_count=len(actor_ids), basic_timestep_ms=step_ms,
                       field_cache_hits=(actor_field_cache.hits if actor_field_cache else 0),
                       field_cache_misses=(actor_field_cache.misses if actor_field_cache else 0),
                       static_pose_cache_hits=(static_actor_cache.hits if static_actor_cache else 0),
                       static_pose_initial_reads=(static_actor_cache.initial_reads if static_actor_cache else 0),
                       static_pose_disabled_reason=(static_actor_cache.disabled_reason if static_actor_cache else None))
        if packet_log is not None:
            packet_log.close()
        if runtime is not None:
            runtime.close()


if __name__ == "__main__":
    main()
