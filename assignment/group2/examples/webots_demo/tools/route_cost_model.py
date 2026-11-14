"""Versioned route cost model shared by the search, the plan and the reports.

The route search minimises estimated travel time.  The estimate uses the speeds
the vehicle actually executes, not the map speed limit:

* ordinary lane: min(road limit, junction_config.ROAD_SPEED_CAP_MPS);
* junction connector: the connector's own curvature cap
  (sqrt(lateral_accel * real radius), clamped to [TRAVERSE_MIN, ROAD_CAP]);
* after each connector the vehicle reacquires the visual lane at
  junction_config.REACQUIRE_SPEED_CAP_MPS for at most
  junction_config.REACQUIRE_MAX_DISTANCE_M.  The time that costs relative to
  travelling the same distance at the road cap is added once per connector.

Every term is a speed or a distance declared in junction_config; there is no
unstated penalty weight.  The previous estimator divided by the map speed limit
(up to 22.2 m/s) on a vehicle capped at 5.0 m/s, which made a fast road look
cheap and a slow but shorter route look expensive.

The same model also carries the per-connector vehicle-geometry record, so the
search can exclude a connector that cannot be executed before it searches.
"""
from __future__ import annotations

import sys
from collections import OrderedDict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

_CONTROLLER = Path(__file__).resolve().parents[1] / "controllers" / "group2_demo"
if str(_CONTROLLER) not in sys.path:
    sys.path.insert(0, str(_CONTROLLER))

import connector_geometry
import junction_config

COST_MODEL_ID = "vision_route_time_v2"
CONNECTOR_TYPES = frozenset({"straight", "left", "right"})
#: The lowest speed the estimator will divide by.  It is the same floor the
#: execution profile uses for a traverse, so an estimate cannot diverge.
MIN_SPEED_MPS = junction_config.TRAVERSE_MIN_SPEED_MPS
#: The connector-geometry pass is the only expensive part of the model.  The real
#: city graph is built once and reused; small hand-built graphs (tests, diagnostics)
#: are never cached, so a mutated test graph can never see a stale model.
_CACHE_LIMIT = 3
_CACHE_MIN_EDGES = 2000


def connector_id_of_node(node: Any) -> str | None:
    """Return junction:connector for a connector node id, else None."""
    if not isinstance(node, str):
        return None
    parts = node.split(":")
    if len(parts) >= 3 and len(parts[1]) >= 2 and parts[1][0] in "CX" \
            and parts[1][1:].isdigit():
        return parts[0] + ":" + parts[1]
    return None


def connector_id_of(edge: dict[str, Any]) -> str | None:
    """Return junction:connector for a junction connector edge, else None.

    The identity comes from whichever endpoint is a connector node and must
    agree with the edge's junction_id.
    """
    junction = edge.get("junction_id")
    for node in (edge.get("from"), edge.get("to")):
        identity = connector_id_of_node(node)
        if identity is None:
            continue
        if junction is not None and identity.split(":")[0] != junction:
            return None
        return identity
    return None


_MODEL_CACHE: OrderedDict[int, tuple[dict[str, Any], RouteCostModel]] = OrderedDict()


@dataclass
class RouteCostModel:
    """Minimise seconds, using the speeds this vehicle really executes."""

    road_speed_mps: float
    reacquire_speed_mps: float
    reacquire_distance_m: float
    connector_speeds: dict[str, float] = field(default_factory=dict)
    connector_records: dict[str, dict[str, Any]] = field(default_factory=dict)
    connector_index: dict[str, tuple[str, str, str]] = field(default_factory=dict)
    unresolved: list[str] = field(default_factory=list)

    @property
    def model_id(self) -> str:
        return COST_MODEL_ID

    @property
    def max_speed_mps(self) -> float:
        """Fastest speed the estimator can assume; used by the A* heuristic."""
        return max(self.road_speed_mps, MIN_SPEED_MPS)

    @property
    def reacquire_overhead_s(self) -> float:
        return (self.reacquire_distance_m / self.reacquire_speed_mps
                - self.reacquire_distance_m / self.road_speed_mps)

    @classmethod
    def from_graph(cls, graph: dict[str, Any],
                   *, cache: bool = True,
                   road_speed_mps: float = junction_config.ROAD_SPEED_CAP_MPS,
                   reacquire_speed_mps: float = junction_config.REACQUIRE_SPEED_CAP_MPS,
                   reacquire_distance_m: float = junction_config.REACQUIRE_MAX_DISTANCE_M
                   ) -> RouteCostModel:
        if (cache and _CACHE_MIN_EDGES <= len(graph.get("edges", ()))
                and road_speed_mps == junction_config.ROAD_SPEED_CAP_MPS
                and reacquire_speed_mps == junction_config.REACQUIRE_SPEED_CAP_MPS
                and reacquire_distance_m == junction_config.REACQUIRE_MAX_DISTANCE_M):
            key = id(graph)
            entry = _MODEL_CACHE.get(key)
            if entry is not None and entry[0] is graph:
                _MODEL_CACHE.move_to_end(key)
                return entry[1]
            model = cls._build(graph, road_speed_mps, reacquire_speed_mps,
                               reacquire_distance_m)
            _MODEL_CACHE[key] = (graph, model)
            _MODEL_CACHE.move_to_end(key)
            while len(_MODEL_CACHE) > _CACHE_LIMIT:
                _MODEL_CACHE.popitem(last=False)
            return model
        return cls._build(graph, road_speed_mps, reacquire_speed_mps,
                          reacquire_distance_m)

    @classmethod
    def _build(cls, graph: dict[str, Any], road_speed_mps: float,
               reacquire_speed_mps: float,
               reacquire_distance_m: float) -> RouteCostModel:
        model = cls(road_speed_mps=float(road_speed_mps),
                    reacquire_speed_mps=float(reacquire_speed_mps),
                    reacquire_distance_m=float(reacquire_distance_m))
        index: dict[str, tuple[str, str, str]] = {}
        for edge in graph["edges"]:
            if edge.get("type") not in CONNECTOR_TYPES:
                continue
            identity = connector_id_of(edge)
            if identity is None:
                continue
            junction = edge.get("junction_id")
            entry = edge.get("from_lane_id")
            exit_lane = edge.get("to_lane_id")
            if not junction or not entry or not exit_lane:
                continue
            index.setdefault(identity, (junction, entry, exit_lane))
        model.connector_index = index
        unresolved: list[str] = []
        for identity, (junction, entry, exit_lane) in index.items():
            try:
                record = connector_geometry.connector_geometry(
                    graph, junction, entry, exit_lane, identity)
            except (KeyError, IndexError, ValueError, ZeroDivisionError):
                # A hand-built or partial graph may not carry the full road,
                # junction and lane geometry.  The connector stays usable for the
                # search (the execution plan still validates it) and is reported.
                unresolved.append(identity)
                continue
            model.connector_records[identity] = record
            model.connector_speeds[identity] = float(record["speed_cap_mps"])
        model.unresolved = unresolved
        return model

    # -- edge classification ---------------------------------------------------

    def connector_identity(self, edge: dict[str, Any]) -> str | None:
        return connector_id_of(edge)

    def is_connector(self, edge: dict[str, Any]) -> bool:
        return edge.get("type") in CONNECTOR_TYPES

    def connector_executable(self, edge: dict[str, Any]) -> bool:
        identity = connector_id_of(edge)
        if identity is None:
            return True
        record = self.connector_records.get(identity)
        return bool(record and record["passed"])

    def connector_record(self, identity: str) -> dict[str, Any] | None:
        return self.connector_records.get(identity)

    def connector_speed_mps(self, edge: dict[str, Any]) -> float:
        identity = connector_id_of(edge)
        speed = self.connector_speeds.get(identity) if identity else None
        if speed is None:
            speed = min(self._raw_speed(edge), self.road_speed_mps)
        return max(float(speed), MIN_SPEED_MPS)

    def _raw_speed(self, edge: dict[str, Any]) -> float:
        value = edge.get("speed_mps")
        try:
            return float(value)
        except (TypeError, ValueError):
            return self.road_speed_mps

    def edge_speed_mps(self, edge: dict[str, Any]) -> float:
        """The speed the execution profile can sustain on this edge."""
        if self.is_connector(edge):
            return self.connector_speed_mps(edge)
        return max(min(self._raw_speed(edge), self.road_speed_mps), MIN_SPEED_MPS)

    def edge_time_s(self, edge: dict[str, Any], length_m: float) -> float:
        """Estimated seconds for one edge, including the connector-exit reacquire."""
        length = max(float(length_m), 0.0)
        time = length / self.edge_speed_mps(edge)
        if (connector_id_of_node(edge.get("from")) is not None
                and connector_id_of_node(edge.get("to")) is None):
            # Leaving the connector into the exit lane: the visual lane has to be
            # reacquired at the reacquire cap for at most REACQUIRE_MAX_DISTANCE_M.
            time += self.reacquire_overhead_s
        return time

    def as_record(self) -> dict[str, Any]:
        return {
            "model_id": COST_MODEL_ID,
            "road_speed_mps": self.road_speed_mps,
            "reacquire_speed_mps": self.reacquire_speed_mps,
            "reacquire_distance_m": self.reacquire_distance_m,
            "reacquire_overhead_s": round(self.reacquire_overhead_s, 6),
            "connectors": len(self.connector_speeds),
            "connector_speed_range_mps": (
                None if not self.connector_speeds else
                [min(self.connector_speeds.values()),
                 max(self.connector_speeds.values())]),
            "unexecutable_connectors": sum(
                1 for record in self.connector_records.values()
                if not record["passed"]),
            "unresolved_connectors": len(self.unresolved),
            "terms": ["road_min_limit_and_cap", "connector_curvature_cap",
                      "connector_exit_reacquire"],
        }
