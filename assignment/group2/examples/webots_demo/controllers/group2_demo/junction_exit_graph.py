"""Apply the generated exit-selection configuration to the base graph.

The base navigation graph stays untouched.  This module inserts only the
connectors the generator marked route_enabled, under new identities
(`<junction>:X<8 hex>`), and records the base graph hash, the configuration
hash and a derived-graph hash.  A connector whose geometry digest does not
match the configuration, whose lanes are missing, or whose identity already
exists is refused; the runtime never silently falls back to the base graph
for a vision-navigation request.

The module is pure: it does not drive and does not modify the loaded base
dictionary in place.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
from typing import Any

CONFIG_RELATIVE = "examples/webots_demo/config/junction_exit_selection_v2.json"
#: Acceptance-only override.  The normal launcher strips this variable; the B4
#: F1 probe sets it to its own versioned configuration so the production config
#: and its historical SHA-256 stay untouched.
CONFIG_ENV = "GROUP2_EXIT_SELECTION_CONFIG"
SCHEMA = "junction_exit_selection_config/v1"
RULE_VERSION = "junction_exit_select_v2"
CONNECTOR_TYPES = frozenset({"straight", "left", "right"})


class ExitSelectionError(ValueError):
    """Raised when the configuration cannot be applied safely."""


def sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def load_config(path: str | Path | None = None) -> tuple[dict[str, Any], str]:
    if path is None:
        override = os.environ.get(CONFIG_ENV)
        config_path = (Path(override) if override
                       else _repo_root() / CONFIG_RELATIVE)
    else:
        config_path = Path(path)
    raw = config_path.read_bytes()
    return json.loads(raw.decode("utf-8")), sha256(raw)


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[4]


def _geometry_digest(record: dict[str, Any]) -> str:
    nodes = record.get("nodes") or []
    payload = {
        "rule_version": record.get("rule_version"),
        "junction_id": record.get("junction_id"),
        "entry_lane_id": record.get("entry_lane_id"),
        "exit_lane_id": record.get("exit_lane_id"),
        "maneuver": record.get("maneuver"),
        "nodes": [[round(float(node[0]), 6), round(float(node[1]), 6),
                   round(float(node[2]), 9)] for node in nodes],
    }
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return sha256(encoded)


def derived_digest(base_sha: str, config_sha: str, connectors: dict[str, Any]) -> str:
    payload = {
        "schema": "junction_exit_graph/v1",
        "rule_version": RULE_VERSION,
        "base_graph_sha256": base_sha,
        "config_sha256": config_sha,
        "connectors": [
            {
                "id": record["id"],
                "junction_id": record["junction_id"],
                "entry_lane_id": record["entry_lane_id"],
                "exit_lane_id": record["exit_lane_id"],
                "maneuver": record["maneuver"],
                "geometry_sha256": record["geometry_sha256"],
            }
            for record in sorted(connectors.values(), key=lambda item: item["id"])
        ],
    }
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return sha256(encoded)


def apply_exit_selection(graph: dict[str, Any], config: dict[str, Any],
                         config_sha256: str, *,\
                         base_graph_sha256: str | None = None) -> tuple[dict[str, Any], dict[str, Any]]:
    """Return a derived graph and its metadata, or raise ExitSelectionError."""
    if config.get("schema") != SCHEMA:
        raise ExitSelectionError("unexpected configuration schema")
    if config.get("rule_version") != RULE_VERSION:
        raise ExitSelectionError("configuration rule_version mismatch")
    if base_graph_sha256 is not None and config.get("base_graph_sha256") != base_graph_sha256:
        raise ExitSelectionError(
            "the configuration was generated from a different base graph")
    lanes = graph["lanes"]
    waypoints = graph["waypoints"]
    connectors: dict[str, Any] = {}
    known_nodes = set(waypoints)
    new_nodes: dict[str, Any] = {}
    new_edges: list[dict[str, Any]] = []
    for record in config.get("connectors", ()):
        if record.get("status") != "route_enabled":
            continue
        identity = str(record.get("id") or "")
        if not identity or identity in connectors:
            raise ExitSelectionError("missing or duplicate connector id")
        if identity in {edge.get("connector_id") for edge in graph["edges"]}:
            raise ExitSelectionError("connector identity collides with the base graph: " + identity)
        junction = str(record.get("junction_id") or "")
        entry = str(record.get("entry_lane_id") or "")
        exit_lane = str(record.get("exit_lane_id") or "")
        if junction not in graph.get("junctions", {}):
            raise ExitSelectionError("unknown junction " + junction)
        if entry not in lanes or exit_lane not in lanes:
            raise ExitSelectionError("missing entry/exit lane for " + identity)
        if record.get("maneuver") not in CONNECTOR_TYPES:
            raise ExitSelectionError("unsupported maneuver for " + identity)
        if record.get("rule_version") != RULE_VERSION:
            raise ExitSelectionError("connector rule_version mismatch for " + identity)
        if not identity.startswith(junction + ":X"):
            raise ExitSelectionError("connector identity is not in the X namespace: " + identity)
        nodes = record.get("nodes") or []
        if len(nodes) < 2:
            raise ExitSelectionError("connector needs at least two interior nodes: " + identity)
        digest = _geometry_digest(record)
        if digest != record.get("geometry_sha256"):
            raise ExitSelectionError("geometry digest mismatch for " + identity)
        entry_ids = lanes[entry]["waypoint_ids"]
        exit_ids = lanes[exit_lane]["waypoint_ids"]
        entry_node = entry_ids[-1]
        exit_node = exit_ids[0]
        if entry_node not in waypoints or exit_node not in waypoints:
            raise ExitSelectionError("connector endpoint is absent from the graph")
        chain = []
        for index, node in enumerate(nodes):
            if len(node) != 3:
                raise ExitSelectionError("connector node is not (x, y, heading)")
            node_id = f"{identity}:{index:04d}"
            if node_id in known_nodes:
                raise ExitSelectionError("connector node id already exists: " + node_id)
            x, y, heading = (float(value) for value in node)
            if not all(math.isfinite(value) for value in (x, y, heading)):
                raise ExitSelectionError("connector node is not finite")
            new_nodes[node_id] = {
                "id": node_id,
                "x": x, "y": y, "z": float(waypoints[entry_node].get("z", 0.0)),
                "heading_rad": heading,
                "heading_deg": math.degrees(heading),
                "kind": "curve",
                "road_id": None,
                "lane_id": None,
                "lane_index": None,
                "direction": None,
                "junction_id": junction,
                "maneuver": record["maneuver"],
                "from_lane_id": entry,
                "to_lane_id": exit_lane,
                "type": record["maneuver"] + "_turn",
                "next": [], "previous": [],
                "speed_mps": float(record.get("speed_cap_mps") or 5.0),
            }
            chain.append(node_id)
        speed = float(record.get("geometry", {}).get("speed_cap_mps") or 5.0)
        previous = entry_node
        for node_id in chain:
            new_edges.append({
                "from": previous, "to": node_id, "type": record["maneuver"],
                "speed_mps": speed, "junction_id": junction,
                "from_lane_id": entry, "to_lane_id": exit_lane,
                "rule_version": RULE_VERSION, "connector_id": identity,
            })
            previous = node_id
        new_edges.append({
            "from": previous, "to": exit_node, "type": record["maneuver"],
            "speed_mps": speed, "junction_id": junction,
            "from_lane_id": entry, "to_lane_id": exit_lane,
            "rule_version": RULE_VERSION, "connector_id": identity,
        })
        connectors[identity] = {
            "id": identity,
            "junction_id": junction,
            "entry_lane_id": entry,
            "exit_lane_id": exit_lane,
            "maneuver": record["maneuver"],
            "rule_version": RULE_VERSION,
            "geometry_sha256": digest,
            "nodes": finite_nodes(nodes),
            "conditions": record.get("conditions") or {"merge_yield": False},
            "status": "route_enabled",
            "evidence": record.get("evidence"),
            "release_id": record.get("release_id"),
            "speed_cap_mps": speed,
            "min_radius_m": (record.get("geometry") or {}).get("min_radius_m"),
            "lane_change_evidence": record.get("lane_change_evidence"),
        }
    if not connectors:
        raise ExitSelectionError("no route_enabled connectors in the configuration")
    derived = dict(graph)
    derived["waypoints"] = {**waypoints, **new_nodes}
    derived["edges"] = [*graph["edges"], *new_edges]
    probes = {item["id"]: item for item in config.get("probes", ()) if item.get("id")}
    digest = derived_digest(base_graph_sha256 or "", config_sha256, connectors)
    derived["junction_connections"] = {
        "schema": "junction_exit_graph/v1",
        "rule_version": RULE_VERSION,
        "config_sha256": config_sha256,
        "base_graph_sha256": base_graph_sha256,
        "derived_graph_sha256": digest,
        "connectors": connectors,
        "probes": probes,
    }
    derived["summary"] = dict(graph.get("summary") or {})
    derived["summary"]["junction_exit_selection"] = {
        "rule_version": RULE_VERSION,
        "connectors": len(connectors),
        "derived_graph_sha256": digest,
    }
    meta = {
        "schema": "junction_exit_graph/v1",
        "rule_version": RULE_VERSION,
        "base_graph_sha256": base_graph_sha256,
        "config_sha256": config_sha256,
        "derived_graph_sha256": digest,
        "connectors": sorted(connectors),
        "probes": sorted(probes),
    }
    return derived, meta


def finite_nodes(nodes) -> list[list[float]]:
    return [[round(float(value), 6) for value in node] for node in nodes]


def load_selected_graph(base_graph: dict[str, Any], base_sha256: str,
                        config_path: str | Path | None = None
                        ) -> tuple[dict[str, Any], dict[str, Any]]:
    config, config_sha = load_config(config_path)
    return apply_exit_selection(base_graph, config, config_sha,
                                base_graph_sha256=base_sha256)