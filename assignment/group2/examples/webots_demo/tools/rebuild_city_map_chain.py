"""Rebuild and validate the complete city safety-map hash chain.

Run from repository root:
    python examples/webots_demo/tools/rebuild_city_map_chain.py

This does not modify road geometry, lane permissions, or stop rules.
It regenerates the policy using the project's actual generator, reconciles
both waypoint graphs, updates all 37 scenario hash bindings and authored
mesh provenance, and rolls back its writes if any of the five checks fail.
"""
from __future__ import annotations

import copy
import hashlib
import json
import sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
DEMO = TOOLS.parent
ROOT = DEMO.parents[1]
sys.path.insert(0, str(TOOLS))

import check_lane_change_map as checker
import generate_grid_roads as grid


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def encoded(obj: dict, *, crlf: bool = False) -> bytes:
    raw = json.dumps(obj, ensure_ascii=False, indent=2) + "\n"
    if crlf:
        raw = raw.replace("\n", "\r\n")
    return raw.encode("utf-8")


def rebuild() -> None:
    world = checker.WORLD
    policy_path = checker.POLICY
    graph_paths = (checker.GRAPH, checker.NAVIGATION)
    matrix_path = checker.MATRIX
    manifest_path = DEMO / "worlds" / "group2_city_authored_mesh.json"

    # Do not rebind permission evidence to a world with changed road meshes.
    mesh_check = checker.check_mesh_layers(world)
    if mesh_check["status"] != "PASS":
        raise RuntimeError("Road mesh differs from generator; refusing hash refresh")

    roads, _ = grid.build_roads()
    mesh = grid.Mesh()
    grid.road_meshes(mesh, roads, True)
    actors = [f"GRID_PARKED_{i:03d}" for i in range(1, len(mesh.parking_cars) + 1)]
    policy = grid.build_policy(roads, world, actors,
                               source_world_file=checker.AUTHORED_WORLD_NAME)
    policy_bytes = encoded(policy, crlf=True)
    policy_sha = digest(policy_bytes)
    world_sha = checker.sha256_file(world)

    graphs = {}
    expected = copy.deepcopy(policy["crossings"])
    for boundary in expected:
        boundary["evidence"]["source_world_sha256"] = world_sha

    for path in graph_paths:
        graph = json.loads(path.read_text(encoding="utf-8"))
        # Changing the rule set or crossing identities requires a separate
        # audited regeneration; this tool changes bindings, not permissions.
        old_boundaries = graph.get("lane_boundaries")
        if not isinstance(old_boundaries, list) or len(old_boundaries) != len(expected):
            raise RuntimeError(f"Boundary count/structure changed: {path}")
        for old, new in zip(old_boundaries, expected):
            def strip_source(v):
                v = copy.deepcopy(v)
                v.get("evidence", {}).pop("source_world_sha256", None)
                return v
            if strip_source(old) != strip_source(new):
                raise RuntimeError(f"Boundary policy changed: {path}")
        graph["lane_boundaries"] = copy.deepcopy(expected)
        graph["source_world_sha256"] = world_sha
        metadata = graph["lane_change_map"]
        metadata["source_world_sha256"] = world_sha
        metadata["policy_sha256"] = policy_sha
        metadata["boundary_count"] = len(expected)
        # Both waypoint graphs are pinned to CRLF by .gitattributes. Hash
        # the exact bytes checked out by Git, not an LF-only intermediate.
        # Otherwise all scenario bindings pass locally after generation but
        # fail in a fresh checkout on Windows/Linux/macOS.
        graphs[path] = encoded(graph, crlf=True)

    matrix = json.loads(matrix_path.read_text(encoding="utf-8"))
    navigation_hash = digest(graphs[checker.NAVIGATION])
    replacements = {
        "world": world_sha,
        "policy": policy_sha,
        "waypoint_graph": navigation_hash,
    }
    scenes = [matrix["scene"], *(case["scene"] for case in matrix["cases"])]
    for scene in scenes:
        for key, sha in replacements.items():
            if not isinstance(scene.get(key), str):
                raise TypeError(f"Missing scenario path {key}")
            # Only bind the intended city assets, never unrelated scenes.
            if (ROOT / scene[key]).resolve() != {
                "world": world, "policy": policy_path,
                "waypoint_graph": checker.NAVIGATION,
            }[key].resolve():
                raise RuntimeError(f"Unexpected scenario asset: {scene[key]}")
            scene[f"{key}_sha256"] = sha

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if "source_world_sha256" not in manifest:
        raise RuntimeError("Authored mesh provenance field missing")
    manifest["source_world_sha256"] = world_sha

    updates = {
        policy_path: policy_bytes,
        **graphs,
        matrix_path: encoded(matrix),
        manifest_path: encoded(manifest),
    }
    originals = {path: path.read_bytes() for path in updates}
    try:
        for path, contents in updates.items():
            path.write_bytes(contents)
        report = checker.run_checks()
        print(json.dumps({"summary": report["summary"],
                          "details": [(r["name"], r["status"])
                                      for r in report["checks"]]}, indent=2))
        if report["summary"]["passed"] != 5:
            raise RuntimeError("Map chain validation failed; restoring original assets")
    except BaseException:
        for path, original in originals.items():
            path.write_bytes(original)
        raise
    print("Validated 5/5; inspect and commit all five changed map artifacts.")


if __name__ == "__main__":
    rebuild()
