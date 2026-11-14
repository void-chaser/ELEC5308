#!/usr/bin/env python3
"""Baseline re-check for issue #23 (phase 0).

Re-derives every "known fact" from the checked-in bytes and writes
baseline.json.  Nothing is taken on trust from the issue text.

The generator is imported here on purpose: phase 0 is about reproducibility of
the assets, not about an independent oracle (that is mesh_policy_oracle.py).
"""
from __future__ import annotations

import hashlib
import json
import re
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
WEBOTS = ROOT / "examples" / "webots_demo"
TOOLS = WEBOTS / "tools"
CONTROLLER = WEBOTS / "controllers" / "group2_demo"
sys.path[:0] = [str(TOOLS), str(CONTROLLER)]

import generate_grid_roads as grid  # noqa: E402
import generate_webots_waypoints as waypoint_generator  # noqa: E402

WORLD = WEBOTS / "worlds" / "group2_city_demo.wbt"
POLICY = WORLD.with_suffix(".lane_change_policy.json")
GRAPHS = {
    "demo": WEBOTS / "waypoints" / "group2_city_demo_waypoints.json",
    "navigation": WEBOTS / "waypoints" / "group2_city_navigation_waypoints.json",
}
MATRIX = WEBOTS / "scenarios" / "issue22_city_matrix.json"
OUT = HERE / "baseline.json"

EXPECTED = {
    "world_sha256": "aa689ec12ebf9f7c9c1f3a1d740796ce59770e79cdef071fedaa5121815ef22b",
    "policy_sha256": "6e39ee15e7f49125d9028ebcfb85744f9b71aa167593e60bef866012837afac3",
    "policy_bytes": 157420,
    "crossings": 152,
    "roads": 24,
    "junctions": 9,
    "actors": 58,
}
LAYERS = (
    "GRID_ASPHALT", "GRID_YELLOW", "GRID_WHITE", "GRID_ZEBRA", "GRID_CURB",
    "GRID_CONCRETE", "GRID_CURB_VERTICAL", "GRID_CONCRETE_VERTICAL",
    "GRID_CURB_BOTTOM", "GRID_CONCRETE_BOTTOM",
)
FLOAT = r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?"


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def crlf(text: str) -> str:
    return text.replace("\r\n", "\n").replace("\n", "\r\n")


def balanced(text: str, start: int) -> int:
    depth = 0
    for index in range(start, len(text)):
        if text[index] == "{":
            depth += 1
        elif text[index] == "}":
            depth -= 1
            if depth == 0:
                return index + 1
    raise ValueError("unbalanced")


def shape_geometry(text: str, name: str) -> tuple[list[float], list[int]]:
    match = re.search(rf"DEF\s+{re.escape(name)}\s+Shape\s*\{{", text)
    if not match:
        raise AssertionError(f"missing {name}")
    start = text.find("{", match.start())
    body = text[start + 1:balanced(text, start) - 1]
    points = re.search(r"coord\s+Coordinate\s*\{\s*point\s*\[(.*?)\]", body, re.DOTALL)
    indices = re.search(r"coordIndex\s*\[(.*?)\]", body, re.DOTALL)
    return ([float(v) for v in re.findall(FLOAT, points.group(1))],
            [int(v) for v in re.findall(r"-?\d+", indices.group(1))])


def block(text: str, pattern: str) -> str:
    match = re.search(pattern, text)
    start = text.find("{", match.start())
    return text[start:balanced(text, start)]


def main() -> int:
    committed_world = WORLD.read_bytes()
    committed_policy = POLICY.read_bytes()

    roads, connected = grid.build_roads()
    generated_text = grid.world_text("intersections", roads, connected)
    generated_world = crlf(generated_text).encode("utf-8")

    mesh = grid.Mesh()
    grid.road_meshes(mesh, roads, True)
    actor_defs = [f"GRID_PARKED_{index:03d}"
                  for index in range(1, len(mesh.parking_cars) + 1)]
    rebuilt_policy = grid.build_policy(roads, WORLD, actor_defs)
    generated_policy = crlf(json.dumps(rebuilt_policy, indent=2) + "\n").encode("utf-8")

    policy = json.loads(committed_policy.decode("utf-8"))
    direction_side = {}
    for record in policy["crossings"]:
        key = f"{record['direction']}-{record['from_side']}"
        direction_side[key] = direction_side.get(key, 0) + 1
    roads_in_world, junctions = waypoint_generator.parse_world(WORLD)
    world_text = committed_world.decode("utf-8")
    actor_matches = re.findall(r"(?m)^DEF\s+(GRID_PARKED_\d{3})\s+", world_text)

    committed_lines = world_text.replace("\r\n", "\n").split("\n")
    generated_lines = generated_text.split("\n")
    first_diff = None
    for index, (a, b) in enumerate(zip(committed_lines, generated_lines)):
        if a != b:
            first_diff = {"line_index_1_based": index + 1,
                          "committed": a[:160], "generated": b[:160]}
            break

    layer_equal = {}
    for layer in LAYERS:
        layer_equal[layer] = shape_geometry(generated_text, layer) == shape_geometry(world_text, layer)

    committed_viewpoint = block(world_text, r"Viewpoint\s*\{")
    generated_viewpoint = block(generated_text, r"Viewpoint\s*\{")

    def friction(source: str) -> str:
        # Keep the raw bytes (minus the CR of CRLF) so a formatting-only change
        # is visible instead of being normalised away.
        match = re.search(r"coulombFriction\s*\[([^\]]*)\]", source)
        return match.group(1).replace("\r\n", "\n")

    git_head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT,
                              capture_output=True, text=True).stdout.strip()

    payload = {
        "baseline_ref": "upstream/main = ccbc48b1cc9795302dc34423354dbb0dc4221001",
        "head_at_baseline": git_head,
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "assets": {
            "world": {"path": WORLD.relative_to(ROOT).as_posix(),
                      "bytes": len(committed_world), "sha256": sha256(WORLD)},
            "policy": {"path": POLICY.relative_to(ROOT).as_posix(),
                       "bytes": len(committed_policy), "sha256": sha256(POLICY)},
            "graphs": {name: {"path": path.relative_to(ROOT).as_posix(),
                              "bytes": path.stat().st_size, "sha256": sha256(path)}
                       for name, path in GRAPHS.items()},
            "matrix": {"path": MATRIX.relative_to(ROOT).as_posix(),
                       "bytes": MATRIX.stat().st_size, "sha256": sha256(MATRIX)},
        },
        "chain": {
            "world_sha_matches_policy_source": (
                sha256(WORLD) == policy["source_world_sha256"]),
            "policy_sha_matches_graph_metadata": all(
                json.loads(path.read_text(encoding="utf-8"))
                ["lane_change_map"]["policy_sha256"] == sha256(POLICY)
                for path in GRAPHS.values()),
        },
        "policy_counts": {
            "crossings": len(policy["crossings"]),
            "by_direction_side": direction_side,
            "roads": len(policy["roads"]),
            "actor_defs": len(policy["actor_defs"]),
            "schema_version": policy["schema_version"],
        },
        "world_counts": {
            "roads": len(roads_in_world),
            "junctions": len(junctions),
            "parked_actors": len(actor_matches),
        },
        "expected": EXPECTED,
        "expected_matches": {
            "world_sha256": sha256(WORLD) == EXPECTED["world_sha256"],
            "policy_sha256": sha256(POLICY) == EXPECTED["policy_sha256"],
            "policy_bytes": len(committed_policy) == EXPECTED["policy_bytes"],
            "crossings": len(policy["crossings"]) == EXPECTED["crossings"],
            "roads": len(roads_in_world) == EXPECTED["roads"],
            "junctions": len(junctions) == EXPECTED["junctions"],
            "actors": len(actor_matches) == EXPECTED["actors"],
            "direction_side_each_38": all(
                direction_side.get(key) == 38
                for key in ("F-left", "F-right", "B-left", "B-right")),
        },
        "d10_policy_rebuild": {
            "generated_bytes": len(generated_policy),
            "committed_bytes": len(committed_policy),
            "byte_identical_after_crlf": generated_policy == committed_policy,
            "sha256": hashlib.sha256(generated_policy).hexdigest(),
        },
        "d04_world_rebuild": {
            "generated_bytes_crlf": len(generated_world),
            "committed_bytes": len(committed_world),
            "byte_identical_after_crlf": generated_world == committed_world,
            "first_differing_line": first_diff,
            "viewpoint_committed": committed_viewpoint.strip(),
            "viewpoint_generated": generated_viewpoint.strip(),
            "viewpoint_differs": committed_viewpoint != generated_viewpoint,
            "coulomb_friction_committed": friction(world_text),
            "coulomb_friction_generated": friction(generated_text),
            "coulomb_friction_differs": friction(world_text) != friction(generated_text),
            "mesh_layers_identical": layer_equal,
            "mesh_layers_all_identical": all(layer_equal.values()),
        },
    }
    payload["verdict"] = ("PASS" if all(payload["expected_matches"].values())
                          and payload["chain"]["world_sha_matches_policy_source"]
                          and payload["chain"]["policy_sha_matches_graph_metadata"]
                          and payload["d10_policy_rebuild"]["byte_identical_after_crlf"]
                          and payload["d04_world_rebuild"]["mesh_layers_all_identical"]
                          else "FAIL")
    OUT.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload["expected_matches"], indent=1))
    print("chain", json.dumps(payload["chain"]))
    print("d10 identical:", payload["d10_policy_rebuild"]["byte_identical_after_crlf"])
    print("d04 generated/committed bytes:",
          payload["d04_world_rebuild"]["generated_bytes_crlf"],
          payload["d04_world_rebuild"]["committed_bytes"])
    print("d04 mesh layers identical:",
          payload["d04_world_rebuild"]["mesh_layers_all_identical"])
    print("d04 viewpoint differs:",
          payload["d04_world_rebuild"]["viewpoint_differs"],
          "| friction differs:",
          payload["d04_world_rebuild"]["coulomb_friction_differs"])
    print("verdict", payload["verdict"])
    return 0 if payload["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
