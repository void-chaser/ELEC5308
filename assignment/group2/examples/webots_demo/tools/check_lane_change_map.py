"""Read-only consistency check for the chained city map assets (issue #23).

The five city assets form a chain:

    worlds/group2_city_demo_baseline.wbt                  (preserved authored map)
      -> worlds/group2_city_demo_baseline.lane_change_policy.json  (source_world_sha256)
      -> group2_city_demo_waypoints.json            (lane_change_map)
      -> group2_city_navigation_waypoints.json      (lane_change_map)
      -> issue22_city_matrix.json                   (scene.*_sha256)

The promoted demo world (worlds/group2_city_demo.wbt) is a scene derivative of
the B4 vision-navigation world and is not part of this chain.

Editing any link silently invalidates every lane-change permission downstream,
so this tool walks the chain and reports, as machine-readable JSON, whether
each link still matches the bytes on disk.

Checks, in order:

  1. world_sha256_matches_policy
  2. policy_rebuild_is_byte_identical
  3. graph_metadata_matches_policy
  4. matrix_scene_hashes_match_files
  5. world_mesh_matches_generator

Exit code 0 when every check passes, 1 otherwise. The tool never writes to the
repository; use --json to also save the report.

This is a statement about this project's generated simulation assets only. It
is not a claim about real-road law.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

TOOL = Path(__file__).resolve()
WEBOTS = TOOL.parents[1]
ROOT = TOOL.parents[3]

# The authored grid map is preserved byte-for-byte as the compatibility baseline.
# The promoted demo world (worlds/group2_city_demo.wbt) is a scene derivative of the
# B4 world, so the hash chain keeps pointing at the baseline it was recorded from.
WORLD = WEBOTS / "worlds" / "group2_city_demo_baseline.wbt"
POLICY = WEBOTS / "worlds" / "group2_city_demo_baseline.lane_change_policy.json"
GRAPH = WEBOTS / "waypoints" / "group2_city_demo_waypoints.json"
NAVIGATION = WEBOTS / "waypoints" / "group2_city_navigation_waypoints.json"
MATRIX = WEBOTS / "scenarios" / "issue22_city_matrix.json"
#: The authored world's recorded identity.  The preserved compatibility copy has
#: a different checkout name but the same bytes; the policy keeps this name.
AUTHORED_WORLD_NAME = "group2_city_demo.wbt"

MESH_LAYERS = (
    "GRID_ASPHALT", "GRID_YELLOW", "GRID_WHITE", "GRID_ZEBRA", "GRID_CURB",
    "GRID_CONCRETE", "GRID_CURB_VERTICAL", "GRID_CONCRETE_VERTICAL",
    "GRID_CURB_BOTTOM", "GRID_CONCRETE_BOTTOM",
)
FLOAT_RE = re.compile(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?")

if str(WEBOTS / "tools") not in sys.path:
    sys.path.insert(0, str(WEBOTS / "tools"))


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def crlf(text: str) -> bytes:
    return text.replace("\r\n", "\n").replace("\n", "\r\n").encode("utf-8")


def _balanced(text: str, start: int) -> int:
    depth = 0
    for index in range(start, len(text)):
        if text[index] == "{":
            depth += 1
        elif text[index] == "}":
            depth -= 1
            if depth == 0:
                return index + 1
    raise ValueError("unbalanced braces in world text")


def shape_geometry(text: str, name: str) -> list[Any]:
    match = re.search(rf"DEF\s+{re.escape(name)}\s+Shape\s*\{{", text)
    if not match:
        raise KeyError(name)
    start = text.find("{", match.start())
    body = text[start + 1:_balanced(text, start) - 1]
    points = re.search(r"coord\s+Coordinate\s*\{\s*point\s*\[(.*?)\]", body, re.DOTALL)
    indices = re.search(r"coordIndex\s*\[(.*?)\]", body, re.DOTALL)
    if not points or not indices:
        raise ValueError(f"{name} has no coord/coordIndex")
    return [[float(v) for v in FLOAT_RE.findall(points.group(1))],
            [int(v) for v in re.findall(r"-?\d+", indices.group(1))]]


def _result(name: str, ok: bool, detail: dict, reason: str | None = None) -> dict:
    record = {"name": name, "status": "PASS" if ok else "FAIL", "detail": detail}
    if reason:
        record["reason"] = reason
    return record


# ---------------------------------------------------------------------------
# 1. world -> policy
# ---------------------------------------------------------------------------
def check_world_hash(world: Path = WORLD, policy: Path = POLICY) -> dict:
    policy_data = json.loads(policy.read_text(encoding="utf-8"))
    declared = policy_data.get("source_world_sha256")
    actual = sha256_file(world)
    return _result(
        "world_sha256_matches_policy",
        declared == actual,
        {"world": str(world), "world_sha256": actual,
         "policy_source_world_sha256": declared},
        None if declared == actual else "world_hash_mismatch",
    )


# ---------------------------------------------------------------------------
# 2. generator -> policy bytes
# ---------------------------------------------------------------------------
def check_policy_rebuild(world: Path = WORLD, policy: Path = POLICY) -> dict:
    import generate_grid_roads as grid

    roads, _connected = grid.build_roads()
    mesh = grid.Mesh()
    grid.road_meshes(mesh, roads, True)
    actor_defs = [f"GRID_PARKED_{index:03d}"
                  for index in range(1, len(mesh.parking_cars) + 1)]
    rebuilt = grid.build_policy(roads, world, actor_defs,
                                source_world_file=AUTHORED_WORLD_NAME)
    generated = crlf(json.dumps(rebuilt, indent=2) + "\n")
    committed = policy.read_bytes()
    detail = {
        "generated_bytes": len(generated),
        "committed_bytes": len(committed),
        "generated_sha256": hashlib.sha256(generated).hexdigest(),
        "committed_sha256": hashlib.sha256(committed).hexdigest(),
        "actor_defs": len(actor_defs),
        "crossings": len(rebuilt.get("crossings", ())),
    }
    if generated == committed:
        return _result("policy_rebuild_is_byte_identical", True, detail)
    first = next((index for index, (a, b) in enumerate(zip(generated, committed))
                  if a != b), min(len(generated), len(committed)))
    detail["first_differing_byte"] = first
    return _result("policy_rebuild_is_byte_identical", False, detail,
                   "policy_rebuild_differs")


# ---------------------------------------------------------------------------
# 3. policy -> graphs
# ---------------------------------------------------------------------------
def check_graph_metadata(policy: Path = POLICY, world: Path = WORLD,
                         graphs: tuple[tuple[str, Path], ...] = (
                             ("demo", GRAPH), ("navigation", NAVIGATION))) -> dict:
    from lane_change_map import validated_graph_map

    policy_data = json.loads(policy.read_text(encoding="utf-8"))
    policy_hash = sha256_file(policy)
    world_hash = sha256_file(world)
    expected_boundaries = json.loads(json.dumps(policy_data.get("crossings", [])))
    for record in expected_boundaries:
        record["evidence"]["source_world_sha256"] = policy_data.get("source_world_sha256")

    rows = {}
    ok = True
    for name, path in graphs:
        graph = json.loads(path.read_text(encoding="utf-8"))
        metadata = graph.get("lane_change_map") or {}
        row = {
            "path": str(path),
            "graph_sha256": sha256_file(path),
            "policy_sha256_expected": policy_hash,
            "policy_sha256_declared": metadata.get("policy_sha256"),
            "world_sha256_expected": world_hash,
            "world_sha256_declared": metadata.get("source_world_sha256"),
            "boundary_count_declared": metadata.get("boundary_count"),
            "boundary_records": len(graph.get("lane_boundaries", [])),
            "boundaries_equal_policy": graph.get("lane_boundaries") == expected_boundaries,
            "validated": validated_graph_map(graph, world, policy) == (True, None),
        }
        row["ok"] = (row["policy_sha256_declared"] == policy_hash
                     and row["world_sha256_declared"] == world_hash
                     and row["boundary_count_declared"] == len(expected_boundaries)
                     and row["boundaries_equal_policy"]
                     and row["validated"])
        ok = ok and row["ok"]
        rows[name] = row
    return _result("graph_metadata_matches_policy", ok,
                   {"expected_boundaries": len(expected_boundaries), "graphs": rows},
                   None if ok else "graph_metadata_mismatch")


# ---------------------------------------------------------------------------
# 4. graph/world/policy -> issue22 matrix
# ---------------------------------------------------------------------------
def check_matrix(matrix: Path = MATRIX, root: Path = ROOT) -> dict:
    data = json.loads(matrix.read_text(encoding="utf-8"))
    cache: dict[str, str] = {}

    def digest(relative: str) -> str:
        if relative not in cache:
            cache[relative] = sha256_file(root / relative)
        return cache[relative]

    def scene_ok(scene: dict) -> tuple[bool, dict]:
        row = {"ok": True, "fields": {}}
        for key in ("world", "policy", "waypoint_graph"):
            path = scene.get(key)
            declared = scene.get(f"{key}_sha256")
            if not isinstance(path, str) or not isinstance(declared, str):
                row["fields"][key] = {"ok": False, "reason": "missing_field"}
                row["ok"] = False
                continue
            actual = digest(path)
            match = actual == declared
            row["fields"][key] = {"path": path, "declared": declared,
                                  "actual": actual, "ok": match}
            row["ok"] = row["ok"] and match
        return row["ok"], row

    top_ok, _top_row = scene_ok(data.get("scene", {}))
    cases = data.get("cases", [])
    failures = []
    for case in cases:
        case_ok, case_row = scene_ok(case.get("scene", {}))
        if not case_ok:
            failures.append({"scenario_id": case.get("scenario_id"),
                             "detail": case_row})
    ok = top_ok and not failures
    return _result(
        "matrix_scene_hashes_match_files", ok,
        {"matrix": str(matrix), "cases": len(cases),
         "top_level_scene_ok": top_ok, "failures": failures},
        None if ok else "matrix_scene_hash_mismatch",
    )


# ---------------------------------------------------------------------------
# 5. world mesh layer vs generator
# ---------------------------------------------------------------------------
def check_mesh_layers(world: Path = WORLD) -> dict:
    import generate_grid_roads as grid

    roads, connected = grid.build_roads()
    generated_text = grid.world_text("intersections", roads, connected)
    committed_text = world.read_text(encoding="utf-8")
    rows = {}
    ok = True
    for layer in MESH_LAYERS:
        try:
            generated = shape_geometry(generated_text, layer)
            committed = shape_geometry(committed_text, layer)
            same = generated == committed
        except (KeyError, ValueError) as error:
            rows[layer] = {"ok": False, "reason": type(error).__name__}
            ok = False
            continue
        rows[layer] = {"ok": same,
                       "committed_points": len(committed[0]) // 3,
                       "generated_points": len(generated[0]) // 3}
        ok = ok and same
    return _result("world_mesh_matches_generator", ok,
                   {"layers": rows,
                    "note": "only the mesh layer is compared; the world file "
                            "itself is not byte-reproducible (Viewpoint and "
                            "number formatting differ)"},
                   None if ok else "mesh_layer_mismatch")


# ---------------------------------------------------------------------------
# driver
# ---------------------------------------------------------------------------
def run_checks(*, world: Path = WORLD, policy: Path = POLICY,
               graph: Path = GRAPH, navigation: Path = NAVIGATION,
               matrix: Path = MATRIX, root: Path = ROOT) -> dict:
    checks = [
        check_world_hash(world, policy),
        check_policy_rebuild(world, policy),
        check_graph_metadata(policy, world,
                             (("demo", graph), ("navigation", navigation))),
        check_matrix(matrix, root),
        check_mesh_layers(world),
    ]
    passed = sum(1 for item in checks if item["status"] == "PASS")
    report = {
        "tool": "check_lane_change_map.py",
        "generated_utc": datetime.now(UTC).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "inputs": {"world": str(world), "policy": str(policy),
                   "graph": str(graph), "navigation_graph": str(navigation),
                   "matrix": str(matrix)},
        "checks": checks,
        "summary": {"checks": len(checks), "passed": passed,
                    "failed": len(checks) - passed,
                    "verdict": "PASS" if passed == len(checks) else "FAIL"},
    }
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--json", type=Path, default=None,
                        help="also write the machine-readable report here")
    parser.add_argument("--world", type=Path, default=WORLD)
    parser.add_argument("--policy", type=Path, default=POLICY)
    parser.add_argument("--graph", type=Path, default=GRAPH)
    parser.add_argument("--navigation-graph", type=Path, default=NAVIGATION)
    parser.add_argument("--matrix", type=Path, default=MATRIX)
    parser.add_argument("--root", type=Path, default=ROOT,
                        help="base directory for the relative paths in the matrix")
    args = parser.parse_args(argv)

    report = run_checks(world=args.world, policy=args.policy, graph=args.graph,
                        navigation=args.navigation_graph, matrix=args.matrix,
                        root=args.root)
    text = json.dumps(report, indent=2) + "\n"
    sys.stdout.write(text)
    if args.json:
        args.json.write_text(text, encoding="utf-8")
    summary = report["summary"]
    sys.stderr.write(f"{summary['passed']}/{summary['checks']} checks passed: "
                     f"{summary['verdict']}\n")
    for check in report["checks"]:
        if check["status"] != "PASS":
            sys.stderr.write(f"FAIL {check['name']}: {check.get('reason')}\n")
    return 0 if summary["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
