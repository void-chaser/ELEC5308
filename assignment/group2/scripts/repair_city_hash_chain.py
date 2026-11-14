"""Repair and verify the CRLF-dependent city asset hash chain.

The world and hand-authored mesh geometry are immutable. The four paths pinned
by .gitattributes are hashed as CRLF bytes even when an older working tree
retains LF endings. Unpinned manifest/matrix files retain their own endings.
Only the stored hash references are changed; safety validation stays enabled.
"""
from __future__ import annotations

import hashlib
import json
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORLD = "examples/webots_demo/worlds/group2_city_demo_baseline.wbt"
POLICY = "examples/webots_demo/worlds/group2_city_demo_baseline.lane_change_policy.json"
MESH = "examples/webots_demo/worlds/group2_city_authored_mesh.json"
CORE = "examples/webots_demo/waypoints/group2_city_demo_waypoints.json"
NAV = "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json"
MATRIX = "examples/webots_demo/scenarios/issue22_city_matrix.json"
PINNED_CRLF = (WORLD, POLICY, CORE, NAV)
ASSETS = (WORLD, POLICY, MESH, CORE, NAV, MATRIX)


def sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _run_git(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        ["git", *args], cwd=ROOT, text=True, capture_output=True, check=True,
    )


def _ensure_clean() -> None:
    # Do not overwrite edits to an authored world or independently reviewed
    # geometry. Git's diff comparison normalizes the content per attributes.
    for staged in (False, True):
        command = ["git", "diff", "--quiet"]
        if staged:
            command.append("--cached")
        command.extend(["--", *ASSETS])
        result = subprocess.run(command, cwd=ROOT, capture_output=True, check=False)
        if result.returncode != 0:
            raise RuntimeError(
                "City assets have uncommitted changes; commit or stash them "
                "before regenerating the hash chain. No files were modified."
            )
    for path in PINNED_CRLF:
        attr = _run_git("check-attr", "eol", "--", path).stdout.strip()
        if attr != f"{path}: eol: crlf":
            raise RuntimeError(f"{path}: expected .gitattributes eol=crlf; got {attr!r}")


def _crlf_bytes(path: str, data: bytes) -> bytes:
    # Normalize only line endings, preserving the exact authored content.
    # Existing worktrees may still be LF after .gitattributes was introduced.
    lf = data.replace(b"\r\n", b"\n")
    if b"\r" in lf:
        raise RuntimeError(f"{path}: unexpected bare CR byte; refusing normalization")
    return lf.replace(b"\n", b"\r\n")


def _reference(value: object, context: str) -> str:
    if not isinstance(value, str) or not re.fullmatch(r"[0-9a-f]{64}", value):
        raise RuntimeError(f"{context}: expected one SHA-256 hex digest")
    return value


def _same_reference(values: list[tuple[str, object]]) -> str:
    hashes = [_reference(value, name) for name, value in values]
    if len(set(hashes)) != 1:
        raise RuntimeError(
            "Existing hash references disagree: "
            + ", ".join(f"{name}={value}" for name, value in values)
        )
    return hashes[0]


def _replace_hash(data: bytes, path: str, original: str, replacement: str) -> bytes:
    if original == replacement:
        return data
    count = data.count(original.encode("ascii"))
    if count == 0:
        raise RuntimeError(
            f"{path}: expected digest {original} not found; no files were modified"
        )
    return data.replace(original.encode("ascii"), replacement.encode("ascii"))


def _verify(files: dict[str, bytes]) -> None:
    obj = {path: json.loads(files[path]) for path in (POLICY, MESH, CORE, NAV, MATRIX)}
    world_hash, policy_hash, graph_hash = (
        sha(files[WORLD]), sha(files[POLICY]), sha(files[NAV])
    )
    if obj[POLICY]["source_world_sha256"] != world_hash:
        raise RuntimeError("Policy world hash mismatch")
    if obj[MESH]["source_world_sha256"] != world_hash:
        raise RuntimeError("Authored mesh world hash mismatch")
    for path in (CORE, NAV):
        graph = obj[path]
        lane_map = graph["lane_change_map"]
        if (lane_map["source_world_sha256"] != world_hash
                or lane_map["policy_sha256"] != policy_hash
                or lane_map["valid"] is not True):
            raise RuntimeError(f"{path}: inconsistent or disabled lane-change map")
        if graph.get("source_world_sha256") != world_hash:
            raise RuntimeError(f"{path}: stale top-level source_world_sha256")
    expected = {
        "world_sha256": world_hash,
        "policy_sha256": policy_hash,
        "waypoint_graph_sha256": graph_hash,
    }
    matrix = obj[MATRIX]
    for i, scene in enumerate([matrix["scene"], *(c["scene"] for c in matrix["cases"])]):
        if any(scene[key] != value for key, value in expected.items()):
            raise RuntimeError(f"Scenario scene {i}: inconsistent hash chain")
    print("Hash-chain verification passed:", json.dumps(expected, indent=2))


def main() -> None:
    _ensure_clean()
    original = {path: (ROOT / path).read_bytes() for path in ASSETS}
    files = dict(original)
    for path in PINNED_CRLF:
        files[path] = _crlf_bytes(path, files[path])

    existing = {path: json.loads(original[path]) for path in (POLICY, MESH, CORE, NAV, MATRIX)}
    old_world = _same_reference([
        ("policy source", existing[POLICY]["source_world_sha256"]),
        ("mesh source", existing[MESH]["source_world_sha256"]),
        ("core source", existing[CORE]["lane_change_map"]["source_world_sha256"]),
        ("nav source", existing[NAV]["lane_change_map"]["source_world_sha256"]),
        ("matrix world", existing[MATRIX]["scene"]["world_sha256"]),
    ])
    old_policy = _same_reference([
        ("core policy", existing[CORE]["lane_change_map"]["policy_sha256"]),
        ("nav policy", existing[NAV]["lane_change_map"]["policy_sha256"]),
        ("matrix policy", existing[MATRIX]["scene"]["policy_sha256"]),
    ])
    old_nav = _reference(existing[MATRIX]["scene"]["waypoint_graph_sha256"], "matrix graph")

    new_world = sha(files[WORLD])
    for path in (POLICY, MESH, CORE, NAV, MATRIX):
        files[path] = _replace_hash(files[path], path, old_world, new_world)
    new_policy = sha(files[POLICY])
    for path in (CORE, NAV, MATRIX):
        files[path] = _replace_hash(files[path], path, old_policy, new_policy)
    new_nav = sha(files[NAV])
    files[MATRIX] = _replace_hash(files[MATRIX], MATRIX, old_nav, new_nav)

    # Validate the complete new chain *before* changing any working files.
    _verify(files)
    for path in ASSETS:
        if files[path] != original[path]:
            (ROOT / path).write_bytes(files[path])
            print(f"Updated {path}")
    print(_run_git("status", "--short", "--", *ASSETS).stdout)


if __name__ == "__main__":
    main()
