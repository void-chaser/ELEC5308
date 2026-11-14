"""Tests for tools/check_lane_change_map.py (issue #23).

The checker exists so that editing any link of the
world -> policy -> graph -> matrix chain fails loudly instead of silently
revoking (or worse, silently keeping) lane-change permissions. These tests
tamper with one link at a time and assert the checker reports FAIL.
"""
from __future__ import annotations

import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
TOOLS = ROOT / "examples" / "webots_demo" / "tools"
sys.path.insert(0, str(TOOLS))

import check_lane_change_map as checker

EXPECTED_CHECKS = [
    "world_sha256_matches_policy",
    "policy_rebuild_is_byte_identical",
    "graph_metadata_matches_policy",
    "matrix_scene_hashes_match_files",
    "world_mesh_matches_generator",
]


def tamper_world(tmp_path: Path) -> Path:
    source = checker.WORLD.read_bytes()
    target = tmp_path / "tampered.wbt"
    target.write_bytes(source[:-1] + bytes([source[-1] ^ 0x01]))
    assert target.stat().st_size == len(source)
    return target


def tamper_policy(tmp_path: Path) -> Path:
    data = json.loads(checker.POLICY.read_text(encoding="utf-8"))
    data["crossings"][0]["longitudinal_range_m"] = [20.0, 58.0]
    target = tmp_path / "tampered.lane_change_policy.json"
    target.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    return target


def tamper_graph(tmp_path: Path) -> Path:
    data = json.loads(checker.GRAPH.read_text(encoding="utf-8"))
    data["lane_change_map"]["boundary_count"] = 151
    target = tmp_path / "tampered_waypoints.json"
    target.write_text(json.dumps(data) + "\n", encoding="utf-8")
    return target


def tamper_matrix(tmp_path: Path) -> Path:
    data = json.loads(checker.MATRIX.read_text(encoding="utf-8"))
    data["cases"][0]["scene"]["world_sha256"] = "0" * 64
    target = tmp_path / "tampered_matrix.json"
    target.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    return target


def status_of(report: dict, name: str) -> str:
    return next(item["status"] for item in report["checks"] if item["name"] == name)


def test_checked_in_chain_passes():
    report = checker.run_checks()
    assert [item["name"] for item in report["checks"]] == EXPECTED_CHECKS
    assert report["summary"]["verdict"] == "PASS"
    assert report["summary"]["failed"] == 0
    assert json.dumps(report)


def test_main_returns_zero_on_the_checked_in_chain(capsys):
    assert checker.main([]) == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["summary"]["verdict"] == "PASS"


def test_world_hash_check_detects_one_changed_byte(tmp_path):
    report = checker.check_world_hash(tamper_world(tmp_path), checker.POLICY)
    assert report["status"] == "FAIL"
    assert report["reason"] == "world_hash_mismatch"


def test_policy_rebuild_detects_a_hand_edited_crossing(tmp_path):
    report = checker.check_policy_rebuild(checker.WORLD, tamper_policy(tmp_path))
    assert report["status"] == "FAIL"
    assert report["reason"] == "policy_rebuild_differs"
    assert report["detail"]["generated_sha256"] != report["detail"]["committed_sha256"]


def test_policy_rebuild_is_byte_identical_on_the_checked_in_policy():
    report = checker.check_policy_rebuild()
    assert report["status"] == "PASS"
    assert report["detail"]["generated_bytes"] == report["detail"]["committed_bytes"]


def test_graph_metadata_check_detects_a_stale_boundary_count(tmp_path):
    report = checker.check_graph_metadata(
        checker.POLICY, checker.WORLD,
        (("demo", tamper_graph(tmp_path)), ("navigation", checker.NAVIGATION)))
    assert report["status"] == "FAIL"
    assert report["reason"] == "graph_metadata_mismatch"
    assert report["detail"]["graphs"]["demo"]["ok"] is False
    assert report["detail"]["graphs"]["navigation"]["ok"] is True


def test_graph_metadata_check_detects_a_dropped_boundary_record(tmp_path):
    data = json.loads(checker.GRAPH.read_text(encoding="utf-8"))
    data["lane_boundaries"] = data["lane_boundaries"][:-1]
    target = tmp_path / "short_waypoints.json"
    target.write_text(json.dumps(data) + "\n", encoding="utf-8")
    report = checker.check_graph_metadata(
        checker.POLICY, checker.WORLD, (("demo", target),))
    assert report["status"] == "FAIL"
    assert report["detail"]["graphs"]["demo"]["boundaries_equal_policy"] is False


def test_matrix_check_detects_a_stale_scene_hash(tmp_path):
    report = checker.check_matrix(tamper_matrix(tmp_path), ROOT)
    assert report["status"] == "FAIL"
    assert report["reason"] == "matrix_scene_hash_mismatch"
    assert report["detail"]["failures"][0]["scenario_id"]


def test_mesh_check_detects_a_moved_marking_layer(tmp_path):
    text = checker.WORLD.read_text(encoding="utf-8")
    moved = text.replace(" 0.045,", " 0.051,")
    assert moved != text
    target = tmp_path / "moved_markings.wbt"
    target.write_text(moved, encoding="utf-8")
    report = checker.check_mesh_layers(target)
    assert report["status"] == "FAIL"
    assert report["reason"] == "mesh_layer_mismatch"
    assert report["detail"]["layers"]["GRID_WHITE"]["ok"] is False


def test_full_report_fails_when_one_link_is_tampered(tmp_path, capsys):
    assert checker.main(["--world", str(tamper_world(tmp_path))]) == 1
    payload = json.loads(capsys.readouterr().out)
    assert payload["summary"]["verdict"] == "FAIL"
    # Only the links that read the tampered file may fail; a check that never
    # looks at it must still pass, so a real regression stays distinguishable.
    assert status_of(payload, "world_sha256_matches_policy") == "FAIL"
    assert status_of(payload, "policy_rebuild_is_byte_identical") == "FAIL"
    assert status_of(payload, "matrix_scene_hashes_match_files") == "PASS"


def test_report_contract_is_stable():
    report = checker.run_checks()
    assert set(report) == {"tool", "generated_utc", "inputs", "checks", "summary"}
    for item in report["checks"]:
        assert set(item) >= {"name", "status", "detail"}
        assert item["status"] in ("PASS", "FAIL")
    assert report["summary"]["checks"] == len(EXPECTED_CHECKS)

HASH_CHAINED_ASSETS = (
    "examples/webots_demo/worlds/group2_city_demo_baseline.wbt",
    "examples/webots_demo/worlds/group2_city_demo_baseline.lane_change_policy.json",
    "examples/webots_demo/worlds/group2_city_demo.wbt",
    "examples/webots_demo/waypoints/group2_city_demo_waypoints.json",
    "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json",
    # The vision-navigation meta records the derived world's digest and the
    # base world's digest, so both must check out with the bytes they describe.
    "examples/webots_demo/worlds/group2_road_only_test.wbt",
    "examples/webots_demo/worlds/group2_vision_navigation.wbt",
    "examples/webots_demo/worlds/group2_vision_navigation_b4.wbt",
    "examples/webots_demo/worlds/group2_vision_navigation_city_start.wbt",
    "examples/webots_demo/worlds/group2_vision_navigation_parking_blocked.wbt",
)


@pytest.mark.skipif(not (ROOT / ".git").exists(), reason="requires a Git checkout")
def test_hash_chained_city_assets_are_pinned_to_crlf():
    """Every asset whose digest is recorded must check out with CRLF.

    The chain world -> policy -> graph -> matrix compares SHA-256 digests taken
    from CRLF checkouts, so a platform that checks one of these files out with
    LF hashes different bytes and the chain reports a false mismatch. The pins
    live in .gitattributes; this test reads them back through git so that a
    removed pin fails here instead of on a Linux or macOS runner.
    """
    if shutil.which("git") is None:
        pytest.skip("git executable not found; cannot read .gitattributes attributes")
    for relative in HASH_CHAINED_ASSETS:
        completed = subprocess.run(
            ["git", "check-attr", "eol", "--", relative],
            cwd=ROOT, capture_output=True, text=True, check=False,
        )
        assert completed.returncode == 0, completed.stderr
        assert completed.stdout.strip() == f"{relative}: eol: crlf", completed.stdout
