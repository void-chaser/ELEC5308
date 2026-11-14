"""Every current world meta must describe bytes that a checkout reproduces."""
from __future__ import annotations

import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[3]
TOOLS = WEBOTS / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import check_world_metas as checker

ITEM5_WORLDS = (
    "group2_item5_combined_single.wbt",
    "group2_item5_combined_two_junction.wbt",
    "group2_item5_obstacle_adjacent.wbt",
    "group2_item5_obstacle_connector.wbt",
    "group2_item5_obstacle_path.wbt",
    "group2_item5_obstacle_release.wbt",
)


def _meta(name: str) -> dict:
    return json.loads(
        (WEBOTS / "worlds" / f"{name}.meta.json").read_text(encoding="utf-8")
    )


def test_every_current_world_meta_passes_the_unified_check():
    report = checker.run_checks()
    assert report["summary"]["verdict"] == "PASS"
    # 12 accepted worlds plus the normal demo world that carries the B4 F1 head.
    assert report["summary"]["records"] == 13
    assert report["summary"]["failed"] == 0
    # The one legacy schema is reported, not silently skipped.
    by_schema = {record["schema"] for record in report["records"]}
    assert "road_only_test_world/v1" in by_schema
    prefix = next(
        record for record in report["records"]
        if record["schema"] == "road_only_test_world/v1"
    )
    assert prefix["classification"] == "prefix_digest_record"
    assert "prefixes by design" in prefix["note"]


def test_the_checker_fails_on_an_unknown_schema(tmp_path):
    meta = tmp_path / "unknown.meta.json"
    meta.write_text(json.dumps({"schema": "future/v9"}), encoding="utf-8")
    with pytest.raises(checker.MetaCheckError, match="unknown schema"):
        checker._check_meta(meta)


def test_the_checker_fails_on_a_tampered_world(tmp_path, monkeypatch):
    import derive_integration_world as deriver

    mirror = tmp_path / "examples" / "webots_demo"
    shutil.copytree(WEBOTS / "worlds", mirror / "worlds")
    monkeypatch.setattr(checker, "ROOT", tmp_path)
    monkeypatch.setattr(deriver, "ROOT", tmp_path)
    world = mirror / "worlds" / "group2_item5_obstacle_path.wbt"
    world.write_bytes(world.read_bytes() + b" ")
    report = checker.run_checks(mirror / "worlds")
    assert report["summary"]["verdict"] == "FAIL"
    failed = [record for record in report["records"] if record["status"] == "FAIL"]
    assert failed
    assert failed[0]["reason"] == "derived_world_sha256 mismatch"


def test_the_checker_fails_on_a_missing_world(tmp_path, monkeypatch):
    import derive_integration_world as deriver

    mirror = tmp_path / "examples" / "webots_demo"
    shutil.copytree(WEBOTS / "worlds", mirror / "worlds")
    monkeypatch.setattr(checker, "ROOT", tmp_path)
    monkeypatch.setattr(deriver, "ROOT", tmp_path)
    (mirror / "worlds" / "group2_item5_obstacle_path.wbt").unlink()
    report = checker.run_checks(mirror / "worlds")
    assert report["summary"]["verdict"] == "FAIL"
    assert any("missing file" in record.get("reason", "")
               for record in report["records"])


@pytest.mark.skipif(shutil.which("git") is None, reason="git executable not found")
@pytest.mark.skipif(not (ROOT / ".git").exists(), reason="requires a Git checkout")
def test_the_six_item5_worlds_are_pinned_to_crlf():
    for name in ITEM5_WORLDS:
        relative = f"examples/webots_demo/worlds/{name}"
        completed = subprocess.run(
            ["git", "check-attr", "eol", "--", relative],
            cwd=ROOT, capture_output=True, text=True, check=False,
        )
        assert completed.returncode == 0, completed.stderr
        assert completed.stdout.strip() == f"{relative}: eol: crlf", completed.stdout


def test_the_historical_item5_manifest_is_preserved_not_rewritten():
    historical = json.loads(
        (WEBOTS / "worlds" / "item5_worlds_manifest.json").read_text(encoding="utf-8")
    )
    for name in ITEM5_WORLDS:
        key = name.removesuffix(".wbt")
        meta = _meta(key)
        assert historical[key]["derived_world_sha256"] == (
            meta["previous_derived_world_sha256"])
        assert meta["derived_world_sha256"] != meta["previous_derived_world_sha256"]


def test_the_current_item5_manifest_matches_the_current_metas():
    current = json.loads(
        (WEBOTS / "worlds" / "item5_worlds_manifest_v2.json").read_text(
            encoding="utf-8")
    )
    for name in ITEM5_WORLDS:
        key = name.removesuffix(".wbt")
        meta = _meta(key)
        assert current[key]["derived_world_sha256"] == meta["derived_world_sha256"]
        assert current[key]["derived_world_text_sha256"] == (
            meta["derived_world_text_sha256"])
        assert current[key]["previous_derived_world_sha256"] == (
            meta["previous_derived_world_sha256"])
        assert current[key]["line_endings"] == "crlf"


def test_the_item5_worlds_are_textually_identical_to_the_old_bytes():
    """The old digest is the current text with only the listed lines as LF."""
    for name in ITEM5_WORLDS:
        key = name.removesuffix(".wbt")
        world = WEBOTS / "worlds" / name
        meta = _meta(key)
        raw = world.read_bytes()
        parts = raw.split(b"\r\n")
        lines = [part + b"\r\n" for part in parts[:-1]] + [parts[-1]]
        for number in meta["previous_bare_lf_lines"]:
            lines[number - 1] = lines[number - 1][:-2] + b"\n"
        legacy = b"".join(lines)
        import hashlib

        assert hashlib.sha256(legacy).hexdigest() == (
            meta["previous_derived_world_sha256"])
        assert legacy.replace(b"\r\n", b"\n") == raw.replace(b"\r\n", b"\n")
