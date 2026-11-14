"""Check every current world meta against the bytes it describes.

The repository has more than the six Issue #49 item-5 worlds.  This tool
enumerates examples/webots_demo/worlds/*.meta.json instead of a hand-picked
list, classifies each record by its declared schema, and fails on an unknown
schema, a missing file, a missing required field or a digest/contract mismatch.
A record whose schema intentionally stores only a short digest prefix is
reported as such; it is not silently treated as a full byte check.
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
WORLDS = ROOT / "examples/webots_demo/worlds"
if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

KNOWN_SCHEMAS = {
    "integration_world/v1": "derived_scene",
    "junction_world/v1": "derived_scene",
    "derived_world/v1": "derived_scene",
    "road_only_test_world/v1": "prefix_digest_record",
}


class MetaCheckError(Exception):
    """A concrete, reportable contract violation."""


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise MetaCheckError(message)


def _read(path: Path) -> bytes:
    _require(path.is_file(), f"missing file: {path.relative_to(ROOT)}")
    return path.read_bytes()


def _lf_lines(raw: bytes) -> list[bytes]:
    """Split CRLF bytes into lines that retain their CRLF terminator."""
    parts = raw.split(b"\r\n")
    return [part + b"\r\n" for part in parts[:-1]] + [parts[-1]]


def _check_line_endings(raw: bytes, meta: dict) -> None:
    _require(b"\r\n" in raw, "current world is not CRLF")
    _require(
        b"\n" not in raw.replace(b"\r\n", b""),
        "current world contains a bare LF",
    )
    if "line_endings" in meta:
        _require(meta["line_endings"] == "crlf", "meta does not declare crlf")


def _check_text_digest(raw: bytes, meta: dict) -> None:
    if "derived_world_text_sha256" not in meta:
        return
    normalised = raw.replace(b"\r\n", b"\n")
    _require(
        sha256(normalised) == meta["derived_world_text_sha256"],
        "derived_world_text_sha256 mismatch",
    )


def _check_previous_digest(raw: bytes, meta: dict) -> None:
    previous = meta.get("previous_derived_world_sha256")
    if previous is None:
        return
    bare_lines = meta.get("previous_bare_lf_lines")
    if bare_lines:
        lines = _lf_lines(raw)
        for number in bare_lines:
            _require(1 <= number <= len(lines), f"previous line {number} out of range")
            line = lines[number - 1]
            _require(line.endswith(b"\r\n"), f"line {number} is not CRLF")
            lines[number - 1] = line[:-2] + b"\n"
        legacy = b"".join(lines)
        _require(
            sha256(legacy) == previous,
            "previous_derived_world_sha256 is not reconstructed by the listed lines",
        )
        _require(
            legacy.replace(b"\r\n", b"\n") == raw.replace(b"\r\n", b"\n"),
            "previous and current text differ beyond line endings",
        )
        return
    # The vision world records one bare LF on its controller-argument line.
    if meta.get("previous_line_endings", "").startswith("crlf except one bare lf"):
        lines = _lf_lines(raw)
        matches = [
            index
            for index, line in enumerate(lines)
            if f'"{meta["controller_argument"]}"'.encode() in line
        ]
        _require(len(matches) == 1, "cannot identify the controller-argument line")
        line = lines[matches[0]]
        lines[matches[0]] = line[:-2] + b"\n"
        legacy = b"".join(lines)
        _require(
            sha256(legacy) == previous,
            "previous_derived_world_sha256 is not the one-line reconstruction",
        )
        return
    _require(False, "previous digest has no reconstruction rule")


def _check_integration_world(meta: dict, world: Path, raw: bytes) -> dict:
    # Re-run the same generator and compare the produced bytes.  This proves
    # the parent relationship and the inserted text, not just the digest.
    from derive_integration_world import derive

    generated, generated_meta = derive(
        ROOT / meta["base_world"],
        controller_argument=meta["controller_argument"],
        obstacles=meta.get("obstacles", []),
        supervisor=meta.get("supervisor"),
        extra_signal_heads=meta.get("extra_signal_heads") or [],
    )
    _require(generated.encode("utf-8") == raw, "world is not the generator output")
    _require(
        generated_meta["derived_world_sha256"] == meta["derived_world_sha256"],
        "generator digest differs from the meta",
    )
    _require(
        generated_meta["base_world_sha256"] == meta["base_world_sha256"],
        "base digest differs from the meta",
    )
    return {"generator": "reproduced", "inserted_text": "reproduced"}


def _check_junction_world(meta: dict, world: Path, raw: bytes) -> dict:
    base = _read(ROOT / meta["base_world"])
    lines = base.decode("utf-8").splitlines(keepends=True)
    _require(
        1 <= int(meta["ego_translation_line"]) <= len(lines),
        "ego_translation_line out of range",
    )
    _require(
        1 <= int(meta["ego_rotation_line"]) <= len(lines),
        "ego_rotation_line out of range",
    )
    newline = "\r\n" if b"\r\n" in base else "\n"
    lines[int(meta["ego_translation_line"]) - 1] = meta["ego_translation_to"] + newline
    lines[int(meta["ego_rotation_line"]) - 1] = meta["ego_rotation_to"] + newline
    text = "".join(lines)
    import re

    pattern = re.compile(
        r'^([ \t]*)"(road_only_test|junction_test)"([ \t]*)(\r?\n)',
        re.MULTILINE,
    )
    if text.count(f'"{meta["controller_argument"]}"') == 1 and not pattern.search(text):
        # The base already carries the requested mode (a pose variant of the normal
        # entry world); only the declared ego lines change.
        pass
    else:
        matches = pattern.findall(text)
        _require(len(matches) == 1, "base does not carry exactly one mode argument")
        text = pattern.sub(
            lambda match: (
                f'{match.group(1)}"{meta["controller_argument"]}"'
                f"{match.group(3)}{match.group(4)}"
            ),
            text,
            count=1,
        )
    _require(
        text.encode("utf-8") == raw,
        "world is not the base plus the declared ego/mode lines",
    )
    return {"parent_child": "declared lines only"}


def _check_derived_world(meta: dict, world: Path, raw: bytes) -> dict:
    # The schema-specific tests already cover the exact parent diff.  Here we
    # prove the byte/text/previous contract that the meta records.
    return {"parent_child": "covered by the schema-specific derived-world tests"}


def _check_meta(path: Path) -> dict:
    try:
        meta = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as error:
        raise MetaCheckError(f"unreadable meta: {error}") from error
    schema = meta.get("schema")
    _require(schema in KNOWN_SCHEMAS, f"unknown schema: {schema!r}")
    kind = KNOWN_SCHEMAS[schema]
    for field in ("derived_world",):
        _require(field in meta, f"missing required field: {field}")
    if schema in ("integration_world/v1", "junction_world/v1", "derived_world/v1"):
        for field in ("base_world", "base_world_sha256", "derived_world_sha256"):
            _require(field in meta, f"missing required field: {field}")
    if schema == "road_only_test_world/v1":
        for field in ("source_world", "source_world_sha256"):
            _require(field in meta, f"missing required field: {field}")
    world = ROOT / meta["derived_world"]
    raw = _read(world)
    actual = sha256(raw)
    if schema == "road_only_test_world/v1":
        prefix = meta["derived_world_sha256"]
        _require(len(prefix) == 16, "prefix digest is not 16 hex characters")
        _require(actual.startswith(prefix), "derived world does not match its prefix")
        source = _read(ROOT / meta["source_world"])
        _require(
            sha256(source).startswith(meta["source_world_sha256"]),
            "source world does not match its prefix",
        )
        _check_line_endings(raw, meta)
        return {
            "schema": schema,
            "classification": "prefix_digest_record",
            "note": (
                "records 16-hex prefixes by design; full-byte equality is not "
                "claimed for this schema"
            ),
            "detail": {"derived_prefix": prefix, "source_prefix": meta["source_world_sha256"]},
        }

    _require(actual == meta["derived_world_sha256"], "derived_world_sha256 mismatch")
    base = _read(ROOT / meta["base_world"])
    _require(
        sha256(base) == meta["base_world_sha256"], "base_world_sha256 mismatch"
    )
    _check_line_endings(raw, meta)
    _check_text_digest(raw, meta)
    _check_previous_digest(raw, meta)
    if schema == "integration_world/v1":
        detail = _check_integration_world(meta, world, raw)
    elif schema == "junction_world/v1":
        detail = _check_junction_world(meta, world, raw)
    else:
        detail = _check_derived_world(meta, world, raw)
    return {
        "schema": schema,
        "classification": kind,
        "note": "full byte, base, line-ending and text contract checked",
        "detail": detail,
    }


def run_checks(worlds: Path = WORLDS) -> dict:
    records = []
    for path in sorted(worlds.glob("*.meta.json")):
        record = {"meta": path.name}
        try:
            record.update(_check_meta(path))
            record["status"] = "PASS"
        except MetaCheckError as error:
            record["status"] = "FAIL"
            record["reason"] = str(error)
        records.append(record)
    failed = [record for record in records if record["status"] == "FAIL"]
    return {
        "tool": "check_world_metas",
        "worlds_dir": str(worlds.relative_to(ROOT)),
        "records": records,
        "summary": {
            "records": len(records),
            "passed": len(records) - len(failed),
            "failed": len(failed),
            "verdict": "PASS" if not failed and records else "FAIL",
        },
    }


def main() -> int:
    report = run_checks()
    print(json.dumps(report, indent=2))
    return 0 if report["summary"]["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
