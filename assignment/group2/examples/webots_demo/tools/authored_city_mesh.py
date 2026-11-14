"""Versioned manual geometry for the Group 2 hand-edited Webots city.

The city WBT, not the obsolete procedural generator, is the source of the
hand-edited eight mesh layers. This module uses an independent, versioned
asset manifest, NOT the world file being checked, to reconstruct those layers.
"""
from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path

MANIFEST = Path(__file__).resolve().parents[1] / "worlds" / "group2_city_authored_mesh.json"
OVERRIDDEN_LAYERS = (
    "GRID_ASPHALT", "GRID_WHITE", "GRID_CURB", "GRID_CONCRETE",
    "GRID_CURB_VERTICAL", "GRID_CONCRETE_VERTICAL",
    "GRID_CURB_BOTTOM", "GRID_CONCRETE_BOTTOM",
)


def shape_span(source: str, name: str) -> tuple[int, int]:
    pattern = re.compile(r"(?m)^DEF\s+" + re.escape(name) + r"\s+Shape\s*\{")
    matches = list(pattern.finditer(source))
    if len(matches) != 1:
        raise ValueError(f"Expected one {name} Shape; found {len(matches)}")
    start = matches[0].start()
    opening = source.find("{", matches[0].start(), matches[0].end())
    depth = 0
    for pos in range(opening, len(source)):
        if source[pos] == "{":
            depth += 1
        elif source[pos] == "}":
            depth -= 1
            if depth == 0:
                return start, pos + 1
    raise ValueError("Unbalanced geometry: " + name)


def read_authored_manifest() -> dict:
    obj = json.loads(MANIFEST.read_text(encoding="utf-8"))
    if obj.get("schema_version") != 1 or set(obj.get("shapes", {})) != set(OVERRIDDEN_LAYERS):
        raise ValueError("Unsupported/incomplete hand-authored city mesh manifest")
    for name in OVERRIDDEN_LAYERS:
        entry = obj["shapes"][name]
        source = entry["text"]
        if hashlib.sha256(source.encode("utf-8")).hexdigest() != entry["sha256"]:
            raise ValueError("Mesh fixture was modified: " + name)
        span = shape_span(source, name)
        if span != (0, len(source)):
            raise ValueError("Unexpected shape content: " + name)
    return obj


def apply_authored_city_mesh(generated_world_text: str) -> str:
    # No dynamic import from the world under verification. The authored fixture
    # is a separate pinned file and future world changes must match it.
    if not MANIFEST.is_file():
        return generated_world_text
    manifest = read_authored_manifest()
    for name in OVERRIDDEN_LAYERS:
        start, end = shape_span(generated_world_text, name)
        generated_world_text = (
            generated_world_text[:start] + manifest["shapes"][name]["text"]
            + generated_world_text[end:]
        )
    return generated_world_text
