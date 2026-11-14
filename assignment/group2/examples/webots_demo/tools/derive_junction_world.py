"""Derive a junction test world from the committed road-only test world.

Only the ego pose and the controller argument change. The base world is the derived road-only
world (truth supervisor removed, ego on G_V_C_1_2 at y=-300), so the road, markings, junctions
and parked vehicles stay the production geometry. The tool refuses to write unless every
change target occurs exactly once, and records both file hashes and each changed line.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
BASE = ROOT / "examples/webots_demo/worlds/group2_road_only_test.wbt"
WORLDS = ROOT / "examples/webots_demo/worlds"
EGO_HEADER = "DEF EGO_GROUP2_RED_CAR BmwX5 {"
TRANSLATION_RE = re.compile(
    r"^(\s*)translation\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)(\s*)$")
ROTATION_RE = re.compile(
    r"^(\s*)rotation\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)\s+"
    r"(-?[0-9.eE+]+)(\s*)$")


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _line_body(line: str) -> tuple[str, str]:
    if line.endswith("\r\n"):
        return line[:-2], "\r\n"
    if line.endswith("\n"):
        return line[:-1], "\n"
    return line, ""


def derive(base_path: Path, *, x_m: float, y_m: float, yaw_rad: float,
           controller_argument: str) -> tuple[str, dict]:
    raw = base_path.read_bytes()
    text = raw.decode("utf-8")
    lines = text.splitlines(keepends=True)
    starts = [index for index, line in enumerate(lines) if line.rstrip("\r\n") == EGO_HEADER]
    if len(starts) != 1:
        raise ValueError(f"expected exactly one ego block, found {len(starts)}")
    start = starts[0]
    translation_index = rotation_index = None
    for index in range(start + 1, min(start + 40, len(lines))):
        body, _ = _line_body(lines[index])
        if translation_index is None and TRANSLATION_RE.match(body):
            translation_index = index
        elif rotation_index is None and ROTATION_RE.match(body):
            rotation_index = index
    if translation_index is None or rotation_index is None:
        raise ValueError("ego translation or rotation line not found")
    translation_body, translation_ending = _line_body(lines[translation_index])
    rotation_body, rotation_ending = _line_body(lines[rotation_index])
    translation_match = TRANSLATION_RE.match(translation_body)
    rotation_match = ROTATION_RE.match(rotation_body)
    assert translation_match is not None and rotation_match is not None
    indent = translation_match.group(1)
    z = float(translation_match.group(4))
    if abs(float(rotation_match.group(2))) > 1e-9 or abs(float(rotation_match.group(3))) > 1e-9:
        raise ValueError("ego rotation axis is not Z")
    old_translation = lines[translation_index]
    old_rotation = lines[rotation_index]
    lines[translation_index] = f"{indent}translation {x_m!r} {y_m!r} {z!r}" + translation_ending
    lines[rotation_index] = (
        f"{rotation_match.group(1)}rotation 0 0 1 {yaw_rad!r}" + rotation_ending)
    derived = "".join(lines)
    # The base may already start the requested mode (a world derived from the normal
    # entry keeps "vision_navigation"); then only the pose changes.
    if derived.count(f'  "{controller_argument}"') != 1:
        count = derived.count('  "road_only_test"')
        if count != 1:
            raise ValueError(
                f'expected one "road_only_test" controller argument, found {count}')
        derived = derived.replace('  "road_only_test"', f'  "{controller_argument}"', 1)
    meta = {
        "schema": "junction_world/v1",
        "base_world": str(base_path.relative_to(ROOT)).replace("\\", "/"),
        "base_world_sha256": sha256(raw),
        "derived_world_sha256": sha256(derived.encode("utf-8")),
        "ego_translation_line": translation_index + 1,
        "ego_rotation_line": rotation_index + 1,
        "ego_translation_from": old_translation.rstrip("\r\n"),
        "ego_translation_to": lines[translation_index].rstrip("\r\n"),
        "ego_rotation_from": old_rotation.rstrip("\r\n"),
        "ego_rotation_to": lines[rotation_index].rstrip("\r\n"),
        "controller_argument": controller_argument,
        "unchanged": "every other byte of the base world is preserved",
    }
    return derived, meta


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, default=BASE)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--meta", required=True, type=Path)
    parser.add_argument("--x", required=True, type=float)
    parser.add_argument("--y", type=float, default=-300.0)
    parser.add_argument("--yaw", type=float, default=math.pi / 2.0)
    parser.add_argument("--controller-argument", default="junction_test")
    args = parser.parse_args(argv)
    args.base = args.base.resolve()
    args.out = args.out.resolve()
    args.meta = args.meta.resolve()
    derived, meta = derive(args.base, x_m=args.x, y_m=args.y, yaw_rad=args.yaw,
                           controller_argument=args.controller_argument)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(derived.encode("utf-8"))
    meta["derived_world"] = str(args.out.relative_to(ROOT)).replace("\\", "/")
    args.meta.parent.mkdir(parents=True, exist_ok=True)
    args.meta.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(meta, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
