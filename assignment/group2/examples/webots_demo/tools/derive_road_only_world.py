"""Derive a road-only test world with the ego at a declared lateral offset.

The acceptance run for a small offset must change the vehicle's real initial pose, not shift
the model centreline afterwards. This tool copies the committed test world and changes only
the ego translation line, so the real camera sees the offset scene from the first frame.

Sign convention (checked against the world rotation):

* the test lane runs in +y and the ego yaw is +90 degrees (quaternion 0 0 1 1.5707963...);
* the vehicle local +y (left) therefore maps to world -x;
* an offset of +0.5 m means 0.5 m to the vehicle's LEFT, so world x = lane centre - 0.5.

The tool refuses to write if the ego block, the translation line or the yaw cannot be found
exactly once. It records both file hashes and the one changed line in a sidecar meta file.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
from pathlib import Path

EGO_HEADER = "DEF EGO_GROUP2_RED_CAR BmwX5 {"
TRANSLATION_RE = re.compile(r"^(\s*)translation\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)(\s*)$")
ROTATION_RE = re.compile(r"^(\s*)rotation\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)(\s*)$")


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _split_line_ending(line: str) -> tuple[str, str]:
    if line.endswith("\r\n"):
        return line[:-2], "\r\n"
    if line.endswith("\n"):
        return line[:-1], "\n"
    return line, ""


def derive_world(base_path: Path, *, offset_m: float, lane_centre_x_m: float = -1.75) -> tuple[str, dict]:
    """Return (derived text, meta dictionary) for one offset; no file is written."""
    if not math.isfinite(offset_m):
        raise ValueError("offset_m must be finite")
    raw = base_path.read_bytes()
    text = raw.decode("utf-8")
    lines = text.splitlines(keepends=True)

    ego_starts = [index for index, line in enumerate(lines)
                  if line.rstrip("\r\n") == EGO_HEADER]
    if len(ego_starts) != 1:
        raise ValueError(f"expected exactly one ego block, found {len(ego_starts)}")
    ego_start = ego_starts[0]

    translation_index = None
    rotation_index = None
    for index in range(ego_start + 1, min(ego_start + 40, len(lines))):
        body, ending = _split_line_ending(lines[index])
        if translation_index is None and TRANSLATION_RE.match(body):
            translation_index = index
            translation_ending = ending
        elif rotation_index is None and ROTATION_RE.match(body):
            rotation_index = index
    if translation_index is None or rotation_index is None:
        raise ValueError("ego translation or rotation line not found inside the ego block")

    translation_body, _ = _split_line_ending(lines[translation_index])
    rotation_body, _ = _split_line_ending(lines[rotation_index])
    translation_match = TRANSLATION_RE.match(translation_body)
    rotation_match = ROTATION_RE.match(rotation_body)
    assert translation_match is not None and rotation_match is not None
    indent, base_x, base_y, base_z = translation_match.group(1), *map(float, translation_match.group(2, 3, 4))
    # Webots writes rotation as an axis followed by an angle, not as a quaternion.
    axis_x, axis_y, axis_z, angle = map(float, rotation_match.group(2, 3, 4, 5))
    if abs(axis_x) > 1e-9 or abs(axis_y) > 1e-9 or abs(abs(axis_z) - 1.0) > 1e-9:
        raise ValueError("ego rotation axis is not +/-Z; yaw is not a pure lane heading")
    yaw_deg = math.degrees(angle if axis_z > 0.0 else -angle)
    if abs(abs(yaw_deg) - 90.0) > 1e-6:
        raise ValueError(f"ego yaw is {yaw_deg:.6f} deg, expected +/-90 deg for the test lane")

    new_x = lane_centre_x_m - offset_m
    new_translation_body = f"{indent}translation {new_x!r} {base_y!r} {base_z!r}"
    lines[translation_index] = new_translation_body + translation_ending
    derived_text = "".join(lines)
    derived_raw = derived_text.encode("utf-8")

    meta = {
        "schema": "road_only_offset_world/v1",
        "base_world": str(base_path),
        "base_world_sha256": sha256_bytes(raw),
        "derived_world_sha256": sha256_bytes(derived_raw),
        "ego_block_line": ego_start + 1,
        "ego_translation_line": translation_index + 1,
        "ego_translation_from": [base_x, base_y, base_z],
        "ego_translation_to": [new_x, base_y, base_z],
        "ego_yaw_deg": yaw_deg,
        "ego_rotation_axis_angle": [axis_x, axis_y, axis_z, angle],
        "lane_centre_x_m": lane_centre_x_m,
        "offset_m": offset_m,
        "offset_sign": "positive = vehicle left",
        "direction_mapping": (
            "lane heading +90 deg: vehicle local +y (left) maps to world -x, "
            "so world_x = lane_centre_x - offset_m"
        ),
        "unchanged": "every other byte of the base world is preserved",
    }
    return derived_text, meta


def write_derived_world(base_path: Path, out_path: Path, meta_path: Path, *,
                        offset_m: float, lane_centre_x_m: float = -1.75) -> dict:
    derived_text, meta = derive_world(base_path, offset_m=offset_m,
                                      lane_centre_x_m=lane_centre_x_m)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(derived_text.encode("utf-8"))
    meta["derived_world"] = str(out_path)
    meta_path.parent.mkdir(parents=True, exist_ok=True)
    meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    return meta


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--meta", required=True, type=Path)
    parser.add_argument("--offset-m", required=True, type=float,
                        help="positive = vehicle left")
    parser.add_argument("--lane-centre-x", type=float, default=-1.75)
    args = parser.parse_args(argv)
    meta = write_derived_world(args.base, args.out, args.meta,
                               offset_m=args.offset_m,
                               lane_centre_x_m=args.lane_centre_x)
    print(json.dumps(meta, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
