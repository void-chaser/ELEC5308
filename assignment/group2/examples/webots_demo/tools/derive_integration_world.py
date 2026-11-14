"""Derive an Issue #49 item-5 test world from an accepted validation world.

Only scene arrangement changes: optional static obstacle nodes, an optional
Supervisor that releases one obstacle at a simulated time, and the ego's mode
argument. Road, markings, junctions, traffic signals and the ego pose stay the
production geometry. The tool refuses to write unless each change target occurs
exactly once, and records both file hashes plus the exact inserted text.

Both the replaced controller-argument line and every inserted line use the base
file's line ending.  The derived world therefore stays byte-reproducible on a
checkout whose line endings are pinned, instead of containing bare LF lines in
an otherwise CRLF file.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
EGO_HEADER = "DEF EGO_GROUP2_RED_CAR BmwX5 {"
DEFAULT_PROTO = "ToyotaPriusSimple"


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def line_ending_of(raw: bytes) -> str:
    """Return the base file's line ending for inserted scene text.

    The checked-in bases are CRLF.  Using the base bytes rather than the host
    platform makes the derived world reproducible on Linux and macOS, where
    writing "\n" would otherwise mix bare LF into a CRLF world.
    """
    return "\r\n" if b"\r\n" in raw else "\n"


def obstacle_block(*, name: str, x_m: float, y_m: float, yaw_rad: float,
                   proto: str = DEFAULT_PROTO, colour=(0.75, 0.15, 0.18)) -> str:
    red, green, blue = colour
    return (
        f"DEF {name} {proto} {{\n"
        f"  translation {x_m!r} {y_m!r} 0.4\n"
        f"  rotation 0 0 1 {yaw_rad!r}\n"
        f"  color {red!r} {green!r} {blue!r}\n"
        f'  name "{name.lower()}"\n'
        "}\n"
    )


def supervisor_block(*, release_def: str, release_at_s: float,
                     release_translation: tuple[float, float, float]) -> str:
    x, y, z = release_translation
    return (
        "DEF INTEGRATION_STIMULUS Robot {\n"
        "  translation 0 0 0\n"
        '  name "integration_stimulus"\n'
        '  controller "integration_stimulus"\n'
        "  controllerArgs [\n"
        f'    "release_def={release_def}"\n'
        f'    "release_at_s={release_at_s!r}"\n'
        f'    "release_translation={x!r} {y!r} {z!r}"\n'
        "  ]\n"
        "  supervisor TRUE\n"
        "  children [\n"
        "  ]\n"
        "}\n"
    )


def derive(base_path: Path, *, controller_argument: str,
           obstacles: list[dict], supervisor: dict | None,
           extra_signal_heads: list[dict] | None = None) -> tuple[str, dict]:
    raw = base_path.read_bytes()
    newline = line_ending_of(raw)
    text = raw.decode("utf-8")
    lines = text.splitlines(keepends=True)
    starts = [index for index, line in enumerate(lines) if line.rstrip("\r\n") == EGO_HEADER]
    if len(starts) != 1:
        raise ValueError(f"expected exactly one ego block in {base_path}, found {len(starts)}")
    insert_at = starts[0]
    blocks = []
    for obstacle in obstacles:
        blocks.append(obstacle_block(**obstacle))
    if supervisor is not None:
        blocks.append(supervisor_block(**supervisor))
    # The block builders deliberately use "\n"; translate every inserted line
    # to the base file's terminator instead of letting the host platform leak
    # into the derived bytes.
    inserted = "".join(blocks).replace("\n", newline)
    derived = "".join(lines[:insert_at]) + inserted + "".join(lines[insert_at:])
    count = derived.count(f'  "{controller_argument}"')
    if count != 1:
        # The base world carries exactly one mode argument; replace it with the
        # requested argument only when the requested string is not already there.
        # Keep the base file's line ending.  A previous pattern consumed the
        # carriage return and wrote a single bare LF, so the derived bytes (and
        # their recorded SHA-256) depended on where the tool ran.
        import re
        pattern = re.compile(
            r'^([ \t]*)"(road_only_test|junction_test)"([ \t]*)(\r?\n)',
            re.MULTILINE)
        matches = pattern.findall(derived)
        if len(matches) != 1:
            raise ValueError(
                f'expected one mode argument line, found {len(matches)}')
        derived = pattern.sub(
            lambda match: (f'{match.group(1)}"{controller_argument}"'
                           f'{match.group(3)}{match.group(4)}'),
            derived, count=1)
    inserted_heads = []
    for record in extra_signal_heads or ():
        from signal_head_overlay import SecondaryHead, insert_secondary_head

        head = SecondaryHead.from_config(str(record.get("logical_signal") or ""), record)
        derived, head_record = insert_secondary_head(derived, head)
        inserted_heads.append(head_record)
    meta = {
        "schema": "integration_world/v1",
        "base_world": str(base_path.relative_to(ROOT)).replace("\\", "/"),
        "base_world_sha256": sha256(raw),
        "derived_world_sha256": sha256(derived.encode("utf-8")),
        "inserted_at_line": insert_at + 1,
        "inserted_text": inserted,
        "controller_argument": controller_argument,
        "obstacles": obstacles,
        "supervisor": supervisor,
        # Declarations, not the insert records: the meta checker re-runs this
        # generator with exactly this list.
        "extra_signal_heads": [dict(record) for record in (extra_signal_heads or ())],
        "inserted_signal_heads": inserted_heads,
        "unchanged": "every other byte of the base world is preserved",
    }
    return derived, meta


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--meta", required=True, type=Path)
    parser.add_argument("--controller-argument", default="road_only_test")
    parser.add_argument("--obstacle", action="append", default=[],
                        help="name:x:y:yaw[:proto]")
    parser.add_argument("--release-at", type=float, default=None)
    parser.add_argument("--release-def", default=None)
    parser.add_argument("--release-translation", default=None,
                        help="x,y,z the released node is moved to")
    args = parser.parse_args(argv)
    args.base = args.base.resolve()
    args.out = args.out.resolve()
    args.meta = args.meta.resolve()
    obstacles = []
    for item in args.obstacle:
        parts = item.split(":")
        if len(parts) < 4:
            raise ValueError(f"obstacle must be name:x:y:yaw[:proto], got {item!r}")
        obstacles.append({
            "name": parts[0],
            "x_m": float(parts[1]),
            "y_m": float(parts[2]),
            "yaw_rad": float(parts[3]),
            "proto": parts[4] if len(parts) > 4 else DEFAULT_PROTO,
        })
    supervisor = None
    if args.release_at is not None:
        if not args.release_def or not args.release_translation:
            raise ValueError("--release-at needs --release-def and --release-translation")
        x, y, z = (float(value) for value in args.release_translation.split(","))
        supervisor = {
            "release_def": args.release_def,
            "release_at_s": float(args.release_at),
            "release_translation": (x, y, z),
        }
    derived, meta = derive(args.base, controller_argument=args.controller_argument,
                           obstacles=obstacles, supervisor=supervisor)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(derived.encode("utf-8"))
    meta["derived_world"] = str(args.out.relative_to(ROOT)).replace("\\", "/")
    args.meta.parent.mkdir(parents=True, exist_ok=True)
    args.meta.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(meta, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
