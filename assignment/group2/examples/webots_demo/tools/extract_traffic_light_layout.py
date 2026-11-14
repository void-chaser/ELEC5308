"""Extract and verify the physical traffic-signal head inventory.

The preserved authored world 'worlds/group2_city_demo_baseline.wbt' is the
authoritative geometry for every physical signal head, including the extra heads
that share one inbound approach. The map layout used by the matcher and by the city signal
controller stores one *logical* signal per approach and, for approaches with
more than one physical head, an explicit heads list.

This tool derives that list from the checked-in world and either reports a
mismatch (default) or rewrites the layout (--write). It never edits a
world and it never invents a signal: every world head must belong to a signal
already described by the layout, and every layout signal must own at least one
world head.

Usage (from the repository root):

    python examples/webots_demo/tools/extract_traffic_light_layout.py
    python examples/webots_demo/tools/extract_traffic_light_layout.py --write

The default check compares both the production world and the 25 ms variant.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

DEMO = Path(__file__).resolve().parents[1]
DEFAULT_WORLDS = (
    # The production layout is derived from the preserved authored grid world.
    DEMO / "worlds" / "group2_city_demo_baseline.wbt",
    DEMO / "worlds" / "group2_city_demo_25ms.wbt",
)
DEFAULT_LAYOUT = (
    DEMO / "controllers" / "city_traffic_lights" / "traffic_light_positions.json"
)

ROBOT_HEADER = "DEF GRID_TRAFFIC_SIGNALS Robot {"
HEAD_HEADER = re.compile(
    r"(?m)^[ \t]*DEF GRID_SIGNAL_(?P<def>[A-Za-z0-9_]+) Solid \{"
)
NODE_END = re.compile(r"(?m)^[ \t]{4}\}[ \t]*$")
TRANSLATION = re.compile(
    r"(?m)^[ \t]*translation[ \t]+"
    r"(?P<x>[-+0-9.eE]+)[ \t]+(?P<y>[-+0-9.eE]+)[ \t]+(?P<z>[-+0-9.eE]+)[ \t]*$"
)
ROTATION = re.compile(
    r"(?m)^[ \t]*rotation[ \t]+0[ \t]+0[ \t]+1[ \t]+(?P<a>[-+0-9.eE]+)[ \t]*$"
)
NODE_NAME = re.compile(r'(?m)^[ \t]*name[ \t]+"traffic_light_(?P<name>[^"]+)"[ \t]*$')
LED_NAME = re.compile(r'(?m)^[ \t]*name[ \t]+"(?P<name>TL_[^"]+_(?:red|yellow|green))"[ \t]*$')


def _brace_block(source: str, start: int) -> str:
    """Return the balanced brace block beginning at source[start]."""
    opened = source.find("{", start)
    if opened < 0:
        raise ValueError("signal robot has no opening brace")
    depth = 0
    quote = False
    escaped = False
    for index in range(opened, len(source)):
        char = source[index]
        if quote:
            if escaped:
                escaped = False
            elif char == "\\":
                escaped = True
            elif char == '"':
                quote = False
        elif char == '"':
            quote = True
        elif char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return source[opened + 1:index]
    raise ValueError("unbalanced GRID_TRAFFIC_SIGNALS block")


def _split_heads(robot_body: str) -> list[str]:
    """Split the Robot body into top-level GRID_SIGNAL child nodes."""
    blocks: list[str] = []
    for match in HEAD_HEADER.finditer(robot_body):
        end = NODE_END.search(robot_body, match.end())
        if end is None:
            raise ValueError(f"unterminated signal node {match.group('def')}")
        blocks.append(robot_body[match.start():end.end()])
    return blocks


def _parse_head(block: str) -> dict:
    name_match = NODE_NAME.search(block)
    if not name_match:
        raise ValueError("signal node has no traffic_light name")
    node_name = name_match.group("name")
    # The DEF is the logical base identity. A copied Webots node keeps the
    # same DEF and gains a "(n)" suffix on its node name.
    def_match = HEAD_HEADER.search(block)
    base = def_match.group("def") if def_match else node_name.split("(", 1)[0]
    if node_name.split("(", 1)[0] != base:
        raise ValueError(
            f"{node_name}: node name base {node_name.split('(', 1)[0]!r} "
            f"does not match DEF base {base!r}"
        )
    translation = TRANSLATION.search(block)
    if not translation:
        raise ValueError(f"{node_name}: missing translation")
    rotation = ROTATION.search(block)
    leds = tuple(sorted({m.group("name") for m in LED_NAME.finditer(block)}))
    expected = {f"{base}_{colour}" for colour in ("red", "yellow", "green")}
    if set(leds) != expected:
        raise ValueError(f"{node_name}: LED names {leds!r} != {sorted(expected)!r}")
    return {
        "head_id": node_name,
        "base": base,
        "node_name": f"traffic_light_{node_name}",
        "position": [
            float(translation.group("x")),
            float(translation.group("y")),
            float(translation.group("z")),
        ],
        "facing_rad": float(rotation.group("a")) if rotation else 0.0,
        "leds": list(leds),
    }


def parse_world_heads(world_path: Path) -> list[dict]:
    """Return every physical signal head in one Webots world."""
    source = world_path.read_text(encoding="utf-8")
    start = source.find(ROBOT_HEADER)
    if start < 0:
        raise ValueError(f"{world_path}: missing {ROBOT_HEADER!r}")
    robot_body = _brace_block(source, start)
    heads = [_parse_head(block) for block in _split_heads(robot_body)]
    if not heads:
        raise ValueError(f"{world_path}: no GRID_SIGNAL heads")
    ids = [head["head_id"] for head in heads]
    if len(ids) != len(set(ids)):
        raise ValueError(f"{world_path}: duplicate physical head IDs")
    return heads


def _head_sort_key(head: dict) -> tuple:
    suffix = head["head_id"][len(head["base"]):]
    if not suffix:
        return (0, 0, head["head_id"])
    match = re.fullmatch(r"\((\d+)\)", suffix)
    return (1, int(match.group(1)) if match else 10**6, head["head_id"])


def build_layout(base_layout: dict, heads: list[dict]) -> dict:
    """Return a copy of base_layout with world-derived head geometry."""
    layout = json.loads(json.dumps(base_layout))
    by_base: dict[str, list[dict]] = {}
    for head in heads:
        by_base.setdefault(head["base"], []).append(head)
    for group in by_base.values():
        group.sort(key=_head_sort_key)

    seen_bases: set[str] = set()
    for junction in layout["junctions"]:
        for signal in junction["signals"]:
            base = signal["name_prefix"]
            if base in seen_bases:
                raise ValueError(f"duplicate layout signal {base}")
            seen_bases.add(base)
            group = by_base.get(base)
            if not group:
                raise ValueError(f"{base}: layout signal has no world head")
            primary = group[0]
            signal["position"] = list(primary["position"])
            signal["facing_rad"] = primary["facing_rad"]
            signal["heads"] = [
                {
                    "head_id": head["head_id"],
                    "node_name": head["node_name"],
                    "position": list(head["position"]),
                    "facing_rad": head["facing_rad"],
                    "role": "primary" if index == 0 else "secondary",
                }
                for index, head in enumerate(group)
            ]
    unknown = sorted(set(by_base) - seen_bases)
    if unknown:
        raise ValueError(f"world heads have no layout signal: {unknown}")
    total = sum(len(group) for group in by_base.values())
    if total != len(heads):
        raise ValueError("not every world head was assigned")
    return layout


def _canonical_heads(heads: list[dict]) -> list[tuple]:
    return [(head["head_id"], tuple(head["position"]), head["facing_rad"])
            for head in sorted(heads, key=lambda item: item["head_id"])]


def world_inventory_mismatch(layout: dict, heads: list[dict]) -> list[str]:
    """Return human-readable differences, empty when the layout is current."""
    by_base: dict[str, list[dict]] = {}
    for head in heads:
        by_base.setdefault(head["base"], []).append(head)
    problems: list[str] = []
    seen: set[str] = set()
    for junction in layout["junctions"]:
        for signal in junction["signals"]:
            base = signal["name_prefix"]
            seen.add(base)
            configured = signal.get("heads")
            if configured is None:
                configured = [{
                    "head_id": base,
                    "position": signal.get("position"),
                    "facing_rad": signal.get("facing_rad"),
                }]
            world = by_base.get(base)
            if not world:
                problems.append(f"{base}: no world head")
                continue
            if _canonical_heads(configured) != _canonical_heads(world):
                problems.append(
                    f"{base}: configured={_canonical_heads(configured)!r} "
                    f"world={_canonical_heads(world)!r}"
                )
            if signal.get("position") is None or (
                tuple(signal["position"]) != tuple(world[0]["position"])
            ):
                problems.append(f"{base}: position is not the primary head")
    for base in sorted(set(by_base) - seen):
        problems.append(f"{base}: world head has no layout signal")
    return problems


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", type=Path, action="append", dest="worlds")
    parser.add_argument("--layout", type=Path, default=DEFAULT_LAYOUT)
    parser.add_argument("--write", action="store_true")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    worlds = tuple(args.worlds) if args.worlds else DEFAULT_WORLDS

    inventories = {world: parse_world_heads(world) for world in worlds}
    baseline = next(iter(inventories.values()))
    for world, heads in inventories.items():
        if {h["head_id"]: h["position"] for h in heads} != {
            h["head_id"]: h["position"] for h in baseline
        }:
            print(f"ERROR: {world} signal heads differ from {next(iter(inventories))}",
                  file=sys.stderr)
            return 2

    if args.json:
        print(json.dumps(baseline, indent=2))
        return 0

    layout = json.loads(args.layout.read_text(encoding="utf-8"))
    problems = world_inventory_mismatch(layout, baseline)
    if args.write:
        updated = build_layout(layout, baseline)
        text = json.dumps(updated, indent=2) + "\n"
        if text != args.layout.read_text(encoding="utf-8"):
            args.layout.write_text(text, encoding="utf-8")
            print(f"updated {args.layout}")
        else:
            print(f"unchanged {args.layout}")
        return 0

    if problems:
        print("Signal layout is out of date:", file=sys.stderr)
        for problem in problems:
            print("  " + problem, file=sys.stderr)
        return 1
    print(
        f"OK: {len({h['base'] for h in baseline})} logical signals, "
        f"{len(baseline)} physical heads, "
        f"{sum(1 for h in baseline if h['head_id'] != h['base'])} extra heads"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
