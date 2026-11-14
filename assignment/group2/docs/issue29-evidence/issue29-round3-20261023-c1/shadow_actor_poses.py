"""Extract the registered actor poses from a run's Supervisor truth stream.

The round-3 shadow oracle needs the true pose of every registered actor to
attribute lidar returns. The truth stream itself (publisher_packets.jsonl) is a
40 MB raw recording that stays on the workstation, so this script writes the
small, reviewable extract that the oracle reads instead:

    shadow_actor_poses.json
        source           path, sha256 and size of the stream it came from
        simulation_time_s timestamp of the packet the poses were read at
        actor_ids        the 58 registered ids, in registry order
        actors           {id: {proto, x_m, y_m, yaw_rad}}
        proto            {actor_id: PROTO name} from the world's DEF nodes

Run with the elec5308 interpreter from the repository root.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
WORLD = ROOT / "examples" / "webots_demo" / "worlds" / "group2_city_demo.wbt"
DEF_PATTERN = re.compile(r"DEF (GRID_PARKED_\d+) (\w+) \{")


def world_protos() -> dict[str, str]:
    text = WORLD.read_text(encoding="utf-8", errors="replace")
    return {match.group(1): match.group(2) for match in DEF_PATTERN.finditer(text)}


def first_packet(path: pathlib.Path) -> dict:
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                return json.loads(line)
    raise SystemExit(f"no packets in {path}")


def sha256(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 22), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--packets", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)

    packets = ROOT / args.packets
    record = first_packet(packets)
    payload = record["payload"]
    protos = world_protos()

    actors = {}
    for actor in payload["actors"]:
        actor_id = actor["def"]
        actors[actor_id] = {
            "proto": protos.get(actor_id),
            "x_m": float(actor["x_m"]),
            "y_m": float(actor["y_m"]),
            "yaw_rad": float(actor["yaw_rad"]),
        }

    missing = [key for key, value in actors.items() if value["proto"] is None]
    if missing:
        raise SystemExit(f"actors without a world DEF/proto: {missing}")

    out = {
        "source": {
            "path": args.packets,
            "sha256": sha256(packets),
            "size_bytes": packets.stat().st_size,
        },
        "simulation_time_s": float(record["simulation_time_s"]),
        "channel": record.get("channel"),
        "actor_ids": list(payload["actor_ids"]),
        "actors": actors,
        "world": {
            "path": "examples/webots_demo/worlds/group2_city_demo.wbt",
            "sha256": sha256(WORLD),
        },
    }
    target = pathlib.Path(args.out)
    target.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps({
        "actors": len(actors),
        "proto_counts": {
            proto: sum(1 for value in actors.values() if value["proto"] == proto)
            for proto in sorted({value["proto"] for value in actors.values()})
        },
        "out": args.out,
    }, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
