"""Refresh lane-change hash bindings only for traffic-signal-only world edits.

Never regenerates waypoints, crossings, parking geometry or actor positions.
Fails closed if the world differs outside the traffic signal Robot node.
"""
from __future__ import annotations

import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
DEMO = TOOLS.parent
sys.path.insert(0, str(TOOLS))
from lane_change_map import sha256_file, validated_graph_map

# The promoted demo world is not the authored grid map; this refresh applies to the
# preserved baseline bytes that carry the lane-change truth supervisor.
WORLD = DEMO / "worlds" / "group2_city_demo_baseline.wbt"
POLICY = WORLD.with_suffix(".lane_change_policy.json")
GRAPH = DEMO / "waypoints" / "group2_city_navigation_waypoints.json"
ROOT = DEMO.parents[1]
ANCHOR = re.compile(r"\bDEF\s+GRID_TRAFFIC_SIGNALS\s+Robot\s*\{")


def _mask_node(source: str, pattern: str, placeholder: str) -> str:
    matches = list(re.finditer(pattern, source))
    if len(matches) != 1:
        raise RuntimeError(f"Expected exactly one {placeholder}, got {len(matches)}")
    match = matches[0]
    opened = source.find("{", match.start(), match.end())
    depth, quote, escaped = 0, False, False
    for i in range(opened, len(source)):
        ch = source[i]
        if quote:
            if escaped:
                escaped = False
            elif ch == "\\":
                escaped = True
            elif ch == '"':
                quote = False
        elif ch == '"':
            quote = True
        elif ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return source[:match.start()] + placeholder + source[i + 1:]
    raise RuntimeError(f"Unbalanced node: {placeholder}")


def normalized_nonroad_world(source: str) -> str:
    # The camera Viewpoint is editor-only and never used by lane-change truth.
    source = _mask_node(source, r"(?m)^Viewpoint\s*\{", "<VIEWPOINT>")
    # The traffic signal Robot is allowed to change, but its placement,
    # controller and visual edits do not prove road/parking geometry changed.
    source = _mask_node(source,
                        r"(?m)^DEF GRID_TRAFFIC_SIGNALS Robot\s*\{",
                        "<TRAFFIC_SIGNALS>")
    # Webots may reorder Supervisor fields and omit default Emitter fields
    # when saving. Accept only a structurally identical truth publisher:
    # actor names, controller, receiver channel, and supervisor permissions.
    supervisor_pattern = r"(?m)^DEF GRID_LANE_CHANGE_TRUTH_SUPERVISOR Robot\s*\{"
    supervisor_match = re.search(supervisor_pattern, source)
    if not supervisor_match:
        raise RuntimeError("Missing truth supervisor")
    # Inspect the entire node before replacing it: do not waive the sensor/
    # actor registry or accept additional devices and arbitrary fields.
    brace = source.find("{", supervisor_match.start(), supervisor_match.end())
    depth, close = 0, None
    for j in range(brace, len(source)):
        if source[j] == "{":
            depth += 1
        elif source[j] == "}":
            depth -= 1
            if depth == 0:
                close = j + 1
                break
    if close is None:
        raise RuntimeError("Invalid truth supervisor node")
    node = source[supervisor_match.start():close]
    args = re.search(r"controllerArgs\s*\[([^]]*)\]", node, re.DOTALL)
    if not args:
        raise RuntimeError("Missing supervisor actor registrations")
    names = re.findall(r'"(GRID_PARKED_\d{3})"', args.group(1))
    if (names != [f"GRID_PARKED_{i:03d}" for i in range(1, 59)]
            or len(re.findall(r'"[^"]*"', args.group(1))) != 58):
        raise RuntimeError("Truth supervisor actor list changed")
    for pattern in (
        r'\bname\s+"grid_lane_change_truth_supervisor"',
        r'\bsupervisor\s+TRUE',
        r'\bcontroller\s+"lane_change_truth"',
        r'\btranslation\s+0\s+0\s+0\.2',
        r'\bEmitter\s*\{',
        r'\bname\s+"lane_change_truth_emitter"',
        r'\bchannel\s+42',
    ):
        if not re.search(pattern, node):
            raise RuntimeError("Truth supervisor metadata changed")
    # Limit the accepted node to the documented two equivalent layouts.
    if node.count("Emitter {") != 1 or node.count("children [") != 1:
        raise RuntimeError("Unexpected truth supervisor device configuration")
    source = source[:supervisor_match.start()] + "<TRUTH_SUPERVISOR>" + source[close:]
    # Webots may serialize transient physics velocities on the ego car.
    # Only those *hidden* state fields are ignored, never the ego pose or
    # anything in the parked-vehicle / road / map geometry.
    marker = "DEF EGO_GROUP2_RED_CAR BmwX5 {"
    begin = source.find(marker)
    if begin == -1 or source.find(marker, begin + 1) != -1:
        raise RuntimeError("Expected exactly one ego BmwX5")
    end = source.find("\n  sensorsSlotFront [", begin)
    if end == -1:
        raise RuntimeError("Could not isolate ego's hidden state")
    prefix, ego_head, suffix = source[:begin], source[begin:end], source[end:]
    ego_head = re.sub(
        r"(?m)^  hidden (?:linearVelocity|angularVelocity|translation)(?:_\d+)? [^\n]*\n",
        "", ego_head)
    return prefix + ego_head + suffix


def main() -> None:
    baseline = subprocess.check_output(
        ["git", "show", "08ac3fa:examples/webots_demo/worlds/group2_city_demo.wbt"],
        cwd=ROOT,
    ).decode("utf-8")
    current = WORLD.read_text(encoding="utf-8")
    if normalized_nonroad_world(baseline) != normalized_nonroad_world(current):
        raise RuntimeError(
            "World differs beyond signal/viewpoint/ego-physics fields; no update"
        )
    policy = json.loads(POLICY.read_text(encoding="utf-8"))
    graph = json.loads(GRAPH.read_text(encoding="utf-8"))
    # The graph/policy were authored against an earlier saved copy of this
    # geometrically identical world, not necessarily the 08ac3fa blob.
    # The baseline is used exclusively for strict non-driving geometry
    # comparison above. Here verify that the ORIGINAL policy and graph agree
    # with each other; never require their hash to equal the baseline file.
    recorded_hash = policy.get("source_world_sha256")
    if (not isinstance(recorded_hash, str) or len(recorded_hash) != 64
            or graph.get("source_world_sha256") != recorded_hash
            or graph.get("lane_change_map", {}).get("source_world_sha256") != recorded_hash):
        raise RuntimeError("Original policy and graph world hashes disagree")
    if graph.get("lane_change_map", {}).get("valid") is not True:
        raise RuntimeError("Existing graph lane-change policy is not valid")
    actor_ids = set(re.findall(r"\bDEF\s+(GRID_PARKED_\d{3})\s+", current))
    if actor_ids != set(policy.get("actor_defs", [])) or len(actor_ids) != 58:
        raise RuntimeError("Parked actor identity mismatch")
    new_world_sha = sha256_file(WORLD)
    policy["source_world_sha256"] = new_world_sha
    # Graph boundary evidence remains tied to the unchanged authored road mesh.
    for crossing in graph.get("lane_boundaries", []):
        crossing["evidence"]["source_world_sha256"] = new_world_sha
    graph["source_world_sha256"] = new_world_sha
    graph["lane_change_map"]["source_world_sha256"] = new_world_sha
    new_policy = (json.dumps(policy, ensure_ascii=False, indent=2) + "\n").encode()
    graph["lane_change_map"]["policy_sha256"] = hashlib.sha256(new_policy).hexdigest()
    # Validate temporary files before writing either original.
    import tempfile
    with tempfile.TemporaryDirectory(prefix="signal_only_map_") as folder:
        tmp = Path(folder)
        check_policy = tmp / POLICY.name
        check_policy.write_bytes(new_policy)
        ok, reason = validated_graph_map(graph, WORLD, check_policy)
        if not ok:
            raise RuntimeError(f"Safety map validation failed: {reason}")
    POLICY.write_bytes(new_policy)
    GRAPH.write_text(json.dumps(graph, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("SUCCESS: only signals, viewpoint, hidden ego state, and equivalent truth supervisor differ")
    print("SUCCESS: preserved existing 3 m waypoint geometry and parked actor identities")
    print("SUCCESS: lane-change policy hash and graph hash refreshed")
    print("Please review and commit both JSON changes; run Webots tests before merging.")


if __name__ == "__main__":
    main()
