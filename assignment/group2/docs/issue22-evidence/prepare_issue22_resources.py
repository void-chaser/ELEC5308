"""Build a version-bound, offline resource preparation manifest for Issue #22.

This script consumes the preserved Round 3 preflight; it does not launch Webots,
access the network, download assets, or rewrite the world.  The three Webots
JavaScript-template sources are handled with narrow R2025a rules guarded by
source SHA-256 checks and current-world field checks.  It is not a template
language interpreter.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
from collections import defaultdict, deque
from pathlib import Path
from urllib.parse import unquote, urljoin, urlparse

REPO = Path(__file__).resolve().parents[2]
DEFAULT_PREFLIGHT = REPO / "docs/issue22-evidence/runs/third-round-preflight-elevated-d9a74a1a96b5450286669324f210c53c/preflight.json"
DEFAULT_OUTPUT = REPO / "docs/issue22-evidence/issue22_resource_preparation_manifest.json"
WORLD = REPO / "examples/webots_demo/worlds/group2_city_demo.wbt"
POLICY = REPO / "examples/webots_demo/worlds/group2_city_demo.lane_change_policy.json"
WAYPOINTS = REPO / "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json"
WEBOTS_RAW = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/"

TEMPLATE_SOURCES = {
    "Leather": {
        "suffix": "/appearances/protos/Leather.proto",
        "sha256": "4d73e86b3fdfcd65083f2750fc718bb153ed9372901a18441b409ac457e02b14",
    },
    "Road": {
        "suffix": "/objects/road/protos/Road.proto",
        "sha256": "d19f022854c5ef06ae0ef56ab623e4fc37a73dbf89746aac51d1f0cd2e0172fc",
    },
    "Pavement": {
        "suffix": "/appearances/protos/Pavement.proto",
        "sha256": "04db80c9e9c62bca5b9cd3d42e02688cfde4966e3979998511a4091d67bd700d",
    },
}
WORLD_SHA256_ROUND3 = "a9de04d73d5b25c28fe3ced5e4c550bcea432b9e21955a278774e3d63671cf93"
EXTERNPROTO_RE = re.compile(r'EXTERNPROTO\s+["\']([^"\']+)["\']')
PROTO_NAME_RE = re.compile(r"^\s*PROTO\s+(\w+)\s*\[", re.MULTILINE)


def digest(path: Path) -> str:
    sha = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            sha.update(chunk)
    return sha.hexdigest()


def canonical_uri(uri: str) -> str:
    if uri.startswith("webots://projects/"):
        return WEBOTS_RAW + uri[len("webots://projects/"):]
    return uri


def sha1_uri(uri: str) -> str:
    return hashlib.sha1(canonical_uri(uri).encode("utf-8")).hexdigest()


def read_source(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="replace")


def node_blocks(text: str, node_type: str) -> list[dict[str, str | int | None]]:
    """Extract simple VRML node bodies, skipping braces in strings/comments."""
    result = []
    pattern = re.compile(rf"(?<![\w]){re.escape(node_type)}\s*\{{")
    for match in pattern.finditer(text):
        open_at = text.find("{", match.start(), match.end())
        depth = 1
        index = open_at + 1
        quote: str | None = None
        escaped = False
        line_comment = False
        block_comment = False
        while index < len(text) and depth:
            char = text[index]
            nxt = text[index + 1] if index + 1 < len(text) else ""
            if line_comment:
                if char == "\n":
                    line_comment = False
            elif block_comment:
                if char == "*" and nxt == "/":
                    block_comment = False
                    index += 1
            elif quote:
                if escaped:
                    escaped = False
                elif char == "\\":
                    escaped = True
                elif char == quote:
                    quote = None
            elif char in ('"', "'"):
                quote = char
            elif char == "#":
                line_comment = True
            elif char == "/" and nxt == "*":
                block_comment = True
                index += 1
            elif char == "{" :
                depth += 1
            elif char == "}":
                depth -= 1
            index += 1
        if depth:
            raise ValueError(f"Unclosed {node_type} node at byte {match.start()}")
        prefix = text[max(0, match.start() - 120):match.start()]
        def_match = re.search(r"DEF\s+(\w+)\s*$", prefix)
        result.append({
            "body": text[open_at + 1:index - 1],
            "line": text.count("\n", 0, match.start()) + 1,
            "def": def_match.group(1) if def_match else None,
        })
    return result


def type_name(path: Path, text: str) -> str | None:
    match = PROTO_NAME_RE.search(text)
    return match.group(1) if match else (path.stem if path.suffix == ".wbt" else None)


def source_uri_by_path(cache_mappings: list[dict], source_paths: list[Path]) -> dict[str, str]:
    result: dict[str, str] = {str(WORLD.resolve()): WORLD.as_uri()}
    for item in cache_mappings:
        path = Path(item["path"])
        if path.is_file():
            result.setdefault(str(path.resolve()), item["uri"])
    for path in source_paths:
        result.setdefault(str(path.resolve()), path.as_uri())
    return result


def resolve_source_reference(uri: str, parent_path: Path, parent_uri: str,
                             cache_root: Path, projects_root: Path) -> Path | None:
    parent_canonical = canonical_uri(parent_uri)
    if urlparse(uri).scheme in ("http", "https"):
        resolved = canonical_uri(uri)
    elif urlparse(parent_canonical).scheme in ("http", "https"):
        resolved = canonical_uri(urljoin(parent_canonical, uri))
    elif uri.startswith("webots://"):
        resolved = canonical_uri(uri)
    else:
        resolved = uri
    parsed = urlparse(resolved)
    if parsed.scheme in ("http", "https"):
        candidates = [cache_root / hashlib.sha1(resolved.encode("utf-8")).hexdigest()]
        prefix = WEBOTS_RAW
        if resolved.startswith(prefix):
            candidates.append(projects_root / Path(unquote(resolved[len(prefix):])))
    else:
        candidates = [parent_path.parent / Path(unquote(uri))]
    return next((candidate.resolve() for candidate in candidates if candidate.is_file()), None)


def build_dependency_paths(world: Path, sources: list[Path], mappings: list[dict],
                           cache_root: Path, projects_root: Path) -> dict[str, list[list[str]]]:
    """Return discovered parent chains from the city world to each cached source."""
    all_sources = [world.resolve(), *(path.resolve() for path in sources if path.is_file())]
    path_set = {str(path) for path in all_sources}
    path_uris = source_uri_by_path(mappings, all_sources)
    parents: dict[str, list[str]] = defaultdict(list)
    for parent in all_sources:
        parent_key = str(parent)
        parent_uri = path_uris.get(parent_key, parent.as_uri())
        try:
            text = read_source(parent)
        except OSError:
            continue
        for ref in EXTERNPROTO_RE.findall(text):
            child = resolve_source_reference(ref, parent, parent_uri, cache_root, projects_root)
            if child is not None and str(child) in path_set:
                parents[str(child)].append(parent_key)

    world_key = str(world.resolve())
    result: dict[str, list[list[str]]] = {}
    for target in path_set:
        paths: list[list[str]] = []
        queue = deque([(target, [target])])
        visited_depth: dict[str, int] = {}
        while queue:
            node, reverse_path = queue.popleft()
            depth = len(reverse_path)
            if visited_depth.get(node, depth) < depth:
                continue
            visited_depth[node] = depth
            if node == world_key:
                paths.append(list(reversed(reverse_path)))
                continue
            for parent in parents.get(node, []):
                if parent not in reverse_path:
                    queue.append((parent, [*reverse_path, parent]))
        result[target] = [list(path) for path in sorted({tuple(path) for path in paths})]
    return result


def owner_instance_context(source_path: Path, chain_paths: list[list[str]],
                           world_text: str, requested_uri: str | None = None) -> dict:
    chain_names = []
    root_contexts = []
    for chain in chain_paths:
        names = []
        for raw_path in chain:
            path = Path(raw_path)
            try:
                name = type_name(path, read_source(path))
            except OSError:
                name = path.name
            names.append(name or path.name)
        chain_names.append(names)
        if len(chain) > 1:
            root_path = Path(chain[1])
            try:
                root_name = type_name(root_path, read_source(root_path))
            except OSError:
                root_name = None
            if root_name:
                for instance in node_blocks(world_text, root_name):
                    root_contexts.append({"proto": root_name, "def": instance["def"], "line": instance["line"]})
    if source_path.resolve() == WORLD.resolve() and not root_contexts and requested_uri:
        root_type = source_path.stem
        root_contexts = []
        # A missing direct EXTERNPROTO has no local source to trace. Its URI
        # basename identifies the concrete prototype nodes in the city file.
        requested_type = Path(urlparse(requested_uri).path).stem
        instances = node_blocks(world_text, requested_type)
        if instances:
            root_contexts.extend({"proto": requested_type, "def": item["def"], "line": item["line"]}
                                 for item in instances)
        chain_names = [[root_type, item["proto"]] for item in root_contexts]
    root_contexts = list({(item["proto"], item["def"], item["line"]): item
                          for item in root_contexts}.values())
    return {
        "direct_source_file": str(source_path),
        "source_proto": type_name(source_path, read_source(source_path)) if source_path.is_file() else None,
        "world_to_source_proto_chains": chain_names,
        "world_root_instances": root_contexts,
        "trace_status": "transitive_externproto_chain" if chain_paths else "direct_source_known_root_instance_chain_unresolved",
    }


def candidate_state(uri: str, cache_root: Path, projects_root: Path) -> dict:
    canonical = canonical_uri(uri)
    parsed = urlparse(canonical)
    candidates: list[tuple[Path, str]] = []
    if parsed.scheme in ("http", "https") and canonical.startswith(WEBOTS_RAW):
        rel = Path(unquote(canonical[len(WEBOTS_RAW):]))
        candidates.append((projects_root / rel, "Webots R2025a projects path"))
        candidates.append((cache_root / hashlib.sha1(canonical.encode("utf-8")).hexdigest(), "Webots URL SHA-1 cache"))
    elif parsed.scheme == "file":
        file_path = Path(unquote(parsed.path.lstrip("/")) if re.match(r"^/[A-Za-z]:/", parsed.path) else unquote(parsed.path))
        candidates.append((file_path, "file URI"))
    found = None
    for path, mapping in candidates:
        path = path.resolve()
        if path.is_file():
            found = {"path": str(path), "mapping": mapping,
                     "size_bytes": path.stat().st_size, "sha256": digest(path)}
            break
    return {
        "requested_uri": uri,
        "canonical_r2025a_uri": canonical,
        "cache_sha1": hashlib.sha1(canonical.encode("utf-8")).hexdigest() if parsed.scheme in ("http", "https") else None,
        "candidates": [{"path": str(path.resolve()), "mapping": mapping,
                        "exists": path.is_file()} for path, mapping in candidates],
        "present_file": found,
        "size_bytes": found["size_bytes"] if found else None,
        "sha256": found["sha256"] if found else None,
        "status": "PRESENT" if found else "MISSING_FROM_SCANNED_R2025A_LOCATIONS",
    }


def template_source(name: str, closure: dict, mappings: list[dict], cache_root: Path) -> tuple[str, Path, str]:
    suffix = TEMPLATE_SOURCES[name]["suffix"]
    row = next((item for item in mappings if item["uri"].endswith(suffix)), None)
    if row is None:
        raise ValueError(f"R2025a cache mapping for {name}.proto is not in preserved preflight")
    path = Path(row["path"]).resolve()
    if not path.is_file():
        raise FileNotFoundError(f"R2025a template source is not locally readable: {path}")
    actual = digest(path)
    expected = TEMPLATE_SOURCES[name]["sha256"]
    if actual != expected:
        raise ValueError(f"{name}.proto source hash changed: expected {expected}, got {actual}")
    uri = canonical_uri(row["uri"])
    if "R2025a" not in uri:
        raise ValueError(f"{name}.proto is not bound to the R2025a source URI: {uri}")
    return uri, path, actual


def require_source_field(text: str, field: str, expected_pattern: str, source_name: str) -> None:
    if not re.search(expected_pattern, text, re.MULTILINE):
        raise ValueError(f"{source_name} no longer matches the audited {field} rule")


def make_asset_record(uri: str, *, cache_root: Path, projects_root: Path,
                      source: Path, instance_chain: list[str], requiredness: str,
                      resolution_evidence: str, preflight_flags: dict | None = None) -> dict:
    state = candidate_state(uri, cache_root, projects_root)
    return {
        "requested_uri": state["requested_uri"],
        "same_version_source": state["canonical_r2025a_uri"],
        "requesting_source_file": str(source),
        "requesting_instance_or_chain": instance_chain,
        "requiredness": requiredness,
        "resolution_evidence": resolution_evidence,
        "existing_file_or_cache": state["present_file"],
        "target_mapping": state["candidates"],
        "size_bytes": state["size_bytes"],
        "sha256": state["sha256"],
        "obtain_status": state["status"],
        "preflight": preflight_flags or {"missing": False, "unresolved": False},
    }


def leather_uris(source_uri: str, leather_type: str, tone: str) -> list[str]:
    if leather_type not in {"dollaro", "grain"} or tone not in {"dark", "light"}:
        raise ValueError("Leather rules only cover R2025a's declared type/tone values")
    base = urljoin(source_uri, "textures/leather/")
    names = []
    if leather_type == "dollaro":
        names.append(f"{leather_type}_{tone}_leather_base_color.jpg")
    names.extend([f"{leather_type}_leather_roughness.jpg", f"{leather_type}_leather_normal.jpg"])
    if leather_type == "dollaro":
        names.append(f"{leather_type}_leather_occlusion.jpg")
    return [urljoin(base, name) for name in names]


def pavement_uris(source_uri: str, pavement_type: str) -> list[str]:
    if pavement_type not in {"black stone", "braun stone", "braun square stone", "grid", "slate", "tiles"}:
        raise ValueError("Pavement rule only covers R2025a's declared type values")
    texture_name = re.sub(r"\s+", "_", pavement_type)
    base = urljoin(source_uri, "textures/pavement/")
    names = [f"{texture_name}_pavement_base_color.jpg"]
    if pavement_type != "grid":
        names.append(f"{texture_name}_pavement_roughness.jpg")
    names.extend([f"{texture_name}_pavement_normal.jpg", f"{texture_name}_pavement_occlusion.jpg"])
    return [urljoin(base, name) for name in names]


def road_line_uris(source_uri: str, start_line: list[str], end_line: list[str],
                   turn_forward: str, turn_backward: str) -> list[str]:
    result = [urljoin(urljoin(source_uri, ""), item) for item in [*start_line, *end_line]]
    if turn_forward or turn_backward:
        result.append(urljoin(source_uri, "textures/painted_arrows.png"))
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preflight", type=Path, default=DEFAULT_PREFLIGHT)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()

    preflight = json.loads(args.preflight.read_text(encoding="utf-8"))
    closure = preflight["resource_closure"]
    mappings = closure["cache_mappings"]
    roots = closure["scanned_search_roots"]
    cache_root = Path(roots["webots_active_cache_assets"][0]).resolve()
    projects_root = Path(roots["webots_projects"][0]).resolve()
    world_text = read_source(WORLD)
    world_hash = digest(WORLD)
    webots_version = preflight.get("webots_version")
    version_text = webots_version.get("version_text", "") if isinstance(webots_version, dict) else str(webots_version)
    if "R2025a" not in version_text:
        raise ValueError(f"Preflight is not for Webots R2025a: {webots_version}")

    sources = [Path(item).resolve() for item in closure["scanned_source_files"]]
    chain_map = build_dependency_paths(WORLD, sources, mappings, cache_root, projects_root)
    unresolved_by_key: dict[tuple, list[dict]] = defaultdict(list)
    for item in closure["unresolved_dependencies"]:
        unresolved_by_key[(item.get("uri"), item.get("from"))].append(item)

    static_rows = []
    for item in closure["missing_dependencies"]:
        uri = item.get("uri")
        source_path = Path(item.get("from", WORLD)).resolve()
        context = owner_instance_context(source_path, chain_map.get(str(source_path), []), world_text, uri)
        display_chain = context["world_to_source_proto_chains"]
        flags = {"missing": True, "unresolved": bool(unresolved_by_key.get((uri, item.get("from"))))}
        requiredness = "pending_nested_proto_template_branch_confirmation"
        condition = None
        if source_path.resolve() == WORLD.resolve() and context["world_root_instances"]:
            requiredness = "required_by_active_city_world_instance"
            condition = "Direct CitroenCZeroSimple instance appears in the checked city world"
        if uri and uri.endswith("/projects/objects/road/protos/textures/painted_arrows.png"):
            requiredness = "conditional_not_used_by_current_city_values"
            condition = "Road.turnLanesForward or Road.turnLanesBackward must be non-empty"
        if uri and uri.endswith("/projects/vehicles/protos/bmw/textures/bmw_interior_windshield_dust.png"):
            requiredness = "conditional_not_used_by_current_city_values"
            condition = "BmwX5.innerWindowDust must be TRUE; current BmwX5 inherits FALSE"
        row = make_asset_record(
            uri,
            cache_root=cache_root,
            projects_root=projects_root,
            source=source_path,
            instance_chain=display_chain or [context["source_proto"] or source_path.name],
            requiredness=requiredness,
            resolution_evidence=item.get("reason", "listed missing by preserved Round 3 scanner"),
            preflight_flags=flags,
        )
        row["requesting_instance_context"] = context
        row["preflight_missing_reason"] = item.get("reason")
        row["current_city_condition"] = condition
        static_rows.append(row)

    template_groups = {}
    derived_rows = []
    source_documents = {}
    for name in TEMPLATE_SOURCES:
        source_uri, source_path, source_hash = template_source(name, closure, mappings, cache_root)
        source_documents[name] = (source_uri, source_path, read_source(source_path))
        template_groups[name] = {
            "source_uri": source_uri,
            "source_file": str(source_path),
            "source_size_bytes": source_path.stat().st_size,
            "source_sha256": source_hash,
            "source_version": "R2025a",
            "current_instance_values": None,
            "generated_current_uri_count": 0,
            "generated_current_uris": [],
            "branch_validation": {},
            "status": "NOT_RESOLVED",
        }

    leather_uri, leather_path, leather_text = source_documents["Leather"]
    require_source_field(leather_text, "type enum/default", r'field\s+SFString\{"dark",\s*"light"\}\s+tone\s+"dark"', "Leather.proto")
    require_source_field(leather_text, "type enum/default", r'field\s+SFString\{"dollaro",\s*"grain"\}\s+type\s+"dollaro"', "Leather.proto")
    require_source_field(leather_text, "dollaro conditional branches", r"fields\.type\.value\s*===\s*'dollaro'", "Leather.proto")
    bmw_rows = node_blocks(world_text, "BmwX5")
    if len(bmw_rows) != 1 or re.search(r"^\s*(?:interior|steeringWheel)\s+", bmw_rows[0]["body"], re.MULTILINE):
        raise ValueError("Expected one current BmwX5 instance using inherited interior/steering-wheel defaults")
    bmw_map = next(item for item in mappings if item["uri"].endswith("/vehicles/protos/bmw/BmwX5.proto"))
    bmw_source = Path(bmw_map["path"]).resolve()
    bmw_text = read_source(bmw_source)
    interior_map = next(item for item in mappings if item["uri"].endswith("/vehicles/protos/bmw/BmwX5Interior.proto"))
    interior_source = Path(interior_map["path"]).resolve()
    interior_text = read_source(interior_source)
    steering_map = next(item for item in mappings if item["uri"].endswith("/vehicles/protos/abstract/CarSteeringWheel.proto"))
    steering_source = Path(steering_map["path"]).resolve()
    steering_text = read_source(steering_source)
    require_source_field(bmw_text, "interior enabled default", r"field\s+SFBool\s+interior\s+TRUE", "BmwX5.proto")
    require_source_field(bmw_text, "default steering wheel", r"field\s+SFNode\s+steeringWheel\s+CarSteeringWheel\s*\{\s*\}", "BmwX5.proto")
    inner_window_map = next(item for item in mappings if item["uri"].endswith("/vehicles/protos/bmw/BmwX5InnerWindow.proto"))
    inner_window_source = Path(inner_window_map["path"]).resolve()
    inner_window_text = read_source(inner_window_source)
    require_source_field(bmw_text, "dust disabled default", r"field\s+SFBool\s+innerWindowDust\s+FALSE", "BmwX5.proto")
    require_source_field(inner_window_text, "dust image conditional", r"if\s*\(fields\.innerWindowDust\.value\)\s*\{", "BmwX5InnerWindow.proto")
    if "textures/bmw_interior_windshield_dust.png" not in inner_window_text:
        raise ValueError("Bmw X5 dust image request changed")
    bmw_dust_evidence = {
        "source_proto": str(inner_window_source),
        "source_sha256": digest(inner_window_source),
        "source_header": "R2025a" if "#VRML_SIM R2025a" in inner_window_text else "unknown",
        "root_proto": str(bmw_source),
        "root_proto_sha256": digest(bmw_source),
        "world_root_instances": 1,
        "world_override": False,
        "inherited_innerWindowDust": False,
        "branch_result": "inactive; dust texture is not requested by current BmwX5 instance",
    }
    dust_rows = [row for row in static_rows if row["requested_uri"].endswith("/bmw/textures/bmw_interior_windshield_dust.png")]
    if len(dust_rows) > 1:
        raise ValueError("Unexpected duplicate Bmw X5 dust texture rows")
    if dust_rows:
        dust_rows[0]["current_city_condition"] = "BmwX5.innerWindowDust must be TRUE; current BmwX5 inherits FALSE"
        dust_rows[0]["resolution_evidence"] = "R2025a BmwX5 and BmwX5InnerWindow defaults; the source wraps this URL in the FALSE-by-default branch"
        dust_rows[0]["requesting_instance_context"]["conditional_template_check"] = bmw_dust_evidence
    if "BmwX5Interior" not in bmw_text or interior_text.count("Leather {") != 2:
        raise ValueError("BmwX5 -> BmwX5Interior -> Leather chain changed")
    if not re.search(r"Leather\s*\{\s*tone\s+\"light\"", interior_text):
        raise ValueError("Expected BmwX5Interior light Leather instance was not found")
    steering_leather = node_blocks(steering_text, "Leather")
    if len(steering_leather) != 1 or re.search(r"^\s*(?:type|tone)\s+", steering_leather[0]["body"], re.MULTILINE):
        raise ValueError("Expected default Leather steering-wheel instance was not found")
    leather_chains = [
        ["group2_city_demo.wbt: BmwX5 (1 instance)", "BmwX5.proto: interior TRUE (inherited default)",
         "BmwX5Interior.proto: Leather type=dollaro,tone=dark (type/tone inherited defaults)"],
        ["group2_city_demo.wbt: BmwX5 (1 instance)", "BmwX5.proto: interior TRUE (inherited default)",
         "BmwX5Interior.proto: Leather type=dollaro (inherited), tone=light (explicit)"],
        ["group2_city_demo.wbt: BmwX5 (1 instance)", "BmwX5.proto: steeringWheel CarSteeringWheel{} (inherited default)",
         "CarSteeringWheel.proto: Leather type=dollaro,tone=dark (inherited defaults)"],
    ]
    current_leather_uris = sorted(set(leather_uris(leather_uri, "dollaro", "dark")
                                      + leather_uris(leather_uri, "dollaro", "light")))
    alt_grain = leather_uris(leather_uri, "grain", "dark")
    expected_dollaro_names = {
        "dollaro_dark_leather_base_color.jpg", "dollaro_light_leather_base_color.jpg",
        "dollaro_leather_roughness.jpg", "dollaro_leather_normal.jpg",
        "dollaro_leather_occlusion.jpg",
    }
    if {Path(urlparse(uri).path).name for uri in current_leather_uris} != expected_dollaro_names:
        raise ValueError("Leather current-field enumeration did not produce expected R2025a assets")
    if any("base_color" in uri or "occlusion" in uri for uri in alt_grain) or len(alt_grain) != 2:
        raise ValueError("Leather grain negative branch check failed")
    template_groups["Leather"].update({
        "current_instance_values": {"world_root_type": "BmwX5", "world_root_count": 1,
                                     "interior": True, "steeringWheel": "CarSteeringWheel{}",
                                     "Leather.type": "dollaro", "Leather.tones": ["dark", "light"]},
        "generated_current_uri_count": len(current_leather_uris),
        "generated_current_uris": current_leather_uris,
        "branch_validation": {
            "current": "PASS: dollaro emits base-color and occlusion; both tones emit distinct base-color files; roughness/normal are shared.",
            "negative_variation": {"type": "grain", "tone": "dark", "generated_names": [Path(urlparse(uri).path).name for uri in alt_grain],
                                   "assertion": "base-color and occlusion branches absent"},
            "field_values_are_from": [str(bmw_source), str(interior_source), str(steering_source), str(leather_path)],
        },
        "instance_chains": leather_chains,
        "status": "R2025A_VERSION_BOUND_ENUMERATION_PASS_REAL_WORLD_LOAD_NOT_VERIFIED",
    })
    for uri in current_leather_uris:
        derived_rows.append(make_asset_record(uri, cache_root=cache_root, projects_root=projects_root,
            source=leather_path, instance_chain=leather_chains, requiredness="required_by_current_BmwX5_instance",
            resolution_evidence="R2025a Leather.proto source hash plus exact BmwX5/BmwX5Interior/CarSteeringWheel defaults and tones"))

    pavement_uri, pavement_path, pavement_text = source_documents["Pavement"]
    require_source_field(pavement_text, "type enum/default", r'field\s+SFString\{[^\n]+\}\s+type\s+"braun square stone"', "Pavement.proto")
    road_uri, road_path, road_text = source_documents["Road"]
    require_source_field(road_text, "pavement default", r"field\s+SFNode\s+pavementAppearance\s+Pavement\s*\{\s*\}", "Road.proto")
    require_source_field(road_text, "startLine default", r"field\s+MFString\s+startLine\s+\[\s*\]", "Road.proto")
    require_source_field(road_text, "endLine default", r"field\s+MFString\s+endLine\s+\[\s*\]", "Road.proto")
    require_source_field(road_text, "forward turn-lanes default", r'field\s+SFString\s+turnLanesForward\s+""', "Road.proto")
    require_source_field(road_text, "backward turn-lanes default", r'field\s+SFString\s+turnLanesBackward\s+""', "Road.proto")
    road_instances = node_blocks(world_text, "Road")
    if len(road_instances) != 24:
        raise ValueError(f"Expected 24 Road instances from current city; found {len(road_instances)}")
    road_fields = ("startLine", "endLine", "turnLanesForward", "turnLanesBackward", "pavementAppearance")
    road_override_counts = {
        field: sum(bool(re.search(rf"^\s*{field}\s+", item["body"], re.MULTILINE)) for item in road_instances)
        for field in road_fields
    }
    if any(road_override_counts.values()):
        raise ValueError(f"Unexpected Road overrides require a new enumeration: {road_override_counts}")
    pavement_current = pavement_uris(pavement_uri, "braun square stone")
    pavement_grid = pavement_uris(pavement_uri, "grid")
    pavement_tiles = pavement_uris(pavement_uri, "tiles")
    if len(pavement_current) != 4 or any("roughness" in u for u in pavement_grid) or len(pavement_tiles) != 4:
        raise ValueError("Pavement grid/non-grid branch validation failed")
    pavement_chain = ["group2_city_demo.wbt: Road nodes (24 instances; no appearance overrides)",
                      "Road.proto: pavementAppearance=Pavement{} (R2025a default)",
                      "Pavement.proto: type=braun square stone (R2025a default)"]
    template_groups["Pavement"].update({
        "current_instance_values": {"world_root_type": "Road", "world_root_count": len(road_instances),
                                     "pavementAppearance": "Pavement{}", "Pavement.type": "braun square stone"},
        "generated_current_uri_count": len(pavement_current),
        "generated_current_uris": pavement_current,
        "branch_validation": {
            "current": "PASS: braun square stone is non-grid and emits base-color, roughness, normal, and occlusion.",
            "negative_variation": {"type": "grid", "generated_names": [Path(urlparse(uri).path).name for uri in pavement_grid],
                                   "assertion": "roughness branch omitted"},
            "positive_variation": {"type": "tiles", "generated_names": [Path(urlparse(uri).path).name for uri in pavement_tiles],
                                   "assertion": "non-grid roughness branch included"},
            "road_override_counts": road_override_counts,
        },
        "instance_chains": [pavement_chain],
        "status": "R2025A_VERSION_BOUND_ENUMERATION_PASS_REAL_WORLD_LOAD_NOT_VERIFIED",
    })
    for uri in pavement_current:
        derived_rows.append(make_asset_record(uri, cache_root=cache_root, projects_root=projects_root,
            source=pavement_path, instance_chain=[pavement_chain], requiredness="required_by_current_24_Road_instances",
            resolution_evidence="R2025a Road/Pavement source hashes, 24 city Road nodes, no field overrides, current type default"))

    road_empty = road_line_uris(road_uri, [], [], "", "")
    road_positive = road_line_uris(road_uri, ["textures/road/test_start.png"],
                                    ["textures/road/test_end.png"], "left", "through")
    if road_empty or len(road_positive) != 3 or not any("painted_arrows.png" in u for u in road_positive):
        raise ValueError("Road empty/non-empty branch validation failed")
    arrow_rows = [row for row in static_rows if row["requested_uri"].endswith("/road/protos/textures/painted_arrows.png")]
    if len(arrow_rows) > 1:
        raise ValueError("Unexpected duplicate Road arrow texture rows")
    road_arrow_evidence = {
        "source_proto": str(road_path), "source_sha256": digest(road_path),
        "world_root_instance_count": 24, "current_turn_lane_values": ["", ""],
        "branch_result": "inactive; painted_arrows.png is not requested by current city Road instances",
    }
    if arrow_rows:
        arrow_rows[0]["resolution_evidence"] = "R2025a Road source hash plus all 24 city Road instances using empty turnLanesForward/Backward defaults; positive branch test generates the URI"
        arrow_rows[0]["requesting_instance_context"]["conditional_template_check"] = road_arrow_evidence
    road_chain = ["group2_city_demo.wbt: Road nodes (24 instances)",
                  "Road.proto: startLine=[], endLine=[], turnLanesForward='', turnLanesBackward='' (defaults; no city overrides)"]
    template_groups["Road"].update({
        "current_instance_values": {"world_root_type": "Road", "world_root_count": len(road_instances),
                                     "startLine": [], "endLine": [], "turnLanesForward": "", "turnLanesBackward": ""},
        "generated_current_uri_count": 0,
        "generated_current_uris": [],
        "branch_validation": {
            "current": "PASS: all four fields use empty defaults for all 24 city Road instances; the start/end line loops and arrow branch emit no URI.",
            "negative_variation": {"startLine": [], "endLine": [], "turnLanesForward": "", "turnLanesBackward": "",
                                   "generated_uris": road_empty},
            "positive_variation": {"startLine": ["textures/road/test_start.png"], "endLine": ["textures/road/test_end.png"],
                                   "turnLanesForward": "left", "turnLanesBackward": "through",
                                   "generated_uris": road_positive},
            "road_override_counts": road_override_counts,
        },
        "instance_chains": [road_chain],
        "status": "R2025A_VERSION_BOUND_EMPTY_BRANCH_CONFIRMED_REAL_WORLD_LOAD_NOT_VERIFIED",
    })

    all_rows = static_rows + derived_rows
    missing_uris = {item.get("uri") for item in closure["missing_dependencies"]}
    unresolved_uris = {item.get("uri") for item in closure["unresolved_dependencies"]}
    if not missing_uris.issubset(unresolved_uris):
        raise ValueError("Some Round 3 missing URIs are not represented in unresolved data")
    placeholders = [item for item in closure["unresolved_dependencies"]
                    if item.get("uri") == "%<dynamic-template-url>%"]
    if len(placeholders) != 3:
        raise ValueError(f"Expected 3 template placeholder source groups; found {len(placeholders)}")

    template_evidence = []
    for item in placeholders:
        src = Path(item["from"]).resolve()
        proto = type_name(src, read_source(src)) if src.is_file() else src.name
        group_name = next((name for name in ("Leather", "Road", "Pavement")
                           if src.name == next(Path(doc[1]).name for key, doc in source_documents.items() if key == name)), None)
        group = template_groups.get(group_name) if group_name else None
        template_evidence.append({
            "placeholder_uri": item["uri"], "source_file": str(src), "source_proto": proto,
            "group": group_name, "resolution_status": group["status"] if group else "UNRESOLVED",
            "current_generated_uri_count": group["generated_current_uri_count"] if group else None,
            "reason": item["reason"],
        })

    result = {
        "issue": 22,
        "round": 5,
        "recorded_date": "2026-10-22",
        "generated_by": str(Path(__file__).relative_to(REPO)),
        "generator_scope": "offline, no Webots launch, no network access, no downloads, no world rewrite",
        "overall_resource_status": ("CURRENT_WORLD_TEMPLATE_EVALUATION_PASS"
                                     if not closure["missing_dependencies"]
                                     and all(row["obtain_status"] == "PRESENT" for row in derived_rows)
                                     else "INCOMPLETE_CITY_CLOSURE"),
        "evidence_classification": {
            "static_closure": "CURRENT_SCAN_RESULT",
            "template_instance_enumeration": "PASS_FOR_THESE_R2025A_HASHES_AND_CURRENT_FIELDS",
            "real_world_loaded_by_webots": False,
        },
        "source_inputs": {
            "preflight": str(args.preflight.resolve()),
            "preflight_recorded_webots_version": webots_version,
            "world": str(WORLD), "world_sha256": world_hash,
            "round3_world_sha256": WORLD_SHA256_ROUND3,
            "world_matches_round3": world_hash == WORLD_SHA256_ROUND3,
            "policy": str(POLICY), "policy_sha256": digest(POLICY),
            "waypoints": str(WAYPOINTS), "waypoints_sha256": digest(WAYPOINTS),
            "cache_root": str(cache_root), "projects_root": str(projects_root),
            "present_local_dependency_files": closure.get("local_dependency_file_count"),
            "present_local_dependency_bytes": closure.get("local_dependency_bytes"),
        },
        "preflight_reconciliation": {
            "missing_entries": len(closure["missing_dependencies"]),
            "unresolved_entries": len(closure["unresolved_dependencies"]),
            "distinct_missing_uris": len(missing_uris),
            "missing_uris_also_unresolved": len(missing_uris & unresolved_uris),
            "missing_uris_only": len(missing_uris - unresolved_uris),
            "dynamic_template_placeholders": len(placeholders),
            "interpretation": "Current scanner counts; template placeholders are evaluated against this run's world and source hashes.",
            "recursive_closure_complete_before_template_resolution": closure.get("recursive_closure_complete"),
        },
        "template_groups": template_groups,
        "static_conditional_audits": [bmw_dust_evidence, road_arrow_evidence],
        "template_placeholder_reconciliation": template_evidence,
        "resource_entries": all_rows,
        "counts": {
            "preflight_missing_rows": len(static_rows),
            "static_required_direct_world_instances": sum(row["requiredness"] == "required_by_active_city_world_instance" for row in static_rows),
            "static_nested_proto_branch_pending": sum(row["requiredness"] == "pending_nested_proto_template_branch_confirmation" for row in static_rows),
            "static_known_inactive_conditionals": sum(row["requiredness"] == "conditional_not_used_by_current_city_values" for row in static_rows),
            "derived_current_template_resources": len(derived_rows),
            "derived_template_resources_present": sum(row["obtain_status"] == "PRESENT" for row in derived_rows),
            "derived_template_resources_missing": sum(row["obtain_status"] != "PRESENT" for row in derived_rows),
        "static_missing_still_absent": sum(row["obtain_status"] != "PRESENT" for row in static_rows),
        },
        "no_external_resource_action": {
            "download_started": False,
            "download_resumed": False,
            "asset_archive_or_model_copied": False,
            "city_world_launched": False,
        },
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps({
        "manifest": str(args.output.resolve()),
        "missing_entries": result["counts"]["preflight_missing_rows"],
        "derived_template_resources": result["counts"]["derived_current_template_resources"],
        "derived_template_resources_present": result["counts"]["derived_template_resources_present"],
        "derived_template_resources_missing": result["counts"]["derived_template_resources_missing"],
        "template_groups": {name: group["status"] for name, group in template_groups.items()},
        "static_closure": "INCOMPLETE",
        "world_loaded": False,
    }, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
