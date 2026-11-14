"""Preflight and run a bounded Issue #22 scenario in the installed Webots."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import shlex
import subprocess
import sys
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from datetime import UTC, datetime
from pathlib import Path
from urllib.parse import unquote, urljoin, urlparse

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import webots_workstation_lock as workstation_lock

WEBOTS_HOME_DEFAULT = Path(r"C:\Users\ziyan\AppData\Local\Programs\Webots")
SCHEMA_PATH = REPO / "examples" / "webots_demo" / "schemas" / "issue22_scenario.schema.json"
WEBOTS_HOME = Path(os.environ.get("WEBOTS_HOME", str(WEBOTS_HOME_DEFAULT)))
WEBOTS_EXE = WEBOTS_HOME / "msys64" / "mingw64" / "bin" / "webots.exe"
CONTROLLER_PYTHON = WEBOTS_HOME / "lib" / "controller" / "python"
CONTROLLER_PATH = REPO / "examples" / "webots_demo" / "controllers"
DEFAULT_CONTROLLER_PYTHON = Path(r"C:\Users\ziyan\miniconda3\envs\elec5308\python.exe")
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
EXTERNAL_PROTO_RE = re.compile(r'EXTERNPROTO\s+["\']([^"\']+)["\']')
URL_PATH_RE = re.compile(r'\burl\s+(?:\[\s*)?["\']([^"\']+)["\']')
URL_FIELD_RE = re.compile(r'\burl\s*(\[[\s\S]*?\]|"[^"\r\n]*"|\'[^\'\r\n]*\')')
QUOTED_URI_RE = re.compile(r'"([^"\r\n]*)"|\'([^\'\r\n]*)\'')
MTL_MAP_DIRECTIVES = {"map_ka", "map_kd", "map_ks", "map_ns", "map_d", "bump",
                      "map_bump", "norm", "disp", "decal", "refl"}
KNOWN_MESH_DOCUMENTS = {".obj", ".mtl", ".dae", ".gltf"}
OPAQUE_MESH_EXTENSIONS = {".stl", ".png", ".jpg", ".jpeg", ".bmp", ".tga", ".ktx", ".ktx2"}
WEBOTS_PROJECT_URI_RE = re.compile(
    r"^https?://raw\.githubusercontent\.com/cyberbotics/webots/R2025a/projects/(.+)$"
)


def _canonical_webots_uri(uri: str) -> str:
    if uri.startswith("webots://projects/"):
        return ("https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/"
                + uri.removeprefix("webots://projects/"))
    return uri


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _installed_webots_version(home: Path) -> dict:
    """Read the release marker shipped beside the Webots executable.

    Some restricted Windows launches cannot execute ``webots --version`` even
    though the same installation can run a world.  The marker is local to the
    selected WEBOTS_HOME and is the version contract used by its resources.
    This identifies the installed release; it does not claim that the engine
    has started successfully.
    """
    version_file = home / "resources" / "version.txt"
    try:
        version_text = version_file.read_text(encoding="utf-8").strip()
    except OSError as error:
        return {"available": False, "error": f"cannot read {version_file}: {error}"}
    valid = re.fullmatch(r"R\d{4}[a-z]", version_text) is not None
    result = {
        "available": valid,
        "version_text": version_text,
        "probe_method": "WEBOTS_HOME/resources/version.txt",
        "version_file": str(version_file.resolve()),
        "version_file_sha256": sha256(version_file),
    }
    if not valid:
        result["error"] = "installed release marker is not a Webots RYYYYx version"
    return result


def _default_cache_roots() -> list[Path]:
    """Return only known Webots asset-cache directories that currently exist."""
    roots = []
    home_cache = Path.home() / "AppData" / "Local" / "Cyberbotics" / "Webots" / "cache" / "assets"
    local_app_data = os.environ.get("LOCALAPPDATA")
    candidates = [home_cache]
    if local_app_data:
        candidates.append(Path(local_app_data) / "Cyberbotics" / "Webots" / "cache" / "assets")
    for path in candidates:
        if path.is_dir() and path.resolve() not in {root.resolve() for root in roots}:
            roots.append(path.resolve())
    return roots


def _local_project_path(uri: str, origin: Path | None = None) -> Path | None:
    """Resolve a local or Webots-project URI against its source location."""
    if "${" in uri or "%<" in uri or ">%" in uri:
        return None
    if uri.startswith("webots://"):
        suffix = uri.removeprefix("webots://").lstrip("/")
        suffix = suffix.removeprefix("projects/")
        return (WEBOTS_HOME / "projects" / Path(unquote(suffix))).resolve()
    parsed = urlparse(uri)
    if parsed.scheme == "file":
        path_text = unquote(parsed.path)
        if parsed.netloc:
            path_text = f"//{parsed.netloc}{path_text}"
        elif re.match(r"^/[A-Za-z]:/", path_text):
            path_text = path_text[1:]
        return Path(path_text).resolve()
    if parsed.scheme in ("http", "https"):
        match = WEBOTS_PROJECT_URI_RE.match(uri)
        if match:
            return (WEBOTS_HOME / "projects" / Path(unquote(match.group(1)))).resolve()
        return None
    if parsed.scheme and parsed.scheme != "":
        return None
    path = Path(unquote(uri))
    if path.is_absolute():
        return path.resolve()
    if origin is not None:
        return (origin.parent / path).resolve()
    return None


def _uri_resource_candidates(uri: str, origin: Path | None, cache_roots: list[Path],
                             projects_roots: list[Path]) -> list[tuple[Path, str]]:
    """Find exact local files and hashed Webots cache entries for one URI."""
    candidates = []
    parsed = urlparse(uri)
    resolved_uri = urljoin(origin.as_uri(), uri) if origin is not None and not parsed.scheme else uri
    if origin is not None and urlparse(origin.as_posix()).scheme in ("http", "https"):
        resolved_uri = urljoin(origin.as_posix(), uri)
    cache_uri = _canonical_webots_uri(resolved_uri)
    local = _local_project_path(resolved_uri, origin)
    if local is not None:
        candidates.append((local, "local_path"))
        project_match = WEBOTS_PROJECT_URI_RE.match(resolved_uri)
        if project_match:
            relative = Path(unquote(project_match.group(1)))
            candidates.extend((root / relative, "project_root") for root in projects_roots)
    if urlparse(cache_uri).scheme in ("http", "https"):
        cache_name = hashlib.sha1(cache_uri.encode("utf-8")).hexdigest()
        candidates.extend((root / cache_name, "webots_url_sha1_cache") for root in cache_roots)
    unique = []
    seen = set()
    for path, mapping in candidates:
        resolved = path.resolve()
        key = str(resolved)
        if key not in seen:
            seen.add(key)
            unique.append((resolved, mapping))
    return unique


def _url_values(text: str) -> list[str]:
    values = []
    for field in URL_FIELD_RE.finditer(text):
        content = field.group(1)
        if "%<" in content or ">%" in content:
            values.append("%<dynamic-template-url>%")
        else:
            values.extend(first or second for first, second in QUOTED_URI_RE.findall(content))
    return values


def _is_dynamic_uri(uri: str) -> bool:
    return any(marker in uri for marker in ("%<", ">%", "${", "}", "<%"))


def _mesh_dependency_uris(path: Path, source_text: str) -> list[str]:
    """Read external references from common text mesh/material containers."""
    suffix = path.suffix.lower()
    if suffix == ".obj":
        references = []
        for line in source_text.splitlines():
            parts = shlex.split(line.partition("#")[0], comments=False)
            if parts and parts[0].lower() == "mtllib":
                references.extend(parts[1:])
        return references
    if suffix == ".mtl":
        references = []
        option_arity = {"-mm": 2, "-bm": 1, "-texres": 1, "-clamp": 1,
                        "-blendu": 1, "-blendv": 1, "-imfchan": 1, "-type": 1}
        vector_options = {"-s", "-o", "-t"}
        for line in source_text.splitlines():
            parts = shlex.split(line.partition("#")[0], comments=False)
            if not parts or parts[0].lower() not in MTL_MAP_DIRECTIVES:
                continue
            args = parts[1:]
            while args and args[0].startswith("-"):
                option = args.pop(0).lower()
                if option in option_arity:
                    del args[:option_arity[option]]
                elif option in vector_options:
                    count = 0
                    while args and count < 3 and not args[0].startswith("-"):
                        try:
                            float(args[0])
                        except ValueError:
                            break
                        args.pop(0)
                        count += 1
                else:
                    references.append(f"%<unsupported-mtl-option:{option}>%")
                    args = []
            if args:
                references.append(" ".join(args))
        return references
    if suffix == ".dae":
        root = ET.fromstring(source_text)
        return [(element.text or "").strip() for element in root.iter()
                if element.tag.rsplit("}", 1)[-1] == "init_from" and (element.text or "").strip()]
    if suffix == ".gltf":
        document = json.loads(source_text)
        references = []
        for group in ("buffers", "images"):
            for item in document.get(group, []):
                if isinstance(item, dict) and isinstance(item.get("uri"), str):
                    references.append(item["uri"])
        return references
    return []


def scan_resource_closure(world_path: Path, *, projects_roots: list[Path] | None = None,
                          cache_roots: list[Path] | None = None) -> dict:
    """Inspect world resources plus recursively reachable local/cached PROTO files.

    A cache hit is recognized by Webots' URL-keyed SHA-1 file name. The caller
    can pass roots in isolated tests; production scans report the exact roots
    they checked, not every possible user cache.
    """
    world_path = world_path.resolve()
    if not world_path.is_file():
        return {"webots_home": str(WEBOTS_HOME), "recursive_closure_complete": False,
                "missing_dependencies": [{"path": str(world_path), "reason": "world source missing"}],
                "unresolved_dependencies": [], "scanned_paths": [], "scanned_source_files": []}
    if projects_roots is None:
        projects_roots = [WEBOTS_HOME / "projects"]
    if cache_roots is None:
        cache_roots = _default_cache_roots()
    projects_roots = [Path(path).resolve() for path in projects_roots if Path(path).is_dir()]
    cache_roots = [Path(path).resolve() for path in cache_roots if Path(path).is_dir()]

    roots = []
    missing = []
    unresolved = []
    present = {}
    processed_sources = set()
    pending = [(world_path, world_path.as_uri(), "world")]
    queued_source_ids = {(str(world_path), "world")}
    scanned_source_files = []
    scanned_candidate_paths = {str(world_path)}
    cache_mappings = []

    def record_unresolved(uri, source, reason):
        unresolved.append({"uri": uri, "from": str(source), "reason": reason})

    def resolve_dependency(uri: str, source_path: Path, source_uri: str, is_proto: bool):
        if _is_dynamic_uri(uri):
            record_unresolved(uri, source_path, "dynamic/template URI is not statically resolvable")
            return
        if uri.startswith("data:"):
            return
        parsed = urlparse(uri)
        source_remote_uri = _canonical_webots_uri(source_uri)
        if parsed.scheme in ("http", "https"):
            resolved_uri = uri
        elif not parsed.scheme and urlparse(source_remote_uri).scheme in ("http", "https"):
            resolved_uri = urljoin(source_remote_uri, uri)
        else:
            resolved_uri = uri
        candidates = _uri_resource_candidates(resolved_uri, source_path, cache_roots, projects_roots)
        chosen = next(((path, kind) for path, kind in candidates if path.is_file()), None)
        scanned_candidate_paths.update(str(path) for path, _ in candidates)
        if chosen is None:
            item = {"uri": resolved_uri, "from": str(source_path),
                    "reason": "not present in scanned project/install/cache paths"}
            expected = _local_project_path(resolved_uri, source_path)
            if expected is not None:
                item["path"] = str(expected)
            missing.append(item)
            unresolved.append({"uri": resolved_uri, "from": str(source_path),
                               "reason": "dependency source/resource not present in scanned paths"})
            return
        path, mapping = chosen
        key = str(path.resolve())
        if path.suffix.lower() in {".fbx", ".glb", ".wrl", ".x3d"}:
            record_unresolved(resolved_uri, source_path,
                              f"{path.suffix.lower()} external-reference scan is not implemented")
        if mapping == "webots_url_sha1_cache":
            cache_mappings.append({"uri": resolved_uri, "path": key,
                                   "mapping": "sha1(exact URL)"})
        try:
            stat = path.stat()
            digest = sha256(path)
        except OSError as error:
            missing.append({"uri": resolved_uri, "path": key, "from": str(source_path),
                            "reason": f"present resource cannot be read: {error}"})
            unresolved.append({"uri": resolved_uri, "from": str(source_path),
                               "reason": "resource is not readable"})
            return
        present.setdefault(key, {"size_bytes": stat.st_size, "sha256": digest,
                                 "requested_uri": resolved_uri, "resolved_by": mapping})
        if is_proto or path.suffix.lower() in KNOWN_MESH_DOCUMENTS:
            source_kind = "proto" if is_proto else "mesh"
            source_id = (key, source_kind)
            if source_id not in queued_source_ids:
                queued_source_ids.add(source_id)
                pending.append((path, resolved_uri, source_kind))

    while pending:
        source_path, source_uri, source_kind = pending.pop()
        source_key = str(source_path.resolve())
        if source_kind in ("proto", "mesh"):
            source_id = (source_key, source_kind)
            if source_id in processed_sources:
                continue
            processed_sources.add(source_id)
            scanned_source_files.append(source_key)
            scanned_candidate_paths.add(source_key)
            try:
                source_text = source_path.read_text(encoding="utf-8", errors="replace")
            except OSError as error:
                missing.append({"uri": source_uri, "path": source_key,
                                "reason": f"cannot read PROTO source: {error}"})
                unresolved.append({"uri": source_uri, "from": source_key,
                                   "reason": "PROTO source unreadable"})
                continue
            present.setdefault(source_key, {"size_bytes": source_path.stat().st_size,
                                            "sha256": sha256(source_path),
                                            "requested_uri": source_uri,
                                            "resolved_by": "local_source"})
        else:
            scanned_source_files.append(source_key)
            try:
                source_text = source_path.read_text(encoding="utf-8", errors="replace")
            except OSError as error:
                missing.append({"path": source_key, "reason": f"cannot read world source: {error}"})
                unresolved.append({"path": source_key, "reason": "world source unreadable"})
                continue

        if source_kind == "mesh":
            try:
                for uri in _mesh_dependency_uris(source_path, source_text):
                    resolve_dependency(uri, source_path, source_uri, False)
            except (OSError, ValueError, TypeError, ET.ParseError) as error:
                record_unresolved(source_uri, source_path,
                                  f"mesh dependency document could not be parsed: {type(error).__name__}")
            continue

        extern_uris = EXTERNAL_PROTO_RE.findall(source_text)
        if source_kind == "world":
            for uri in extern_uris:
                candidates = _uri_resource_candidates(uri, source_path, cache_roots, projects_roots)
                local = next((path for path, _ in candidates if path.is_file()), None)
                roots.append({"uri": uri, "local_path": str(local or (candidates[0][0] if candidates else "")) or None,
                              "candidate_paths": [str(path) for path, _ in candidates]})
        for uri in extern_uris:
            resolve_dependency(uri, source_path, source_uri, True)
        for uri in _url_values(source_text):
            resolve_dependency(uri, source_path, source_uri, False)

    unique_missing = []
    seen_missing = set()
    for item in missing:
        key = (item.get("uri"), item.get("path"), item.get("from"), item.get("reason"))
        if key not in seen_missing:
            seen_missing.add(key)
            unique_missing.append(item)
    unique_unresolved = []
    seen_unresolved = set()
    for item in unresolved:
        key = (item.get("uri"), item.get("path"), item.get("from"), item.get("reason"))
        if key not in seen_unresolved:
            seen_unresolved.add(key)
            unique_unresolved.append(item)
    return {
        "webots_home": str(WEBOTS_HOME),
        "top_level_externprotos": roots,
        "scanned_search_roots": {
            "webots_projects": [str(path) for path in projects_roots],
            "webots_active_cache_assets": [str(path) for path in cache_roots],
            "world_source_directory": str(world_path.parent),
        },
        "scanned_paths": sorted(scanned_candidate_paths),
        "scanned_source_files": sorted(set(scanned_source_files)),
        "cache_mappings": cache_mappings,
        "local_dependency_file_count": len(present),
        "local_dependency_bytes": sum(item["size_bytes"] for item in present.values()),
        "local_dependency_inventory": present,
        "missing_dependencies": unique_missing,
        "unresolved_dependencies": unique_unresolved,
        "recursive_closure_complete": not unique_missing and not unique_unresolved,
    }


def _apply_current_template_resolution(world_path: Path, closure: dict,
                                      webots_version: dict,
                                      evidence_dir: Path | None = None) -> tuple[dict, dict]:
    """Resolve only the three audited R2025a dynamic-template placeholders.

    The preparation evaluator re-reads the current world and cached source
    files. Its report is accepted only when current hashes, instance fields,
    and every generated texture file agree. Any additional unresolved or
    missing dependency remains a preflight block.
    """
    evaluator = REPO / "docs" / "issue22-evidence" / "prepare_issue22_resources.py"
    owned_temp = tempfile.TemporaryDirectory(prefix="issue22-template-preflight-") if evidence_dir is None else None
    work_dir = Path(owned_temp.name) if owned_temp else evidence_dir.resolve()
    work_dir.mkdir(parents=True, exist_ok=True)
    input_path = work_dir / "resource_scan_for_template_evaluation.json"
    output_path = work_dir / "template_resource_evaluation.json"
    input_path.write_text(json.dumps({"webots_version": webots_version,
                                     "resource_closure": closure}, indent=2) + "\n",
                          encoding="utf-8")
    command = [sys.executable, str(evaluator), "--preflight", str(input_path),
               "--output", str(output_path)]
    try:
        completed = subprocess.run(command, cwd=REPO, capture_output=True,
                                   text=True, timeout=60, check=False)
        if completed.returncode != 0 or not output_path.is_file():
            raise ValueError("template evaluator failed: " +
                             ((completed.stderr or completed.stdout).strip()[-2000:]))
        evaluation = json.loads(output_path.read_text(encoding="utf-8"))
        if "R2025a" not in str(webots_version.get("version_text", "")):
            raise ValueError("template evaluation requires Webots R2025a")
        if evaluation.get("source_inputs", {}).get("world_sha256") != sha256(world_path):
            raise ValueError("template evaluation is not bound to the current city world hash")
        if evaluation.get("overall_resource_status") != "CURRENT_WORLD_TEMPLATE_EVALUATION_PASS":
            raise ValueError("current template evaluation found missing or unreadable resources")

        groups = evaluation.get("template_groups", {})
        if set(groups) != {"Leather", "Road", "Pavement"}:
            raise ValueError("template evaluator did not return the exact audited source groups")
        expected_sources = {}
        for name, group in groups.items():
            source = Path(group["source_file"]).resolve()
            if not source.is_file() or sha256(source) != group.get("source_sha256"):
                raise ValueError(f"{name} source changed after template evaluation")
            if (group.get("source_version") != "R2025a"
                    or not group.get("status", "").startswith("R2025A_VERSION_BOUND")):
                raise ValueError(f"{name} source is not covered by the R2025a field rules")
            expected_sources[str(source)] = name

        placeholders = [row for row in closure.get("unresolved_dependencies", [])
                        if row.get("uri") == "%<dynamic-template-url>%"]
        by_source = {str(Path(row.get("from", "")).resolve()): row for row in placeholders}
        if len(placeholders) != 3 or set(by_source) != set(expected_sources):
            raise ValueError("unresolved template placeholders do not match the three evaluated source files")
        if len(closure.get("unresolved_dependencies", [])) != 3:
            raise ValueError("additional unresolved dependencies require a fresh audit")
        if closure.get("missing_dependencies"):
            raise ValueError("resource scan still has missing dependencies")

        derived = [row for row in evaluation.get("resource_entries", [])
                   if row.get("requiredness", "").startswith("required_by_current_")]
        if any(row.get("obtain_status") != "PRESENT" or not row.get("sha256")
               or not row.get("existing_file_or_cache") for row in derived):
            raise ValueError("at least one generated current template resource is missing or unreadable")
        generated_uris = {row["requested_uri"] for row in derived}
        expected_uri_count = sum(group.get("generated_current_uri_count", -1)
                                 for group in groups.values())
        if len(derived) != expected_uri_count or len(generated_uris) != expected_uri_count:
            raise ValueError("template resource inventory does not match current generated URI counts")

        resolved = json.loads(json.dumps(closure))
        resolved["unresolved_dependencies"] = [
            row for row in closure.get("unresolved_dependencies", [])
            if row.get("uri") != "%<dynamic-template-url>%"
        ]
        resolved["template_resolution"] = {
            "status": "PASS",
            "evaluator": str(evaluator),
            "evidence": str(output_path.resolve()),
            "current_world_sha256": evaluation["source_inputs"]["world_sha256"],
            "accepted_groups": {
                name: {
                    "source_file": group["source_file"],
                    "source_sha256": group["source_sha256"],
                    "current_instance_values": group["current_instance_values"],
                    "generated_current_uri_count": group["generated_current_uri_count"],
                    "verified_resource_uris": list(group["generated_current_uris"]),
                }
                for name, group in groups.items()
            },
            "resolved_placeholder_sources": sorted(expected_sources),
            "verified_generated_resource_count": len(derived),
        }
        resolved["recursive_closure_complete"] = (
            not resolved.get("missing_dependencies")
            and not resolved.get("unresolved_dependencies")
        )
        audit = {
            "status": "PASS",
            "command": command,
            "stdout": completed.stdout.strip(),
            "stderr": completed.stderr.strip(),
            "report": str(output_path.resolve()),
            "world_sha256": evaluation["source_inputs"]["world_sha256"],
        }
        return resolved, audit
    finally:
        if owned_temp:
            owned_temp.cleanup()


def _dependency_probe(controller_python: Path) -> dict:
    env = os.environ.copy()
    env["WEBOTS_HOME"] = str(WEBOTS_HOME)
    path_items = [str(CONTROLLER_PYTHON), str(REPO / "src"), str(CONTROLLER_PATH),
                  str(CONTROLLER_PATH / "group2_demo"),
                  str(CONTROLLER_PATH / "lane_change_truth")]
    env["PYTHONPATH"] = os.pathsep.join(path_items + ([env["PYTHONPATH"]] if env.get("PYTHONPATH") else []))
    bin_path = str(WEBOTS_HOME / "msys64" / "mingw64" / "bin")
    env["PATH"] = os.pathsep.join((bin_path, str(controller_python.resolve().parent),
                                   env.get("PATH", "")))
    modules = ("controller", "numpy", "cv2", "PIL", "torch", "torchvision",
               "ultralytics", "deep_sort_realtime")
    results = {}
    for module in modules:
        try:
            probe = subprocess.run(
                [str(controller_python), "-c", f"import {module}; print(getattr({module}, '__version__', 'imported'))"],
                capture_output=True, text=True, timeout=10, env=env, check=False,
            )
            results[module] = {
                "available": probe.returncode == 0,
                "stdout": probe.stdout.strip(),
                "stderr": probe.stderr.strip()[-1500:],
                "exit_code": probe.returncode,
            }
        except (OSError, subprocess.TimeoutExpired) as error:
            results[module] = {"available": False, "error": str(error)}
    try:
        demo_import = subprocess.run(
            [str(controller_python), "-c", "import group2_demo; print('group2_demo imported')"],
            capture_output=True, text=True, timeout=20, env=env, check=False,
        )
        results["group2_demo_startup_imports"] = {
            "available": demo_import.returncode == 0,
            "stdout": demo_import.stdout.strip(),
            "stderr": demo_import.stderr.strip()[-2000:],
            "exit_code": demo_import.returncode,
        }
    except (OSError, subprocess.TimeoutExpired) as error:
        results["group2_demo_startup_imports"] = {"available": False, "error": str(error)}
    try:
        version_probe = subprocess.run(
            [str(controller_python), "-c", "import sys; print(sys.executable); print(sys.version)"],
            capture_output=True, text=True, timeout=10, env=env, check=False,
        )
        version_lines = version_probe.stdout.splitlines()
        controller_version = {
            "available": version_probe.returncode == 0 and len(version_lines) >= 2,
            "executable": version_lines[0] if version_lines else str(controller_python),
            "version": version_lines[1] if len(version_lines) >= 2 else None,
            "exit_code": version_probe.returncode,
            "stderr": version_probe.stderr.strip()[-1500:],
        }
    except (OSError, subprocess.TimeoutExpired) as error:
        controller_version = {"available": False, "executable": str(controller_python),
                              "error": str(error)}
    return {"runner_python": {"executable": sys.executable, "version": sys.version},
            "controller_python": controller_version,
            "module_imports": results}


def _python_runtime_ini_content(existing: bytes | None, controller_python: Path) -> bytes:
    """Build Webots' supported controller-local Python command override."""
    text = existing.decode("utf-8") if existing is not None else ""
    command = controller_python.resolve().as_posix()
    lines = text.splitlines()
    section_start = next((i for i, line in enumerate(lines)
                          if line.strip().lower() == "[python]"), None)
    if section_start is None:
        if lines and lines[-1].strip():
            lines.append("")
        lines.extend(("[python]", f"COMMAND = {command}"))
    else:
        section_end = next((i for i in range(section_start + 1, len(lines))
                            if lines[i].strip().startswith("[")), len(lines))
        command_line = next((i for i in range(section_start + 1, section_end)
                             if lines[i].strip().upper().startswith("COMMAND")), None)
        if command_line is None:
            lines.insert(section_end, f"COMMAND = {command}")
        else:
            lines[command_line] = f"COMMAND = {command}"
    return ("\n".join(lines).rstrip() + "\n").encode("utf-8")


@contextmanager
def temporary_controller_python(controller_dirs: list[Path], controller_python: Path,
                                evidence_path: Path):
    """Temporarily bind controller folders and restore exact prior bytes safely."""
    entries = []
    originals = {}
    for directory in controller_dirs:
        directory = Path(directory).resolve()
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / "runtime.ini"
        original = path.read_bytes() if path.is_file() else None
        originals[str(path)] = original
        applied = _python_runtime_ini_content(original, controller_python)
        entries.append({"path": str(path), "existed_before": original is not None,
                        "original_sha256": hashlib.sha256(original).hexdigest() if original is not None else None,
                        "applied_sha256": hashlib.sha256(applied).hexdigest(),
                        "controller_python": str(controller_python.resolve()),
                        "restore_status": "pending", "applied": False})
    record = {"method": "Webots controller-local runtime.ini [python] COMMAND",
              "entries": entries}
    try:
        for entry in entries:
            Path(entry["path"]).write_bytes(_python_runtime_ini_content(
                originals[entry["path"]], controller_python
            ))
            entry["applied"] = True
        evidence_path.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
        yield record
    finally:
        for entry in entries:
            path = Path(entry["path"])
            if not entry["applied"]:
                entry["restore_status"] = "not_applied"
                continue
            current = path.read_bytes() if path.is_file() else None
            # The digest check prevents restoring over a concurrent change.
            if current is not None and hashlib.sha256(current).hexdigest() == entry["applied_sha256"]:
                original = originals[entry["path"]]
                if original is None:
                    path.unlink(missing_ok=True)
                else:
                    path.write_bytes(original)
                entry["restore_status"] = "restored"
            else:
                entry["restore_status"] = "preserved_concurrent_change"
        evidence_path.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")


def _git_info() -> dict:
    def run(*args):
        try:
            return subprocess.run(["git", *args], cwd=REPO, capture_output=True,
                                  text=True, timeout=5, check=False).stdout.strip()
        except (OSError, subprocess.TimeoutExpired):
            return "unavailable"
    return {"head": run("rev-parse", "HEAD"), "branch": run("branch", "--show-current"),
            "status": run("status", "--short", "--branch")}


def _read_stage_jsonl(path: Path) -> list[dict]:
    rows = []
    try:
        for line in path.read_text(encoding="utf-8").splitlines():
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if isinstance(row, dict):
                rows.append(row)
    except OSError:
        pass
    return rows


def _schema_issues(value, schema, root_schema, path=()) -> list[str]:
    """Validate the JSON Schema subset used by the versioned scenario schema."""
    if "oneOf" in schema:
        valid = [branch for branch in schema["oneOf"]
                 if not _schema_issues(value, branch, root_schema, path)]
        if len(valid) != 1:
            label = ".".join(map(str, path)) or "<root>"
            return [f"{label}: expected exactly one matching schema alternative"]
        return _schema_issues(value, valid[0], root_schema, path)
    if "$ref" in schema:
        reference = schema["$ref"]
        if not reference.startswith("#/"):
            return [f"{'.'.join(map(str, path))}: unsupported reference {reference}"]
        target = root_schema
        for component in reference[2:].split("/"):
            target = target[component.replace("~1", "/").replace("~0", "~")]
        return _schema_issues(value, target, root_schema, path)

    errors = []
    expected_type = schema.get("type")
    type_checks = {
        "object": lambda item: isinstance(item, dict),
        "array": lambda item: isinstance(item, list),
        "string": lambda item: isinstance(item, str),
        "number": lambda item: isinstance(item, (int, float)) and not isinstance(item, bool),
        "integer": lambda item: isinstance(item, int) and not isinstance(item, bool),
        "boolean": lambda item: isinstance(item, bool),
    }
    if expected_type in type_checks and not type_checks[expected_type](value):
        return [f"{'.'.join(map(str, path)) or '<root>'}: expected {expected_type}"]
    label = ".".join(map(str, path)) or "<root>"
    if "const" in schema and value != schema["const"]:
        errors.append(f"{label}: expected {schema['const']!r}")
    if "enum" in schema and value not in schema["enum"]:
        errors.append(f"{label}: value is outside enum")
    if isinstance(value, str):
        if len(value) < schema.get("minLength", 0):
            errors.append(f"{label}: string is too short")
        if "pattern" in schema and re.fullmatch(schema["pattern"], value) is None:
            errors.append(f"{label}: string does not match pattern")
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if "minimum" in schema and value < schema["minimum"]:
            errors.append(f"{label}: number is below minimum")
        if "maximum" in schema and value > schema["maximum"]:
            errors.append(f"{label}: number is above maximum")
        if "exclusiveMinimum" in schema and value <= schema["exclusiveMinimum"]:
            errors.append(f"{label}: number is not above exclusive minimum")
    if isinstance(value, dict):
        for key in schema.get("required", []):
            if key not in value:
                errors.append(f"{label}: missing required property {key}")
        properties = schema.get("properties", {})
        if schema.get("additionalProperties") is False:
            for key in value.keys() - properties.keys():
                errors.append(f"{'.'.join(map(str, path + (key,)))}: unexpected property")
        for key, child_schema in properties.items():
            if key in value:
                errors.extend(_schema_issues(value[key], child_schema, root_schema,
                                             path + (key,)))
    if isinstance(value, list):
        if len(value) < schema.get("minItems", 0):
            errors.append(f"{label}: array has too few items")
        if "maxItems" in schema and len(value) > schema["maxItems"]:
            errors.append(f"{label}: array has too many items")
        prefix = schema.get("prefixItems", [])
        for index, child_schema in enumerate(prefix[:len(value)]):
            errors.extend(_schema_issues(value[index], child_schema, root_schema,
                                         path + (index,)))
        if "items" in schema:
            for index in range(len(prefix), len(value)):
                errors.extend(_schema_issues(value[index], schema["items"], root_schema,
                                             path + (index,)))
    return errors


def _validate_case(config: dict, case_id: str) -> list[str]:
    errors = []
    if config.get("schema_version") != 1 or config.get("test_only") is not True:
        errors.append("scenario schema_version/test_only is invalid")
    required = ("scenario_id", "scene", "actor_registry", "lane_change", "ego", "actors",
                "navigation_request", "request_trigger", "faults", "limits", "expected", "tolerances")
    for key in required:
        if key not in config:
            errors.append(f"scenario missing required field: {key}")
    if config.get("scenario_id") != case_id:
        errors.append("selected case id does not match scenario_id")
    scene = config.get("scene", {})
    for key in ("world", "world_sha256", "policy", "policy_sha256", "waypoint_graph", "waypoint_graph_sha256"):
        if key not in scene:
            errors.append(f"scene missing hash/path field: {key}")
    for limit in ("simulation_time_s", "wall_time_s"):
        value = config.get("limits", {}).get(limit)
        if not isinstance(value, (int, float)) or isinstance(value, bool) or value <= 0:
            errors.append(f"limits.{limit} must be positive")
    if config.get("actor_registry", {}).get("expected_count") != 58:
        errors.append("scenario must declare the 58 actor city registry")
    ego = config.get("ego", {})
    if (not isinstance(ego.get("initial_speed_mps"), (int, float))
            or isinstance(ego.get("initial_speed_mps"), bool)
            or not 0 <= ego["initial_speed_mps"] <= 8):
        errors.append("ego.initial_speed_mps must be within [0, 8]")
    if not SCHEMA_PATH.is_file():
        errors.append(f"scenario JSON schema missing: {SCHEMA_PATH}")
    else:
        try:
            schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
            errors.extend("scenario schema " + issue
                          for issue in _schema_issues(config, schema, schema))
        except (OSError, ValueError, TypeError) as error:
            errors.append(f"scenario schema cannot be validated: {type(error).__name__}: {error}")
    lc = config.get("lane_change", {})
    if lc.get("direction") not in ("F", "B") or lc.get("side") not in ("left", "right"):
        errors.append("lane_change direction/side is invalid")
    issue21_faults = config.get("issue21_fault_windows", [])
    if not isinstance(issue21_faults, list):
        errors.append("issue21_fault_windows must be an array")
    else:
        for index, fault in enumerate(issue21_faults):
            if not isinstance(fault, dict):
                errors.append(f"issue21_fault_windows[{index}] must be an object")
                continue
            if (fault.get("fault") not in {"drop_observation", "stale_observation",
                                           "wrong_edge_identity", "deny_boundary"}
                    or not isinstance(fault.get("edge_key"), str) or not fault.get("edge_key")):
                errors.append(f"issue21_fault_windows[{index}] has invalid fault/edge identity")
                continue
            condition = fault.get("start_condition")
            if condition is not None:
                duration = fault.get("duration_s")
                if (condition != {"type": "planner_state", "equals": "EXECUTING"}
                        or not isinstance(duration, (int, float)) or isinstance(duration, bool)
                        or not math.isfinite(float(duration)) or duration <= 0):
                    errors.append(f"issue21_fault_windows[{index}] has invalid state trigger/duration")
            else:
                start, end = fault.get("start_s"), fault.get("end_s")
                if (not isinstance(start, (int, float)) or isinstance(start, bool)
                        or not isinstance(end, (int, float)) or isinstance(end, bool)
                        or not math.isfinite(float(start)) or not math.isfinite(float(end))
                        or start < 0 or end <= start):
                    errors.append(f"issue21_fault_windows[{index}] requires a valid time window")
    issue21_actions = config.get("issue21_actions", [])
    if not isinstance(issue21_actions, list):
        errors.append("issue21_actions must be an array")
    else:
        action_kinds = set()
        for index, action in enumerate(issue21_actions):
            if not isinstance(action, dict):
                errors.append(f"issue21_actions[{index}] must be an object")
                continue
            kind, condition = action.get("action"), action.get("start_condition")
            if kind not in ("cancel_navigation", "request_new_destination"):
                errors.append(f"issue21_actions[{index}] has unsupported action")
            if kind == "request_new_destination" and not action.get("destination_id"):
                errors.append(f"issue21_actions[{index}] requires destination_id")
            if not isinstance(condition, dict):
                errors.append(f"issue21_actions[{index}] requires start_condition")
            elif condition.get("type") == "simulation_time":
                if (condition.keys() != {"type", "at_s"}
                        or not isinstance(condition.get("at_s"), (int, float))
                        or isinstance(condition.get("at_s"), bool)
                        or not math.isfinite(float(condition["at_s"])) or condition["at_s"] < 0):
                    errors.append(f"issue21_actions[{index}] has invalid simulation_time trigger")
            elif condition == {"type": "planner_state", "equals": "EXECUTING"}:
                if kind != "cancel_navigation":
                    errors.append(f"issue21_actions[{index}] planner_state trigger only supports cancel")
            elif (condition.get("type") == "after_action"
                  and condition.keys() == {"type", "action", "delay_s"}
                  and condition.get("action") in action_kinds
                  and isinstance(condition.get("delay_s"), (int, float))
                  and not isinstance(condition.get("delay_s"), bool)
                  and math.isfinite(float(condition["delay_s"]))
                  and condition["delay_s"] >= 0):
                pass
            else:
                errors.append(f"issue21_actions[{index}] has unsupported start_condition")
            if isinstance(kind, str):
                action_kinds.add(kind)
    return errors


def _load_case(matrix_path: Path, case_id: str) -> tuple[dict, dict]:
    matrix = json.loads(matrix_path.read_text(encoding="utf-8"))
    if matrix.get("matrix_schema_version") != 1 or not isinstance(matrix.get("cases"), list):
        raise ValueError("scenario matrix schema is invalid")
    cases = [item for item in matrix["cases"] if item.get("scenario_id") == case_id]
    if len(cases) != 1:
        raise ValueError(f"case must match one scenario_id; got {len(cases)} for {case_id!r}")
    return matrix, cases[0]


def _preflight(config: dict, case_id: str, controller_python: Path,
               evidence_dir: Path | None = None) -> dict:
    errors = _validate_case(config, case_id)
    scene = config.get("scene", {})
    paths = {}
    for key in ("world", "policy", "waypoint_graph"):
        item = (REPO / scene.get(key, "")).resolve()
        paths[key] = item
        if not item.is_file():
            errors.append(f"scene {key} file is missing: {item}")
        else:
            actual = sha256(item)
            hash_key = {"world": "world_sha256", "policy": "policy_sha256",
                        "waypoint_graph": "waypoint_graph_sha256"}[key]
            if scene.get(hash_key) != actual:
                errors.append(f"scene {key} hash mismatch: expected={scene.get(hash_key)} actual={actual}")
    if not SCHEMA_PATH.is_file():
        errors.append(f"scenario JSON schema missing: {SCHEMA_PATH}")
    if not WEBOTS_EXE.is_file():
        errors.append(f"Webots executable missing: {WEBOTS_EXE}")
        webots_version = {"available": False, "error": "executable missing"}
    else:
        webots_version = _installed_webots_version(WEBOTS_HOME)
        if not webots_version["available"]:
            errors.append("Webots installed release marker is unavailable or invalid: "
                          + str(webots_version.get("error")))
        elif "R2025a" not in webots_version["version_text"]:
            errors.append(f"Webots version must be R2025a; got {webots_version['version_text']!r}")
    if not CONTROLLER_PYTHON.is_dir():
        errors.append(f"Webots controller Python package missing: {CONTROLLER_PYTHON}")
    controller_python = controller_python.resolve()
    if not controller_python.is_file():
        errors.append(f"selected controller interpreter missing: {controller_python}")
    dependencies = _dependency_probe(controller_python)
    needed = ("controller", "numpy", "cv2", "PIL", "torch", "torchvision",
              "ultralytics", "deep_sort_realtime", "group2_demo_startup_imports")
    missing_modules = [name for name in needed
                       if not dependencies["module_imports"].get(name, {}).get("available")]
    if missing_modules:
        errors.append("Webots controller interpreter cannot import required modules: "
                      + ", ".join(missing_modules))
    model_assets = {}
    lane_backend = os.environ.get("GROUP2_LANE_BACKEND", "multitask_corridor")
    lane_checkpoint_defaults = {
        "deep_learning": REPO / "checkpoints/lane_segmentation/best_model.pt",
        "multitask_corridor": REPO / "checkpoints/road_perception/inference_fp32.pt",
    }
    if lane_backend not in ("classical", *lane_checkpoint_defaults):
        errors.append(f"unsupported production lane backend: {lane_backend}")
    elif lane_backend != "classical":
        configured_lane = os.environ.get("GROUP2_LANE_CHECKPOINT")
        lane_path = Path(configured_lane) if configured_lane else lane_checkpoint_defaults[lane_backend]
        if not lane_path.is_absolute():
            lane_path = REPO / lane_path
        model_assets[f"lane_model_{lane_backend}"] = lane_path
    configured_sign = os.environ.get("GROUP2_TRAFFIC_SIGN_WEIGHTS")
    sign_path = Path(configured_sign) if configured_sign else REPO / "data/gtsrb/traffic_sign_cnn.pt"
    if not sign_path.is_absolute():
        sign_path = REPO / sign_path
    model_assets["traffic_sign_checkpoint"] = sign_path
    configured_yolo = Path(os.environ.get("ELEC5308_YOLO_MODEL", "yolo26n.pt"))
    if not configured_yolo.is_absolute():
        configured_yolo = REPO / configured_yolo
    model_assets["yolo_model"] = configured_yolo
    model_asset_status = {}
    for name, path in model_assets.items():
        present = path.is_file()
        model_asset_status[name] = {
            "path": str(path),
            "present": present,
            "size_bytes": path.stat().st_size if present else None,
            "sha256": sha256(path) if present else None,
        }
        if not present:
            errors.append(f"production perception asset missing: {path}")
    resource_closure = (scan_resource_closure(paths["world"])
                        if paths["world"].is_file() else {"missing_dependencies": [],
                                                         "unresolved_dependencies": [],
                                                         "recursive_closure_complete": False})
    template_resolution = {"status": "NOT_RUN"}
    if paths["world"].is_file():
        if evidence_dir is not None:
            evidence_dir.mkdir(parents=True, exist_ok=True)
            (evidence_dir / "resource_scan_before_templates.json").write_text(
                json.dumps(resource_closure, indent=2) + "\n", encoding="utf-8")
        try:
            resource_closure, template_resolution = _apply_current_template_resolution(
                paths["world"], resource_closure, webots_version, evidence_dir)
        except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as error:
            template_resolution = {"status": "FAIL", "error": f"{type(error).__name__}: {error}"}
            errors.append("current R2025a template evaluation failed: " + template_resolution["error"])
    if not resource_closure.get("recursive_closure_complete"):
        errors.append(
            "city resource closure is incomplete after current template evaluation "
            f"(missing={len(resource_closure.get('missing_dependencies', []))}, "
            f"unresolved={len(resource_closure.get('unresolved_dependencies', []))})"
        )
    scene_registry = (_scene_actor_registry(paths["world"])
                      if paths["world"].is_file()
                      else {"valid": False, "actor_ids": [], "reason": "city world missing"})
    if not scene_registry["valid"]:
        errors.append("city truth-publisher registry is not 58 unique registered actors")
    configured_actor_ids = [actor.get("def") for actor in config.get("actors", [])]
    unregistered_scenario_actors = sorted(
        actor_id for actor_id in configured_actor_ids
        if actor_id not in scene_registry.get("actor_ids", [])
    )
    if unregistered_scenario_actors:
        errors.append("scenario names actors outside city controllerArgs: "
                      + ", ".join(unregistered_scenario_actors))
    route_check = {"valid": False}
    if paths["waypoint_graph"].is_file():
        try:
            from examples.webots_demo.controllers.group2_demo.navigation_route_planner import (
                create_required_edge_route,
                create_required_edges_route,
            )
            graph = json.loads(paths["waypoint_graph"].read_text(encoding="utf-8"))
            geo = config["lane_change"]
            source_wp = graph["waypoints"][geo["from_waypoint_id"]]
            target_wp = graph["waypoints"][geo["to_waypoint_id"]]
            if (source_wp.get("road_id") != geo.get("road_id")
                    or target_wp.get("road_id") != geo.get("road_id")
                    or source_wp.get("lane_id") != geo.get("from_lane_id")
                    or target_wp.get("lane_id") != geo.get("to_lane_id")
                    or source_wp.get("direction") != geo.get("direction")
                    or target_wp.get("direction") != geo.get("direction")):
                raise ValueError("scenario road, lane, or direction metadata disagrees with graph")
            pose = config["ego"]["initial_pose"]
            required_edges = config["navigation_request"].get("required_lane_change_edges")
            if required_edges is not None:
                if (not isinstance(required_edges, list) or len(required_edges) < 2
                        or required_edges[0].get("from_waypoint_id") != geo["from_waypoint_id"]
                        or required_edges[0].get("to_waypoint_id") != geo["to_waypoint_id"]):
                    raise ValueError("ordered required edges must begin with the legacy first edge")
                route = create_required_edges_route(
                    graph, (pose["x_m"], pose["y_m"], pose["heading_rad"]),
                    required_edges, geo["goal_waypoint_id"],
                )
            else:
                required_edges = [{"from_waypoint_id": geo["from_waypoint_id"],
                                   "to_waypoint_id": geo["to_waypoint_id"]}]
                route = create_required_edge_route(
                    graph, (pose["x_m"], pose["y_m"], pose["heading_rad"]),
                    geo["from_waypoint_id"], geo["to_waypoint_id"], geo["goal_waypoint_id"],
                )
            route_edges = [(edge.get("from"), edge.get("to"), edge.get("type"))
                           for edge in route["edges"]]
            required_identities = []
            for required in required_edges:
                candidates = [edge for edge in route["edges"]
                              if edge.get("from") == required["from_waypoint_id"]
                              and edge.get("to") == required["to_waypoint_id"]
                              and edge.get("type") in ("change_left", "change_right")]
                edge_type = candidates[0].get("type") if len(candidates) == 1 else None
                required_identities.append((required["from_waypoint_id"],
                                            required["to_waypoint_id"], edge_type))
            positions = [route_edges.index(edge) for edge in required_identities
                         if edge in route_edges]
            ordered_required_edges_present = (
                len(positions) == len(required_identities)
                and positions == sorted(positions)
            )
            route_check = {
                "valid": True,
                "start_waypoint_id": route["start_id"],
                "edge_count": len(route["edges"]),
                "required_edge_count": len(required_identities),
                "required_edge_present": ordered_required_edges_present,
                "required_edges_in_order": ordered_required_edges_present,
                "required_edge_identities": required_identities,
                "map_metadata": graph.get("lane_change_map", {}),
                "source_waypoint": source_wp,
                "target_waypoint": target_wp,
            }
            if not ordered_required_edges_present:
                errors.append("route planner did not retain all required edges in their declared order")
        except (KeyError, TypeError, ValueError, OSError, IndexError) as error:
            errors.append(f"production map route preflight failed: {type(error).__name__}: {error}")
    else:
        errors.append("navigation graph unavailable for route validation")
    return {
        "check_result": "BLOCKED" if errors else "CHECKED",
        "runtime_result": "NOT_RUN",
        "errors": errors,
        "webots_executable": str(WEBOTS_EXE),
        "webots_path_prefix": [str(WEBOTS_HOME / "msys64" / "mingw64" / "bin"),
                               str(controller_python.parent)],
        "webots_home": str(WEBOTS_HOME),
        "webots_version": webots_version,
        "python": dependencies,
        "selected_lane_backend": lane_backend,
        "selected_controller_python": str(controller_python),
        "production_perception_assets": model_asset_status,
        "resource_closure": resource_closure,
        "template_resolution": template_resolution,
        "scene_actor_registry": scene_registry,
        "production_route_check": route_check,
    }


def _scene_actor_registry(world_path: Path) -> dict:
    """Read the city truth publisher's controllerArgs as the runtime registry."""
    source = world_path.read_text(encoding="utf-8", errors="replace")
    candidates = []
    for block in re.findall(r"controllerArgs\s*\[([\s\S]*?)\]", source):
        ids = re.findall(r'"(GRID_PARKED_\d{3})"', block)
        if ids:
            candidates.append(ids)
    if not candidates:
        return {"valid": False, "actor_ids": [],
                "reason": "city publisher controllerArgs not found"}
    ids = max(candidates, key=len)
    duplicate_ids = sorted({name for name in ids if ids.count(name) > 1})
    valid = len(ids) == 58 and len(set(ids)) == 58 and not duplicate_ids
    return {
        "valid": valid,
        "source": "GRID_LANE_CHANGE_TRUTH_SUPERVISOR.controllerArgs",
        "actor_ids": sorted(ids),
        "actor_count": len(ids),
        "duplicate_actor_ids": duplicate_ids,
        "reason": None if valid else "controllerArgs must contain 58 unique GRID_PARKED IDs",
    }


def _workspace_fingerprint(config: dict) -> str:
    paths = [
        REPO / "examples/webots_demo/controllers/lane_change_truth/lane_change_truth.py",
        REPO / "examples/webots_demo/controllers/lane_change_truth/lane_change_scenario_runtime.py",
        REPO / "examples/webots_demo/controllers/group2_demo/group2_demo.py",
        REPO / "examples/webots_demo/controllers/group2_demo/navigation_route_planner.py",
        REPO / "examples/webots_demo/controllers/group2_demo/navigation_advisor.py",
        REPO / "examples/webots_demo/controllers/group2_demo/lane_change_observation.py",
        REPO / "src/group2_autonomy/planning/lane_change.py",
        REPO / config["scene"]["world"], REPO / config["scene"]["policy"],
        REPO / config["scene"]["waypoint_graph"],
    ]
    digest = hashlib.sha256()
    for path in sorted(set(paths), key=lambda item: str(item)):
        digest.update(str(path.relative_to(REPO)).encode("utf-8"))
        digest.update(bytes.fromhex(sha256(path)))
    return digest.hexdigest()


def _terminate_owned_tree(process: subprocess.Popen) -> None:
    if process.poll() is not None:
        return
    try:
        subprocess.run(["taskkill", "/PID", str(process.pid), "/T", "/F"],
                       capture_output=True, text=True, timeout=10, check=False)
    except (OSError, subprocess.TimeoutExpired):
        process.kill()
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=5)


def _webots_command(world_path: Path, *, rendering_enabled: bool,
                    mode: str = "fast", batch: bool = True) -> list[str]:
    if mode not in {"fast", "realtime"}:
        raise ValueError("mode must be 'fast' or 'realtime'")
    command = [str(WEBOTS_EXE), f"--mode={mode}"]
    if not rendering_enabled:
        command.append("--no-rendering")
    if batch:
        command.append("--batch")
    command.extend(["--stdout", "--stderr", "--heartbeat=1000", str(world_path)])
    return command


def _webots_project_cwd(world_path: Path) -> Path:
    """Return the project root that owns the world's ``worlds`` directory.

    The authored grid world is preserved as a byte-identical compatibility copy,
    so the world file's grandparent is not always the project root. Walk up to
    the first directory that contains the controllers the world resolves.
    """
    for parent in world_path.resolve().parents:
        if (parent / "controllers").is_dir():
            return parent
    return world_path.resolve().parent.parent


def run_case(config: dict, output: Path, *, check_only: bool,
             controller_python: Path = DEFAULT_CONTROLLER_PYTHON,
             rendering_enabled: bool = True, mode: str = "fast",
             batch: bool = True, owner_issue: int = 22,
             lock_path: Path | None = None) -> int:
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    run_id = uuid.uuid4().hex
    scenario_path = output / "scenario.json"
    scenario_path.write_text(json.dumps(config, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    navigation_dir = output / "navigation"
    navigation_dir.mkdir()
    trace_path = output / "ego_trace.jsonl"
    controller_python = controller_python.resolve()
    resource_evidence_dir = output / "resource_preflight"
    preflight = _preflight(config, config["scenario_id"], controller_python,
                           resource_evidence_dir)
    preflight_path = output / "preflight.json"
    preflight_path.write_text(json.dumps(preflight, indent=2) + "\n", encoding="utf-8")
    manifest = {
        "issue": 22,
        "shared_runner": "run_issue22_scenario",
        "requesting_issue": owner_issue,
        "run_id": run_id,
        "scenario_id": config["scenario_id"],
        "created_utc": datetime.now(UTC).isoformat(),
        "source_matrix": str((REPO / "examples/webots_demo/scenarios/issue22_city_matrix.json").resolve()),
        "scenario_config": str(scenario_path.resolve()),
        "git": _git_info(),
        "workspace_fingerprint_sha256": _workspace_fingerprint(config),
        "webots_version": preflight.get("webots_version"),
        "webots_executable": str(WEBOTS_EXE),
        "runner_python": {"executable": sys.executable, "version": sys.version},
        "controller_python": preflight.get("python", {}).get("controller_python"),
        "rendering_enabled": rendering_enabled,
        "rendering_mode": "enabled" if rendering_enabled else "disabled",
        "webots_mode": mode,
        "batch": batch,
        "world_sha256": config["scene"]["world_sha256"],
        "policy_sha256": config["scene"]["policy_sha256"],
        "waypoint_graph_sha256": config["scene"]["waypoint_graph_sha256"],
        "scenario_runtime_placements": {
            "ego": config["ego"]["initial_pose"],
            "actors": config.get("actors", []),
            "registered_actor_count": config["actor_registry"]["expected_count"],
            "registered_actor_ids": preflight.get("scene_actor_registry", {}).get("actor_ids", []),
        },
        "preflight": preflight,
        "check_only": check_only,
    }
    (output / "scenario_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    if check_only:
        print(json.dumps({"output": str(output), "check_result": preflight["check_result"],
                          "runtime_result": "NOT_RUN", "errors": preflight["errors"]}, indent=2))
        return 0 if preflight["check_result"] == "CHECKED" else 2
    if preflight["check_result"] != "CHECKED":
        summary = {
            "issue": 22,
            "run_id": run_id,
            "scenario_id": config["scenario_id"],
            "status": "BLOCKED",
            "runtime_status": "NOT_RUN",
            "reason": "scenario preflight has unresolved runtime dependencies",
            "preflight": preflight,
            "evidence": str(output),
        }
        (output / "acceptance_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        print(json.dumps({"output": str(output), "status": "BLOCKED",
                          "runtime_status": "NOT_RUN", "errors": preflight["errors"]}, indent=2))
        return 2

    env = os.environ.copy()
    env["WEBOTS_HOME"] = str(WEBOTS_HOME)
    env["PYTHONPATH"] = os.pathsep.join((str(REPO / "src"), str(CONTROLLER_PYTHON),
                                         str(CONTROLLER_PATH), env.get("PYTHONPATH", "")))
    webots_bin = str(WEBOTS_HOME / "msys64" / "mingw64" / "bin")
    env["PATH"] = os.pathsep.join((webots_bin, str(controller_python.parent),
                                   env.get("PATH", "")))
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    env["WEBOTS_CONTROLLER_PATH"] = str(CONTROLLER_PATH)
    env["ISSUE22_STARTUP_LOG_DIR"] = str(output / "controller_startup")
    env["LANE_CHANGE_CONTROLLER_PYTHON"] = str(controller_python)
    env["LANE_CHANGE_TEST_MODE"] = "1"
    env["LANE_CHANGE_SCENARIO_CONFIG"] = str(scenario_path)
    env["LANE_CHANGE_RUN_DIR"] = str(output)
    env["LANE_CHANGE_NAV_RUNTIME_DIR"] = str(navigation_dir)
    env["LANE_CHANGE_RUN_ID"] = run_id
    env["LANE_CHANGE_SCENARIO_ID"] = config["scenario_id"]
    env["LANE_CHANGE_TRACE_PATH"] = str(trace_path)
    env["LANE_CHANGE_TEST_SPEED_MPS"] = str(config["ego"]["target_speed_mps"])
    yolo_asset = preflight.get("production_perception_assets", {}).get("yolo_model", {}).get("path")
    if yolo_asset:
        env["ELEC5308_YOLO_MODEL"] = str(Path(yolo_asset).resolve())
    world_path = (REPO / config["scene"]["world"]).resolve()
    command = _webots_command(world_path, rendering_enabled=rendering_enabled,
                              mode=mode, batch=batch)
    webots_cwd = _webots_project_cwd(world_path)
    (output / "command.json").write_text(json.dumps({
        "argv": command,
        "cwd": str(webots_cwd),
        "controller_python": str(controller_python),
        "launch_profile": {"mode": mode, "batch": batch,
                            "rendering_enabled": rendering_enabled,
                            "scenario_test_mode": True},
        "environment_overrides": {
            "WEBOTS_HOME": str(WEBOTS_HOME),
            "WEBOTS_CONTROLLER_PATH": str(CONTROLLER_PATH),
            "PYTHONDONTWRITEBYTECODE": "1",
        },
    }, indent=2) + "\n", encoding="utf-8")
    timed_out = False
    exit_code = None
    root_pid = None
    controller_dirs = [CONTROLLER_PATH / "group2_demo", CONTROLLER_PATH / "lane_change_truth",
                       CONTROLLER_PATH / "city_traffic_lights"]
    # Ownership must be held before the first shared-config write and until the
    # owned process tree has exited and runtime.ini has been restored.
    lock = workstation_lock.WorkstationLock(
        issue=owner_issue, run_id=run_id,
        **({"path": Path(lock_path)} if lock_path is not None else {}),
    )
    try:
        lock_owner = lock.acquire()
    except workstation_lock.WorkstationBusy as busy:
        record = busy.as_record() | {"requesting_issue": owner_issue, "run_id": run_id,
                                     "runtime_status": "NOT_RUN",
                                     "runtime_ini_modified": False}
        (output / "workstation_busy.json").write_text(json.dumps(record, indent=2) + "\n",
                                                      encoding="utf-8")
        print(json.dumps({"output": str(output), **record}, indent=2))
        return workstation_lock.BUSY_EXIT_CODE
    started_at = time.time()
    process = None
    try:
        with (
            temporary_controller_python(controller_dirs, controller_python,
                                        output / "runtime_ini_overrides.json"),
            (output / "webots_stdout.log").open("x", encoding="utf-8", errors="replace") as stdout,
            (output / "webots_stderr.log").open("x", encoding="utf-8", errors="replace") as stderr,
        ):
            try:
                process = subprocess.Popen(command, cwd=webots_cwd, env=env, stdout=stdout,
                                           stderr=stderr,
                                           creationflags=getattr(subprocess,
                                                                 "CREATE_NEW_PROCESS_GROUP", 0))
                root_pid = process.pid
                try:
                    exit_code = process.wait(timeout=float(config["limits"]["wall_time_s"]))
                except subprocess.TimeoutExpired:
                    timed_out = True
                    _terminate_owned_tree(process)
                    exit_code = process.returncode
            except OSError as error:
                stderr.write(f"Webots launch failed: {type(error).__name__}: {error}\n")
                exit_code = -1
            finally:
                # Any other exit (e.g. KeyboardInterrupt) still stops only our
                # own tree before runtime.ini is restored and the lock released.
                if process is not None and process.poll() is None:
                    _terminate_owned_tree(process)
    finally:
        lock_release = lock.release()
    process_record = {
        "argv": command,
        "cwd": str(webots_cwd),
        "started_at_utc": datetime.fromtimestamp(started_at, UTC).isoformat(),
        "wall_time_s": time.time() - started_at,
        "wall_time_limit_s": config["limits"]["wall_time_s"],
        "rendering_enabled": rendering_enabled,
        "timed_out": timed_out,
        "exit_code": exit_code,
        "root_pid": root_pid,
        "controller_pid_handshakes": sorted({
            row.get("pid")
            for log in (output / "controller_startup").glob("*.jsonl")
            for row in _read_stage_jsonl(log)
            if isinstance(row.get("pid"), int)
        }),
        "only_owned_process_tree_terminated": timed_out,
        "workstation_lock": {"path": str(lock.path), "owner": lock_owner,
                             "release": lock_release, "events": lock.events},
    }
    (output / "process.json").write_text(json.dumps(process_record, indent=2) + "\n", encoding="utf-8")
    verifier_command = [sys.executable, str(REPO / "examples/webots_demo/tools/verify_issue22_scenario.py"),
                        "--run-dir", str(output)]
    verification = subprocess.run(verifier_command, cwd=REPO, env=env, capture_output=True,
                                  text=True, timeout=30, check=False)
    (output / "verifier_stdout.log").write_text(verification.stdout, encoding="utf-8")
    (output / "verifier_stderr.log").write_text(verification.stderr, encoding="utf-8")
    print(json.dumps({"output": str(output), "process": process_record,
                      "verifier_exit_code": verification.returncode,
                      "verifier_summary": str(output / "acceptance_summary.json")}, indent=2))
    return verification.returncode


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", required=True, type=Path, help="Issue #22 JSON scenario matrix")
    parser.add_argument("--case", required=True, help="scenario_id entry in the matrix")
    parser.add_argument("--output", required=True, type=Path, help="new, exclusive run evidence directory")
    parser.add_argument("--check-only", action="store_true", help="validate config/dependencies without launching Webots")
    parser.add_argument("--rendering", action=argparse.BooleanOptionalAction, default=True,
                        help="enable or disable Webots rendering (enabled by default)")
    parser.add_argument("--mode", choices=("fast", "realtime"), default="fast",
                        help="Webots execution mode (default preserves legacy fast mode)")
    parser.add_argument("--batch", action=argparse.BooleanOptionalAction, default=True,
                        help="enable or disable batch mode (default preserves legacy behavior)")
    parser.add_argument("--controller-python", type=Path,
                        default=Path(os.environ.get("ISSUE22_CONTROLLER_PYTHON",
                                                   str(DEFAULT_CONTROLLER_PYTHON))),
                        help="Python executable bound to Webots controller processes")
    args = parser.parse_args()
    matrix_path = args.scenario if args.scenario.is_absolute() else (REPO / args.scenario).resolve()
    matrix, config = _load_case(matrix_path, args.case)
    config["scene"] = matrix["scene"]
    errors = _validate_case(config, args.case)
    if errors:
        raise SystemExit("Invalid scenario:\n" + "\n".join(f"- {error}" for error in errors))
    output = args.output if args.output.is_absolute() else (REPO / args.output).resolve()
    return run_case(config, output, check_only=args.check_only, owner_issue=22,
                    controller_python=args.controller_python,
                    rendering_enabled=args.rendering, mode=args.mode, batch=args.batch)


if __name__ == "__main__":
    raise SystemExit(main())
