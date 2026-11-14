"""Load the profile x destination coverage matrix (UI/runtime contract)."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

try:
    from . import destination_routes
except ImportError:  # pragma: no cover - direct-import test path
    import destination_routes

WEBOTS = Path(__file__).resolve().parents[2]
MATRIX_PATH = WEBOTS / "waypoints" / "vision_navigation_coverage.json"
#: The generated exit-selection graph is a different graph with its own driving
#: matrix.  It is never silently read from the base matrix.
V2_MATRIX_PATH = WEBOTS / "waypoints" / "vision_navigation_coverage_v2.json"


def matrix_path_for_graph(graph: dict) -> Path:
    """Coverage file that belongs to this graph identity."""
    if graph.get("junction_connections"):
        return V2_MATRIX_PATH
    return MATRIX_PATH


def load_matrix(path: Path | None = None) -> dict[str, Any] | None:
    try:
        return json.loads(Path(path or MATRIX_PATH).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def load_profile_coverage(graph_sha256: str, profile_id: str,
                          path: Path | None = None) -> dict[str, Any]:
    """Return the destinations map for one profile, or an empty dict.

    A graph hash or rule-version mismatch is a stale matrix: return no evidence
    instead of guessing from another map.
    """
    matrix = load_matrix(path)
    if not matrix or matrix.get("schema") != "vision_navigation_coverage/v1":
        return {}
    graph = matrix.get("graph") or {}
    rules = matrix.get("rules") or {}
    if graph_sha256 and graph.get("sha256") != graph_sha256:
        return {}
    if rules.get("parking_exit_policy") != destination_routes.PARKING_EXIT_POLICY:
        return {}
    profile = (matrix.get("profiles") or {}).get(profile_id)
    if not profile:
        return {}
    return dict(profile.get("destinations") or {})


def destination_record(coverage: dict[str, Any], destination_id: str) -> dict[str, Any] | None:
    record = coverage.get(destination_id)
    return record if isinstance(record, dict) else None


def is_available(coverage: dict[str, Any], destination_id: str) -> bool:
    record = destination_record(coverage, destination_id)
    return bool(record and record.get("status") == "drive_verified"
                and record.get("available"))


def reason_for(coverage: dict[str, Any], destination_id: str) -> str | None:
    record = destination_record(coverage, destination_id)
    if record is None:
        return None
    return str(record.get("reason") or record.get("status") or "unavailable")
