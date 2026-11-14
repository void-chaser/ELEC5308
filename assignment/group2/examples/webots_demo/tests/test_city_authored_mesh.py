"""Evidence that authored world meshes are independently pinned and unchanged."""
from __future__ import annotations

import hashlib
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TOOLS = ROOT / "examples" / "webots_demo" / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))


def test_authored_fixture_is_independent_and_matches_world():
    from authored_city_mesh import OVERRIDDEN_LAYERS, read_authored_manifest, shape_span
    world = ROOT / "examples/webots_demo/worlds/group2_city_demo_baseline.wbt"
    manifest = read_authored_manifest()
    assert hashlib.sha256(world.read_bytes()).hexdigest() == manifest["source_world_sha256"]
    source = world.read_text(encoding="utf-8")
    for layer in OVERRIDDEN_LAYERS:
        start,end = shape_span(source, layer)
        assert source[start:end] == manifest["shapes"][layer]["text"]


def test_world_generator_uses_authored_mesh_layers_without_loading_world():
    from authored_city_mesh import MANIFEST, apply_authored_city_mesh
    from generate_grid_roads import build_roads, world_text
    assert MANIFEST.is_file()
    roads, intersections = build_roads()
    generated = world_text("intersections", roads, intersections)
    checked = apply_authored_city_mesh(generated)
    assert checked == generated
