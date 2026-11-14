"""Signal-phase regression for both Webots controllers without importing Webots."""

import ast
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
CONTROLLERS = ROOT / "examples" / "webots_demo" / "controllers"


def pure_phase(controller_dir):
    """Compile just the pure phase function; Webots Robot is not required."""
    source = (CONTROLLERS / controller_dir / (controller_dir + ".py")).read_text(encoding="utf-8")
    module = ast.parse(source)
    definitions = [n for n in module.body
                   if isinstance(n, ast.FunctionDef) and n.name == "signal_phase"]
    assert len(definitions) == 1
    namespace = {}
    # The source is restricted to the repository's own Webots controllers.
    # Only the extracted signal_phase definition is compiled for this test.
    exec(  # noqa: S102
        compile(
            ast.Module(body=definitions, type_ignores=[]),
            str(controller_dir),
            "exec",
        ),
        namespace,
    )
    return namespace["signal_phase"]


@pytest.mark.parametrize("controller_dir", ["city_traffic_lights", "test_traffic_lights"])
def test_safe_5_green_2_yellow_7_red_cycle(controller_dir):
    config = json.loads((CONTROLLERS / controller_dir /
                         "traffic_light_config.json").read_text(encoding="utf-8"))
    phase = pure_phase(controller_dir)
    assert config["north_south_green_s"] == 5
    assert config["east_west_green_s"] == 5
    assert config["yellow_s"] == 2
    assert config["all_red_s"] == 0
    assert phase(0, config) == ("green", "red")
    assert phase(4.99, config) == ("green", "red")
    assert phase(5.0, config) == ("yellow", "red")
    assert phase(6.99, config) == ("yellow", "red")
    assert phase(7.0, config) == ("red", "green")
    assert phase(11.99, config) == ("red", "green")
    assert phase(12.0, config) == ("red", "yellow")
    assert phase(13.99, config) == ("red", "yellow")
    assert phase(14.0, config) == ("green", "red")
    for n in range(280):
        ns, ew = phase(n / 20, config)
        assert not (ns == "green" and ew != "red")
        assert not (ew == "green" and ns != "red")
        assert not (ns == "yellow" and ew != "red")
        assert not (ew == "yellow" and ns != "red")
