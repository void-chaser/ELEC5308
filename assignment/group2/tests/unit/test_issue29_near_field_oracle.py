"""Unit tests for the issue #29 round-3 near-field oracle (N1)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
EVIDENCE = REPO / "docs" / "issue29-evidence" / "issue29-round3-20261023-c1"
if str(EVIDENCE) not in sys.path:
    sys.path.insert(0, str(EVIDENCE))

import near_field_oracle as oracle

EGO_XY = (-151.750001, -82.4571)
HEADING = 1.570796
ACTOR_XY = (-151.749998, -74.4571)  # 8.0 m straight ahead


def row(simulation_time_s, gap_actor_offset, speed_target):
    return {
        "simulation_time_s": simulation_time_s,
        "ego_position_xy_m": [EGO_XY[0], EGO_XY[1] + gap_actor_offset],
        "ego_heading_rad": HEADING,
        "ego_speed_mps": 0.0,
        "speed_limit_sources": {"obstacles_mps": speed_target},
    }


def write_case(tmp_path, rows, actor_xy=ACTOR_XY):
    scenario = {
        "actors": [{
            "def": "GRID_PARKED_001",
            "position": {"x_m": actor_xy[0], "y_m": actor_xy[1],
                         "heading_rad": HEADING},
        }],
    }
    trace = tmp_path / "trace.jsonl"
    trace.write_text("".join(json.dumps(item) + "\n" for item in rows), encoding="utf-8")
    scenario_path = tmp_path / "scenario.json"
    scenario_path.write_text(json.dumps(scenario), encoding="utf-8")
    return trace, scenario_path


def test_the_prius_rear_face_is_seventy_centimetres_behind_its_origin() -> None:
    geometry = oracle.bumper_gap(row(0.0, 0.0, 25.0), ACTOR_XY, HEADING,
                                 oracle.FOOTPRINTS["ToyotaPriusSimple"])

    assert geometry["along_to_actor_origin_m"] == pytest.approx(8.0, abs=1e-6)
    assert geometry["rear_face_m"] == pytest.approx(7.30, abs=1e-6)
    assert geometry["bumper_gap_m"] == pytest.approx(7.30 - 3.6775, abs=1e-6)


def test_the_scenario_starts_inside_the_stop_band() -> None:
    """The 8 m placement is already 1.38 m inside the 5 m clearance threshold."""
    geometry = oracle.bumper_gap(row(0.0, 0.0, 25.0), ACTOR_XY, HEADING,
                                 oracle.FOOTPRINTS["ToyotaPriusSimple"])

    assert geometry["bumper_gap_m"] < 5.0
    assert geometry["bumper_gap_m"] == pytest.approx(3.6225, abs=1e-6)


def test_oracle_passes_a_stop_with_a_two_metre_gap(tmp_path) -> None:
    rows = [
        row(0.0, 0.0, 25.0),
        row(0.1, 0.0, 0.0),
        row(0.2, 0.0, 0.0),
    ]
    trace, scenario = write_case(tmp_path, rows)

    report = oracle.evaluate(trace, scenario)

    assert report["verdicts"]["no_contact"] is True
    assert report["verdicts"]["stop_gap_at_least_2m"] is True
    assert report["verdicts"]["stop_not_released"] is True
    assert report["first_stop"]["bumper_gap_m"] == pytest.approx(3.6225, abs=1e-6)


def test_oracle_fails_a_contact(tmp_path) -> None:
    rows = [
        row(0.0, 0.0, 25.0),
        row(0.1, 4.0, 25.0),  # the ego closed 4 m: the bumper is inside the car
    ]
    trace, scenario = write_case(tmp_path, rows)

    report = oracle.evaluate(trace, scenario)

    assert report["verdicts"]["no_contact"] is False


def test_oracle_fails_a_released_stop(tmp_path) -> None:
    rows = [
        row(0.0, 0.0, 25.0),
        row(0.1, 0.0, 0.0),
        row(0.2, 0.0, 25.0),
    ]
    trace, scenario = write_case(tmp_path, rows)

    report = oracle.evaluate(trace, scenario)

    assert report["verdicts"]["stop_not_released"] is False
    assert report["released_after_stop"]["simulation_time_s"] == pytest.approx(0.2)


def test_oracle_fails_a_stop_that_is_too_close(tmp_path) -> None:
    # The ego is 6.0 m from the actor origin: rear face 5.3 m, gap 1.62 m.
    rows = [
        row(0.0, 2.0, 25.0),
        row(0.1, 2.0, 0.0),
    ]
    trace, scenario = write_case(tmp_path, rows)

    report = oracle.evaluate(trace, scenario)

    assert report["verdicts"]["stop_gap_at_least_2m"] is False
