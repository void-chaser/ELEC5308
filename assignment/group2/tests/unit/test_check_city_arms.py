"""The city behaviour gate judges the driving window, never the whole recording."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from scripts.perf import check_city_arms

REPO = Path(__file__).resolve().parents[2]
REAL_EVIDENCE = REPO / "docs" / "perf-evidence" / "20261104-city-rtf-ab"


def _run(
    root: Path,
    run_id: str,
    *,
    arm: str = "BASE",
    mileage_m: float = 377.3258,
    driving_share: float | None = 1.0,
    whole_window_share: float | None = 0.3967,
    hard_stops: int = 0,
    final_speed: float = 1e-12,
    final_target: float = 0.0,
    route_accepted: bool = True,
    killed: bool = True,
    include_driving_share: bool = True,
) -> Path:
    """Write one minimal run.json and return its directory."""
    telemetry = {
        "mileage_m": mileage_m,
        "speed_above_1mps_share": whole_window_share,
        "hard_stop_samples": hard_stops,
        "final_speed_mps": final_speed,
        "final_target_speed_mps": final_target,
    }
    if include_driving_share:
        telemetry["driving_moving_share"] = driving_share
    report = {
        "run_id": run_id,
        "arm": arm,
        "phases": {"route_accepted": route_accepted, "stopped_by": "sim_time"},
        "killed_after_target_sim_time": killed,
        "telemetry": telemetry,
        "rtf": {"rtf": 0.5},
    }
    directory = root / "runs" / run_id
    directory.mkdir(parents=True)
    (directory / "run.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    return directory


def _checks(report: dict) -> dict:
    return report["runs"][0]["checks"]


def test_whole_window_share_is_reference_and_never_judged(tmp_path: Path) -> None:
    """loop-base-01: the parked tail drags the whole-window share down to 0.397."""
    _run(tmp_path, "loop-base-01", whole_window_share=0.39669421487603307,
         driving_share=1.0)

    report = check_city_arms.build_report(tmp_path)
    run = report["runs"][0]

    assert run["verdict"] == "PASS"
    assert _checks(report)["moving_share_driving"]["passed"] is True
    assert _checks(report)["moving_share_driving"]["actual"] == 1.0
    # The whole-recording value survives only as a reference.
    assert run["reference"]["speed_above_1mps_share"] == pytest.approx(
        0.39669421487603307)
    # It is not a check, and the old contradictory key is gone for good.
    assert not any("speed_above_1mps_share" in name for name in run["checks"])
    assert "speed_above_1mps_share_ge_0_80" not in json.dumps(report)


def test_abq_first_base_has_the_same_split(tmp_path: Path) -> None:
    """abq-1-base: 0.662 whole-window against 1.000 over the driving window."""
    _run(tmp_path, "abq-1-base", whole_window_share=0.6619718309859155,
         driving_share=1.0)

    report = check_city_arms.build_report(tmp_path)
    run = report["runs"][0]

    assert run["verdict"] == "PASS"
    assert run["reference"]["speed_above_1mps_share"] == pytest.approx(
        0.6619718309859155)
    assert _checks(report)["moving_share_driving"]["actual"] == 1.0
    assert _checks(report)["moving_share_driving"]["passed"] is True


def test_a_low_driving_share_fails(tmp_path: Path) -> None:
    """The judged field must be able to fail: a car that stalls while driving."""
    _run(tmp_path, "ab-9-opt", driving_share=0.50, whole_window_share=0.99)

    run = check_city_arms.build_report(tmp_path)["runs"][0]

    assert run["verdict"] == "FAIL"
    assert run["failed_checks"] == ["moving_share_driving"]
    assert run["checks"]["moving_share_driving"]["passed"] is False


def test_missing_driving_share_fails_instead_of_passing(tmp_path: Path) -> None:
    """An absent field cannot be silently treated as satisfied."""
    _run(tmp_path, "ab-10-opt", include_driving_share=False)

    run = check_city_arms.build_report(tmp_path)["runs"][0]

    assert run["verdict"] == "FAIL"
    assert "moving_share_driving" in run["failed_checks"]
    assert run["checks"]["moving_share_driving"]["actual"] is None


def test_gate_group_needs_fifty_metres_and_long_group_needs_three_hundred(
    tmp_path: Path,
) -> None:
    """The integrity gate is cut short; a 70 s run must cover the route."""
    _run(tmp_path, "gate-base-01", mileage_m=60.0, final_speed=5.7,
         final_target=6.0)
    _run(tmp_path, "ab-11-base", mileage_m=60.0, arm="BASE")

    report = {run["run_id"]: run for run in check_city_arms.build_report(tmp_path)["runs"]}

    assert report["gate-base-01"]["group"] == "gate"
    assert report["gate-base-01"]["checks"]["moved_m"]["threshold"] == 50.0
    assert report["gate-base-01"]["verdict"] == "PASS"
    assert report["ab-11-base"]["group"] == "long"
    assert report["ab-11-base"]["checks"]["moved_m"]["threshold"] == 300.0
    assert report["ab-11-base"]["verdict"] == "FAIL"
    assert report["ab-11-base"]["failed_checks"] == ["moved_m"]


def test_cut_run_counts_as_ended_only_while_still_driving(tmp_path: Path) -> None:
    """A budget cut is fine only if the car was moving when the budget expired."""
    _run(tmp_path, "gate-base-02", mileage_m=263.0, final_speed=5.73,
         final_target=6.0)
    _run(tmp_path, "gate-base-03", mileage_m=263.0, final_speed=0.0,
         final_target=6.0, arm="BASE")

    report = {run["run_id"]: run for run in check_city_arms.build_report(tmp_path)["runs"]}

    assert report["gate-base-02"]["checks"]["end_state_ok"]["basis"] == (
        "truncated_while_driving_by_design")
    assert report["gate-base-02"]["verdict"] == "PASS"
    assert report["gate-base-03"]["checks"]["end_state_ok"]["basis"] == "stalled"
    assert report["gate-base-03"]["verdict"] == "FAIL"


def test_hard_stop_and_route_rejection_fail(tmp_path: Path) -> None:
    _run(tmp_path, "ab-12-base", hard_stops=2, route_accepted=False)

    run = check_city_arms.build_report(tmp_path)["runs"][0]

    assert run["verdict"] == "FAIL"
    assert set(run["failed_checks"]) == {"no_hard_stops", "route_accepted"}


def test_output_is_byte_stable(tmp_path: Path) -> None:
    """Two runs over the same evidence must produce identical bytes."""
    _run(tmp_path, "ab-13-base")
    _run(tmp_path, "ab-14-opt", arm="OPT")

    first = json.dumps(check_city_arms.build_report(tmp_path), indent=2, sort_keys=True)
    second = json.dumps(check_city_arms.build_report(tmp_path), indent=2, sort_keys=True)

    assert first == second
    payload = json.loads(first)
    assert [run["run_id"] for run in payload["runs"]] == ["ab-13-base", "ab-14-opt"]


@pytest.mark.skipif(not REAL_EVIDENCE.is_dir(), reason="city A/B evidence not checked out")
def test_committed_city_evidence_passes_the_gate() -> None:
    """The 31 measured runs are all healthy under the new criteria."""
    report = check_city_arms.build_report(REAL_EVIDENCE)

    assert report["summary"]["total"] == 31
    assert report["summary"]["failed"] == 0
    by_id = {run["run_id"]: run for run in report["runs"]}
    loop = by_id["loop-base-01"]
    assert loop["reference"]["speed_above_1mps_share"] == pytest.approx(
        0.39669421487603307, abs=1e-6)
    assert loop["checks"]["moving_share_driving"]["actual"] == pytest.approx(1.0)
    assert by_id["abq-1-base"]["reference"]["speed_above_1mps_share"] == pytest.approx(
        0.6619718309859155, abs=1e-6)
    assert all(run["checks"]["moved_m"]["passed"] for run in report["runs"])
