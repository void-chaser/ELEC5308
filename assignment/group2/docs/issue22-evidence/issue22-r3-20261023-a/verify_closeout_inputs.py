"""Fail-closed validation of the stored final-world scan coverage and raw inputs."""
import hashlib
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
EXPECTED = {
    "r2": {"dynamic_rear_ttc_F_left", "dynamic_rear_ttc_B_right",
           "remove_registered_actor_during_execution_B_left", "publisher_pause_before_edge_execution_F",
           "wrong_channel_during_execution_B_right", "insert_unregistered_vehicle_during_execution_F_right",
           "out_of_order_sequence_F_left", "conflicting_duplicate_sequence_B_left",
           "open_lane_B_left", "adjacent_lane_actor_F_left"},
    "r3": {"front_and_rear_far_F_left", "front_and_rear_far_B_right", "front_gap_below_15_B_right",
           "rear_gap_below_15_F_right", "publisher_pause_during_execution_B_left", "normal_F_left"},
}
WORLD = "aa689ec12ebf9f7c9c1f3a1d740796ce59770e79cdef071fedaa5121815ef22b"
MATRIX = "ff2f43e4c1b9a6d401654009413f32932e8fae576b967d9a00ae9a8312df7aa3"
spec = importlib.util.spec_from_file_location("scan_r3", Path(__file__).with_name("scan_unsafe_authorizations_r3.py"))
scanner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scanner)
results = []
for round_id, expected in EXPECTED.items():
    directory = ROOT / f"docs/issue22-evidence/issue22-{round_id}-20261023-a"
    scan = json.loads((directory / f"unsafe_authorization_scan_{round_id}.json").read_text(encoding="utf-8-sig"))
    assert scan["matrix_sha256"] == MATRIX
    assert scan["runs_scanned"] == len(scan["runs"]) == len(expected)
    assert {run["scenario_id"] for run in scan["runs"]} == expected
    assert scan["total_unsafe_authorizations"] == 0
    for run in scan["runs"]:
        assert run["verifier_status"] == "PASS" and run["unsafe_authorization_rows"] == 0
        run_dir = ROOT / run["run_dir"]
        if run["scenario_id"] == "normal_F_left":
            run_dir = run_dir / "webots"
        files = {}
        for name in ("ego_trace.jsonl", "publisher_packets.jsonl", "scenario_manifest.json"):
            path = run_dir / name
            assert path.is_file() and path.stat().st_size > 0, path
            raw = path.read_bytes()
            files[name] = {"sha256": hashlib.sha256(raw).hexdigest(), "bytes": len(raw)}
            if name.endswith("jsonl"):
                rows = [json.loads(line) for line in raw.decode("utf-8-sig").splitlines() if line.strip()]
                assert rows and all(isinstance(row, dict) for row in rows), path
                files[name]["rows"] = len(rows)
                if name == "ego_trace.jsonl":
                    assert len(rows) == run["trace_rows"], path
                    authorizations = [row for row in rows if scanner.authorized(row)]
                    assert len(authorizations) == run["authorization_rows"], path
                    assert not any(scanner.violations(row) for row in authorizations), path
        manifest = json.loads((run_dir / "scenario_manifest.json").read_text(encoding="utf-8-sig"))
        encoded = json.dumps(manifest)
        assert WORLD in encoded, run_dir
        results.append({"scenario": run["scenario_id"], "head": run["head"], "files": files})
report = {"result": "PASS", "runs": len(results), "nonemptyTraces": len(results),
          "malformedJsonLines": 0, "recordedUnsafeAuthorizations": 0,
          "worldSha256": WORLD, "matrixSha256": MATRIX, "validatedInputs": results}
output = Path(__file__).with_name("closeout_input_validation.json")
output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
print(json.dumps({k: v for k, v in report.items() if k != "validatedInputs"}, indent=2))
