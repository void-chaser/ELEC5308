"""Regression coverage for the scorecard's evidence and safety semantics."""

import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from group2_autonomy.scoring import (
    RUBRIC,
    ScoringTraceRecorder,
    measurements_from_perception,
    measurements_from_runs,
    measurements_from_traces,
    score_measurements,
)


class ScoringTests(unittest.TestCase):
    def test_weights_and_pending_evidence(self):
        self.assertEqual(sum(item.weight for item in RUBRIC), 100)
        card = score_measurements({"pedestrian_f1": {
            "value": .675, "evidence_source": "labelled.json"
        }})
        self.assertEqual(card["verified_weight"], 5)
        self.assertAlmostEqual(card["verified_score"], 2.5)
        self.assertEqual(card["pending_weight"], 95)
        self.assertIsNone(card["final_score"])
        self.assertIsNone(card["passed"])

    def test_complete_score_and_safety_gate_are_separate(self):
        measurements = {item.key: {
            "value": item.full_at, "evidence_source": "frozen-test-set"
        } for item in RUBRIC}
        safe = {"pedestrian_collisions": 0, "serious_collisions": 0,
                "red_light_violations": 0}
        card = score_measurements(measurements, safety_events=safe)
        self.assertEqual(card["final_score"], 100)
        self.assertTrue(card["passed"])
        unsafe = {**safe, "pedestrian_collisions": 1}
        card = score_measurements(measurements, safety_events=unsafe)
        self.assertEqual(card["final_score"], 100)
        self.assertEqual(card["safety_gate"], "failed")
        self.assertFalse(card["passed"])
        with self.assertRaises(ValueError):
            score_measurements(measurements, safety_events={
                **safe, "pedestrian_collisions": -1,
            })
        with self.assertRaises(TypeError):
            score_measurements(measurements, safety_events={
                **safe, "pedestrian_collisions": True,
            })

    def test_bad_or_untraceable_measurement_rejected(self):
        with self.assertRaises(ValueError):
            score_measurements({"pedestrian_f1": {"value": .8}})
        with self.assertRaises(ValueError):
            score_measurements({"pedestrian_f1": {
                "value": 1.2, "evidence_source": "bad"
            }})
        with self.assertRaises(ValueError):
            score_measurements({"not_a_metric": {"value": 1,
                                                  "evidence_source": "bad"}})

    def test_perception_report_requires_labels(self):
        self.assertEqual(measurements_from_perception({"labelled_frames": 0}, "x"), {})
        report = {
            "labelled_frames": 10,
            "hazard_labelled_frames": 10,
            "per_class": {"pedestrian": {"tp": 8, "fp": 2, "fn": 2}},
            "hazards": {"precision": .8, "recall": .9},
        }
        values = measurements_from_perception(report, "labelled.json")
        self.assertAlmostEqual(values["pedestrian_f1"]["value"], .8)
        self.assertEqual(values["hazard_recall"]["value"], .9)
        self.assertNotIn("light_state_f1", values)

    def test_run_truth_preserves_missing_and_no_opportunity(self):
        runs = [{
            "collision_count": 0,
            "near_miss_count": 0,
            "arrived": True,
            "program_completed": True,
            "checkpoints_passed": 2,
            "checkpoints_total": 2,
            "turns_correct": 1,
            "turns_total": 1,
            "red_light_events": 0,
            "red_light_violations": 0,
        }]
        values = measurements_from_runs(runs, "truth.jsonl")
        self.assertEqual(values["collision_free_rate"]["value"], 1)
        self.assertEqual(values["checkpoint_pass_rate"]["value"], 1)
        self.assertNotIn("red_light_compliance", values)
        self.assertNotIn("onroad_distance_rate", values)
        runs[0]["red_light_events"] = 1
        runs[0]["red_light_violations"] = 1
        values = measurements_from_runs(runs, "truth.jsonl")
        self.assertEqual(values["red_light_compliance"]["value"], 0)

    def test_trace_is_passive_and_never_overwrites(self):
        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / "trace.jsonl"
            recorder = ScoringTraceRecorder(destination)
            state = SimpleNamespace(timestamp=1, position=(1, 2), heading_rad=.1,
                                    speed_mps=3, yaw_rate_rad_s=.2)
            path = SimpleNamespace(waypoints=((0, 0), (5, 1)), target_speed_mps=4)
            command = SimpleNamespace(steering=.1, throttle=.2, brake=0)
            recorder.record(state, path, command, cycle_ms=12)
            recorder.close()
            item = json.loads(destination.read_text(encoding="utf-8"))
            self.assertEqual(item["target_speed_mps"], 4)
            self.assertEqual(item["planned_waypoints_local_m"], [[0, 0], [5, 1]])
            self.assertEqual(command.steering, .1)
            with self.assertRaises(FileExistsError):
                ScoringTraceRecorder(destination)

    def test_trace_normalizes_numpy_scalars_and_rejects_nonfinite_values(self):
        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / "trace.jsonl"
            recorder = ScoringTraceRecorder(destination)
            state = SimpleNamespace(
                timestamp=np.float32(1), position=(np.float32(1), np.float32(2)),
                heading_rad=np.float32(.1), speed_mps=np.float32(3),
                yaw_rate_rad_s=np.float32(.2),
            )
            path = SimpleNamespace(
                waypoints=((np.float32(0), np.float32(0)),),
                target_speed_mps=np.float32(4),
            )
            command = SimpleNamespace(
                steering=np.float32(.1), throttle=np.float32(.2), brake=np.float32(0),
            )
            recorder.record(state, path, command, cycle_ms=12)
            state.speed_mps = np.float32("nan")
            with self.assertRaises(ValueError):
                recorder.record(state, path, command, cycle_ms=12)
            recorder.close()

            rows = destination.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(rows), 1)
            item = json.loads(rows[0])
            self.assertEqual(item["position_m"], [1.0, 2.0])
            self.assertEqual(item["planned_waypoints_local_m"], [[0.0, 0.0]])
            self.assertEqual(item["target_speed_mps"], 4.0)

    def test_trace_derives_control_and_runtime_without_truth_claims(self):
        rows = [
            {"timestamp": float(t), "speed_mps": 3.0, "target_speed_mps": 3.0,
             "steering": 0.1, "yaw_rate_rad_s": 0.2, "cycle_ms": 16.0}
            for t in range(4)
        ]
        values = measurements_from_traces([rows], "trace.jsonl", step_ms=32)
        self.assertEqual(values["speed_error_p95_mps"]["value"], 0)
        self.assertEqual(values["steering_rate_p95_per_s"]["value"], 0)
        self.assertEqual(values["cycle_time_ratio_p95"]["value"], .5)
        self.assertAlmostEqual(values["lateral_accel_p95_mps2"]["value"], .6)
        self.assertEqual(values["longitudinal_jerk_p95_mps3"]["value"], 0)
        self.assertNotIn("collision_free_rate", values)


if __name__ == "__main__":
    unittest.main()
