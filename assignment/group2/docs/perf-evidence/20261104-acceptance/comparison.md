# issue-21 acceptance: BASE vs OPT

Verdict: **PASS**

| field | BASE | OPT | agreement |
| --- | --- | --- | --- |
| publisher packets | 6000 | 6000 | same |
| publisher observed Hz | 100.000 | 100.000 | same |
| sequence range | 0..5999 | 0..5999 | same |
| sequence contiguous | True | True | same |
| duplicate timestamps | 0 | 0 | same |
| packet age median s | 0.0100 | 0.0100 | same |
| packet age p95 s | 0.0100 | 0.0100 | same |
| packet age max s | 0.0100 | 0.0100 | same |
| packet age samples | 1056 | 1056 | same |
| lane change accepted s | 7.700 | 7.700 | same |
| lane change completed s | 12.570 | 12.570 | same |
| moved m | 80.230 | 80.230 | same |
| ego speed max m/s | 4.920 | 4.920 | same |
| adapter status | FINAL_PASS | FINAL_PASS | same |
| analysis status | PASS | PASS | same |

| check | verdict | detail |
| --- | --- | --- |
| publisher_rate_is_100_hz | PASS | {"base_hz": 100.0, "expected_hz": 100.0, "opt_hz": 100.0, "tolerance_hz": 0.5} |
| sequence_contiguous | PASS | {"base": true, "opt": true} |
| no_duplicate_timestamps | PASS | {"base": 0, "opt": 0} |
| no_duplicate_sequences | PASS | {"base": 0, "opt": 0} |
| packet_age_within_contract | PASS | {"base_max_s": 0.010000000000001563, "limit_s": 0.15, "opt_max_s": 0.010000000000001563} |
| lane_change_accepted_within_one_step | PASS | {"base_s": 7.7, "delta_s": 0.0, "opt_s": 7.7, "tolerance_s": 0.011} |
| lane_change_completed_within_one_step | PASS | {"base_s": 12.57, "delta_s": 0.0, "opt_s": 12.57, "tolerance_s": 0.011} |
| same_accepted_reason | PASS | {"base": "planner_accepted_exact_edge", "opt": "planner_accepted_exact_edge"} |
| same_gate_conclusion | PASS | {"base": [["not_requested", "navigation_not_active"], ["denied", "planner_did_not_take_over"], ["denied", "observation_outside_permission_interval"], ["accepted", "planner_accepted_exact_edge"], ["maintained", null], ["completed", "change_completed_progress_feedback_pending"], ["not_requested", "no_lane_change_edge_in_local_horizon"], ["not_requested", "navigation_not_active"]], "opt": [["not_requested", "navigation_not_active"], ["denied", "planner_did_not_take_over"], ["denied", "observation_outside_permission_interval"], ["accepted", "planner_accepted_exact_edge"], ["maintained", null], ["completed", "change_completed_progress_feedback_pending"], ["not_requested", "no_lane_change_edge_in_local_horizon"], ["not_requested", "navigation_not_active"]]} |
| same_final_assertions | PASS | {"base": {"exact_permission_identity": "PASS", "expected_edge_in_a_star_route": "PASS", "lane_change_complete": "PASS"}, "opt": {"exact_permission_identity": "PASS", "expected_edge_in_a_star_route": "PASS", "lane_change_complete": "PASS"}} |
| both_arms_passed | PASS | {"base": "FINAL_PASS", "opt": "FINAL_PASS"} |
