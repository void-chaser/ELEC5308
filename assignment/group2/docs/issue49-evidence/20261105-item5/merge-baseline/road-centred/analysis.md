# Road-only run analysis: merge-baseline-road-centred

- kind: centred
- overall: **PASS**
- run dir: docs\issue49-evidence\20261105-item5\merge-baseline\road-centred
- criteria sha256: 74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"branch": "feat/issue49-vision-road-foundation", "candidate_commit": "d6a140a86e372e8e0e869a7cad6534beee15a0f7", "criteria_schema": "road_only_closed_loop_tolerances/v2", "criteria_sha256_actual": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "criteria_sha256_recorded": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "frame_count": 3039, "frame_run_ids": ["merge-baseline-road-centred"], "kind": "centred", "run_id": "merge-baseline-road-centred"} |
| continuity | PASS | {"duration_s": 30.38, "max_gap_s": 0.01, "non_monotonic": 0, "records": 3039, "t_first": 0.01, "t_last": 30.39} |
| control_target | PASS | {"max_difference_mps": 0.0, "rows_checked": 3039} |
| cruise | PASS | {"duration_s": 16.25, "rows": 1626, "speed_max_mps": 4.92, "speed_min_mps": 4.502, "t_first": 3.32, "t_last": 19.57} |
| boundary_entry | PASS | {"analytic_ceiling_crossing_m": 11.833333, "entry_boundary_cap_mps": 4.9923, "entry_brake": 0.0, "entry_final_target_mps": 4.9923, "entry_front_remaining_m": 11.8052, "entry_row": 1957, "entry_t": 19.58, "entry_throttle": 0.0359, "entry_y": -213.483, "first_actual_brake_front_remaining_m": 11.5101, "first_actual_brake_t": 19.64, "first_actual_brake_value": 0.003, "first_actual_brake_y": -213.188, "sample_tolerance_m": 0.05} |
| target_zero | PASS | {"front_remaining_m": 1.999, "margin_error_m": 0.0009999999999998899, "margin_m": 2.0, "reason": "test_end_stop", "row": 2325, "speed_mps": 0.233, "t": 23.26, "y": -203.677} |
| rest_hold | PASS | {"hold_duration_s": 6.77, "min_front_remaining_m": 1.9468, "rest_front_remaining_m": 1.9468, "rest_speed_mps": 0.0, "rest_t": 30.39, "rest_y": -203.624, "restarts": 0} |
| heading_log_consistency | PASS | {"mismatches": 0, "rows_checked": 3039} |
| heading | PASS | {"max_abs_heading_error_deg": 0.062, "max_abs_heading_error_deg_overall": 0.062, "rows": 1626} |
| lateral | PASS | {"body_inside_lane": true, "max_abs_lateral_error_m": 0.0245, "rows": 1626} |

stop_cause counts: {"no_vision_geometry": 59, "none": 1898, "test_end_boundary": 1082}
