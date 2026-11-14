# Road-only run analysis: r11-offset-right

- kind: offset_right
- overall: **PASS**
- run dir: docs\issue49-evidence\20261105-verification-final\run-offset-right
- criteria sha256: 74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"branch": "feat/issue49-vision-road-foundation", "candidate_commit": "325166306d8bec6eb79740de6b20940bbc3f7ee6", "criteria_schema": "road_only_closed_loop_tolerances/v2", "criteria_sha256_actual": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "criteria_sha256_recorded": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "frame_count": 3077, "frame_run_ids": ["r11-offset-right"], "kind": "offset_right", "run_id": "r11-offset-right"} |
| continuity | PASS | {"duration_s": 30.76, "max_gap_s": 0.01, "non_monotonic": 0, "records": 3077, "t_first": 0.01, "t_last": 30.77} |
| control_target | PASS | {"max_difference_mps": 0.0, "rows_checked": 3077} |
| cruise | PASS | {"duration_s": 16.24, "rows": 1625, "speed_max_mps": 4.92, "speed_min_mps": 4.506, "t_first": 3.33, "t_last": 19.57} |
| boundary_entry | PASS | {"analytic_ceiling_crossing_m": 11.833333, "entry_boundary_cap_mps": 4.9971, "entry_brake": 0.0, "entry_final_target_mps": 4.9971, "entry_front_remaining_m": 11.8229, "entry_row": 1957, "entry_t": 19.58, "entry_throttle": 0.0384, "entry_y": -213.5, "first_actual_brake_front_remaining_m": 11.5277, "first_actual_brake_t": 19.64, "first_actual_brake_value": 0.0008, "first_actual_brake_y": -213.205, "sample_tolerance_m": 0.05} |
| target_zero | PASS | {"front_remaining_m": 1.9998, "margin_error_m": 0.00019999999999997797, "margin_m": 2.0, "reason": "test_end_stop", "row": 2325, "speed_mps": 0.236, "t": 23.26, "y": -203.677} |
| rest_hold | PASS | {"hold_duration_s": 7.15, "min_front_remaining_m": 1.9468, "rest_front_remaining_m": 1.9468, "rest_speed_mps": 0.0, "rest_t": 30.77, "rest_y": -203.624, "restarts": 0} |
| heading_log_consistency | PASS | {"mismatches": 0, "rows_checked": 3077} |
| offset_convergence | PASS | {"entry_lateral_m": -0.0993, "entry_path_source": "ego_corridor", "entry_t": 6.02, "expected_offset_m": -0.5, "expected_sign": "right", "initial_lateral_error_m": -0.5, "max_abs_lateral_error_m": 0.5, "model_vs_map_max_difference_m": 0.1511, "model_vs_map_rows": 3068, "sustained_window_s": 14.09, "window_rows": 1410} |
| offset_persistence | PASS | {"band_m": 0.1, "braking_start_t": 19.58, "note": "the sustained window covers the remaining normal-driving phase", "window_end_t": 20.11} |
| heading | PASS | {"max_abs_heading_error_deg": 1.118, "max_abs_heading_error_deg_overall": 1.448, "rows": 1410} |
| lateral | PASS | {"body_inside_lane": true, "max_abs_lateral_error_m": 0.4055, "rows": 1625} |

stop_cause counts: {"no_vision_geometry": 59, "none": 1898, "test_end_boundary": 1120}
