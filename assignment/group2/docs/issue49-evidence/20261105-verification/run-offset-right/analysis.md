# Road-only run analysis: r8-offset-right

- kind: offset_right
- overall: **FAIL**
- run dir: docs\issue49-evidence\20261105-verification\run-offset-right
- criteria sha256: 74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"branch": "feat/issue49-vision-road-foundation", "candidate_commit": "2962851831730ce26eb35cee8c8c27dd6d3f06f3", "criteria_schema": "road_only_closed_loop_tolerances/v2", "criteria_sha256_actual": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "criteria_sha256_recorded": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "frame_count": 3099, "frame_run_ids": ["r8-offset-right"], "kind": "offset_right", "run_id": "r8-offset-right"} |
| continuity | PASS | {"duration_s": 30.98, "max_gap_s": 0.01, "non_monotonic": 0, "records": 3099, "t_first": 0.01, "t_last": 30.99} |
| control_target | PASS | {"max_difference_mps": 0.0, "rows_checked": 3099} |
| cruise | PASS | {"duration_s": 16.25, "rows": 1626, "speed_max_mps": 4.92, "speed_min_mps": 4.505, "t_first": 3.33, "t_last": 19.58} |
| boundary_entry | PASS | {"analytic_ceiling_crossing_m": 11.833333, "entry_boundary_cap_mps": 4.9992, "entry_brake": 0.0, "entry_final_target_mps": 4.9992, "entry_front_remaining_m": 11.8305, "entry_row": 1957, "entry_t": 19.58, "entry_throttle": 0.0394, "entry_y": -213.508, "first_actual_brake_front_remaining_m": 11.4862, "first_actual_brake_t": 19.65, "first_actual_brake_value": 0.006, "first_actual_brake_y": -213.164, "sample_tolerance_m": 0.05} |
| target_zero | PASS | {"front_remaining_m": 1.9979, "margin_error_m": 0.0020999999999999908, "margin_m": 2.0, "reason": "test_end_stop", "row": 2326, "speed_mps": 0.228, "t": 23.27, "y": -203.675} |
| rest_hold | PASS | {"hold_duration_s": 7.37, "min_front_remaining_m": 1.9468, "rest_front_remaining_m": 1.9468, "rest_speed_mps": 0.0, "rest_t": 30.99, "rest_y": -203.624, "restarts": 0} |
| heading_log_consistency | PASS | {"mismatches": 0, "rows_checked": 3099} |
| offset_convergence | FAIL | {"entry_lateral_m": -0.1, "entry_path_source": "ego_corridor", "entry_t": 5.4, "expected_offset_m": -0.5, "expected_sign": "right", "initial_lateral_error_m": -0.5, "max_abs_lateral_error_m": 0.5, "model_vs_map_max_difference_m": 0.1477, "model_vs_map_rows": 3090, "sustained_window_s": 1.97, "window_rows": 198} |
|  |  | sustained window 1.97 s < 3.0 s |
| offset_persistence | FAIL | {"band_m": 0.1, "braking_start_t": 19.58, "cycles_outside_band": 1220, "max_abs_lateral_error_m": 0.1798, "rows": 1220, "window_end_t": 7.37} |
|  |  | |lateral| left the 0.1 m band after the sustained window (max 0.1798 m on 1220 cycles) |
| heading | PASS | {"max_abs_heading_error_deg": 1.545, "max_abs_heading_error_deg_overall": 1.723, "rows": 198} |
| lateral | PASS | {"body_inside_lane": true, "max_abs_lateral_error_m": 0.3879, "rows": 1626} |

stop_cause counts: {"no_vision_geometry": 59, "none": 1898, "test_end_boundary": 1142}
