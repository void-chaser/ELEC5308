# Road-only run analysis: r8-offset-left

- kind: offset_left
- overall: **FAIL**
- run dir: docs\issue49-evidence\20261105-verification\run-offset-left
- criteria sha256: 74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"branch": "feat/issue49-vision-road-foundation", "candidate_commit": "2962851831730ce26eb35cee8c8c27dd6d3f06f3", "criteria_schema": "road_only_closed_loop_tolerances/v2", "criteria_sha256_actual": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "criteria_sha256_recorded": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "frame_count": 3019, "frame_run_ids": ["r8-offset-left"], "kind": "offset_left", "run_id": "r8-offset-left"} |
| continuity | PASS | {"duration_s": 30.18, "max_gap_s": 0.01, "non_monotonic": 0, "records": 3019, "t_first": 0.01, "t_last": 30.19} |
| control_target | PASS | {"max_difference_mps": 0.0, "rows_checked": 3019} |
| cruise | PASS | {"duration_s": 16.25, "rows": 1626, "speed_max_mps": 4.92, "speed_min_mps": 4.501, "t_first": 3.32, "t_last": 19.57} |
| boundary_entry | PASS | {"analytic_ceiling_crossing_m": 11.833333, "entry_boundary_cap_mps": 4.9951, "entry_brake": 0.0, "entry_final_target_mps": 4.9951, "entry_front_remaining_m": 11.8154, "entry_row": 1957, "entry_t": 19.58, "entry_throttle": 0.0374, "entry_y": -213.493, "first_actual_brake_front_remaining_m": 11.5203, "first_actual_brake_t": 19.64, "first_actual_brake_value": 0.0017, "first_actual_brake_y": -213.198, "sample_tolerance_m": 0.05} |
| target_zero | PASS | {"front_remaining_m": 1.9995, "margin_error_m": 0.0004999999999999449, "margin_m": 2.0, "reason": "test_end_stop", "row": 2325, "speed_mps": 0.235, "t": 23.26, "y": -203.677} |
| rest_hold | PASS | {"hold_duration_s": 6.57, "min_front_remaining_m": 1.9468, "rest_front_remaining_m": 1.9468, "rest_speed_mps": 0.0, "rest_t": 30.19, "rest_y": -203.624, "restarts": 0} |
| heading_log_consistency | PASS | {"mismatches": 0, "rows_checked": 3019} |
| offset_convergence | PASS | {"entry_lateral_m": 0.0999, "entry_path_source": "ego_corridor", "entry_t": 8.57, "expected_offset_m": 0.5, "expected_sign": "left", "initial_lateral_error_m": 0.5, "max_abs_lateral_error_m": 0.5, "model_vs_map_max_difference_m": 0.1694, "model_vs_map_rows": 3010, "sustained_window_s": 3.92, "window_rows": 393} |
| offset_persistence | FAIL | {"band_m": 0.1, "braking_start_t": 19.58, "cycles_outside_band": 708, "max_abs_lateral_error_m": 0.1249, "rows": 708, "window_end_t": 12.49} |
|  |  | |lateral| left the 0.1 m band after the sustained window (max 0.1249 m on 708 cycles) |
| heading | PASS | {"max_abs_heading_error_deg": 0.221, "max_abs_heading_error_deg_overall": 1.042, "rows": 393} |
| lateral | PASS | {"body_inside_lane": true, "max_abs_lateral_error_m": 0.4311, "rows": 1626} |

stop_cause counts: {"no_vision_geometry": 59, "none": 1898, "test_end_boundary": 1062}
