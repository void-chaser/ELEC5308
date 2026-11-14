# Road-only run analysis: vision-loss-r7-02

- kind: vision_loss
- overall: **PASS**
- run dir: D:\Projects\ELEC5308_Assignment2\26-S2-Assignment2-Group2\docs\issue49-evidence\20261107-round7\vision-loss-r7-02
- criteria sha256: 74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"branch": "feat/issue49-junction-exit-selection", "candidate_commit": "626de281bb7d4e7453a02ad8ceb45a72114beeec", "criteria_schema": "road_only_closed_loop_tolerances/v2", "criteria_sha256_actual": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "criteria_sha256_recorded": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "frame_count": 1560, "frame_run_ids": ["vision-loss-r7-02"], "kind": "vision_loss", "run_id": "vision-loss-r7-02"} |
| continuity | PASS | {"duration_s": 15.59, "max_gap_s": 0.01, "non_monotonic": 0, "records": 1560, "t_first": 0.01, "t_last": 15.6} |
| control_target | PASS | {"max_difference_mps": 0.0, "rows_checked": 1560} |
| cruise | PASS | {"duration_s": 5.67, "rows": 568, "speed_max_mps": 4.92, "speed_min_mps": 4.502, "t_first": 3.32, "t_last": 8.99} |
| boundary_entry | NOT_APPLICABLE | {"reason": "the boundary must not be the limiting factor"} |
| target_zero | NOT_APPLICABLE | {"reason": "the vision-loss policy owns this stop"} |
| rest_hold | PASS | {"hold_duration_s": 4.62, "min_front_remaining_m": 60.7324, "rest_front_remaining_m": 60.7324, "rest_speed_mps": 0.0, "rest_t": 15.6, "rest_y": -262.41, "restarts": 0} |
| heading_log_consistency | PASS | {"mismatches": 0, "rows_checked": 1560} |
| vision_loss | PASS | {"allowed_stop_distance_m": 10.5448, "front_remaining_to_path_end_m": 15.3045, "hold_duration_s": 4.62, "max_perception_age_s": 0.09, "model_path_end": [-1.779, -243.428], "model_stop_distance_m": 9.5448, "rest_t": 15.6, "rest_y": -262.41, "stop_displacement_m": 3.13, "stop_duration_s": 6.6, "trigger_boundary_cap_mps": 5.0, "trigger_brake": 0.8, "trigger_emergency_stop": false, "trigger_final_target_mps": 2.0, "trigger_front_remaining_m": 63.8626, "trigger_perception_age_s": 0.0, "trigger_planner_target_mps": 2.0, "trigger_row": 899, "trigger_speed_mps": 4.92, "trigger_t": 9.0, "trigger_throttle": 0.0, "trigger_y": -265.54, "usable_forward_m": 15.278032066995689, "vision_target_mps": 2.0} |
| heading | PASS | {"max_abs_heading_error_deg": 0.062, "max_abs_heading_error_deg_overall": 0.062, "rows": 568} |
| lateral | PASS | {"body_inside_lane": true, "max_abs_lateral_error_m": 0.0239, "rows": 568} |

stop_cause counts: {"no_vision_geometry": 59, "none": 840, "vision_unavailable": 661}
