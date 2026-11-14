# Road-only run analysis: r8-vision-loss

- kind: vision_loss
- overall: **PASS**
- run dir: docs\issue49-evidence\20261105-verification\run-vision-loss
- criteria sha256: 74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"branch": "feat/issue49-vision-road-foundation", "candidate_commit": "2962851831730ce26eb35cee8c8c27dd6d3f06f3", "criteria_schema": "road_only_closed_loop_tolerances/v2", "criteria_sha256_actual": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "criteria_sha256_recorded": "74bbbe528811b9eff4e03c481f82887cb118acde6b0fac566b10a5a042441ad0", "frame_count": 1480, "frame_run_ids": ["r8-vision-loss"], "kind": "vision_loss", "run_id": "r8-vision-loss"} |
| continuity | PASS | {"duration_s": 14.79, "max_gap_s": 0.01, "non_monotonic": 0, "records": 1480, "t_first": 0.01, "t_last": 14.8} |
| control_target | PASS | {"max_difference_mps": 0.0, "rows_checked": 1480} |
| cruise | PASS | {"duration_s": 5.67, "rows": 568, "speed_max_mps": 4.92, "speed_min_mps": 4.501, "t_first": 3.32, "t_last": 8.99} |
| boundary_entry | NOT_APPLICABLE | {"reason": "the boundary must not be the limiting factor"} |
| target_zero | NOT_APPLICABLE | {"reason": "the vision-loss policy owns this stop"} |
| rest_hold | PASS | {"hold_duration_s": 3.82, "min_front_remaining_m": 60.7376, "rest_front_remaining_m": 60.7376, "rest_speed_mps": 0.0, "rest_t": 14.8, "rest_y": -262.415, "restarts": 0} |
| heading_log_consistency | PASS | {"mismatches": 0, "rows_checked": 1480} |
| vision_loss | PASS | {"allowed_stop_distance_m": 10.5448, "front_remaining_to_path_end_m": 15.3035, "hold_duration_s": 3.82, "max_perception_age_s": 0.09, "model_path_end": [-1.881, -243.434], "model_stop_distance_m": 9.5448, "rest_t": 14.8, "rest_y": -262.415, "stop_displacement_m": 3.13, "stop_duration_s": 5.8, "trigger_boundary_cap_mps": 5.0, "trigger_brake": 0.8, "trigger_emergency_stop": false, "trigger_final_target_mps": 2.0, "trigger_front_remaining_m": 63.8678, "trigger_perception_age_s": 0.0, "trigger_planner_target_mps": 2.0, "trigger_row": 899, "trigger_speed_mps": 4.92, "trigger_t": 9.0, "trigger_throttle": 0.0, "trigger_y": -265.545, "usable_forward_m": 15.27801712744875, "vision_target_mps": 2.0} |
| heading | PASS | {"max_abs_heading_error_deg": 0.332, "max_abs_heading_error_deg_overall": 0.332, "rows": 568} |
| lateral | PASS | {"body_inside_lane": true, "max_abs_lateral_error_m": 0.13, "rows": 568} |

stop_cause counts: {"no_vision_geometry": 59, "none": 840, "vision_unavailable": 581}
