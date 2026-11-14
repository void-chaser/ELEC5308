# Junction run analysis: merge-baseline-junction-two

- scenario: two_junction
- route: j-two-junction
- candidate: d6a140a86e37
- records: 8799 (0.01-87.99 s)
- criteria file: 3a5bcf064d77370b2a704a5e1780313be3b372265b12b70595c6d109964aa108 (junction_closed_loop_tolerances/v2)
- run-bound criteria: 3a5bcf064d77370b2a704a5e1780313be3b372265b12b70595c6d109964aa108
- analysis basis: pre_frozen_run_criteria
- analyzer: junction_analysis/v2
- result: **PASS**

## Phase runs

| phase | start | end | frames |
| --- | --- | --- | --- |
| ROAD_LANE_KEEP | 0.01 | 23.74 | 2374 |
| JUNCTION_APPROACH | 23.75 | 23.89 | 15 |
| JUNCTION_TRAVERSE | 23.9 | 37.56 | 1367 |
| LANE_REACQUIRE | 37.57 | 37.87 | 31 |
| ROAD_LANE_KEEP | 37.88 | 55.03 | 1716 |
| JUNCTION_APPROACH | 55.04 | 55.69 | 66 |
| JUNCTION_TRAVERSE | 55.7 | 68.91 | 1322 |
| LANE_REACQUIRE | 68.92 | 69.22 | 31 |
| ROAD_LANE_KEEP | 69.23 | 87.99 | 1877 |

## Connectors and handovers

- G_C2:C00073: trigger vision_expired_in_approach, lateral 0.019 m, heading -0.064 deg, vision_valid=False
- G_C3:C00102: trigger vision_expired_in_approach, lateral 0.2165 m, heading 0.138 deg, vision_valid=False
- reacquired G_C2:C00073 onto G_V_C_2_3:F0 after 5 stable frames
- reacquired G_C3:C00102 onto G_H_3_C_D:F0 after 5 stable frames

## Reacquire stability

- status: verified (all handbacks meet the frames/time contract)
- contract: at least 3 distinct new observations over 0.3 s, observation age <= 0.2 s

| connector | frames | required | duration s | hold s | distinct obs | status |
| --- | --- | --- | --- | --- | --- | --- |
| G_C2:C00073 | 5 | 3 | 0.31 | 0.3 | 4 | verified |
| G_C3:C00102 | 5 | 3 | 0.31 | 0.3 | 4 | verified |

## Tracking and speed

- road lateral max 0.024526025145230168 m, p95 0.024289145721689834 m
- exit lateral max 0.25427679606983133 m
- traverse lateral max 0.5108579252177586 m
- map frames 2751, vision frames 5929, outside region 0
- G_C2:C00073: cap 5.00, target max 5.00, speed max after 2 s 4.92
- G_C3:C00102: cap 4.64, target max 4.64, speed max after 2 s 4.569

## Checks

- connector_sequence_matches_plan: True
- observed_connectors: ['G_C2:C00073', 'G_C3:C00102']
- expected_connectors: ['G_C2:C00073', 'G_C3:C00102']
- route_epoch_constant: True
- connector_actions: ['straight']
- handover_geometry_ok: True
- reacquire_completed: True
- reacquire_stability_ok: True
- road_lateral_max_m: 0.024526025145230168
- road_lateral_p95_m: 0.024289145721689834
- exit_lateral_max_m: 0.25427679606983133
- traverse_lateral_max_m: 0.5108579252177586
- road_lateral_ok: True
- exit_lateral_ok: True
- traverse_lateral_ok: True
- connector_speed_ok: True
- map_frames_outside_region: 0
- map_control_confined: True
- map_source_frames: 2751
- vision_source_frames: 5929
- ordinary_road_vision_only: True
- final_target_mps: 0.0
- final_speed_mps: 0.0
- final_phase: ROAD_LANE_KEEP
- final_stop_reason: None
- final_emergency: False
- stop_reason_is_route_end: True
- final_at_rest: True
- no_failure: True
- rest_hold_s: 2.75
- rest_hold_ok: True
- final_front_remaining_m: 1.947
- final_front_margin_ok: True
- route_complete: True
- calibration_profiles: ['None', 'issue49_static_approach_20261105']
- records: 8799
- t_first: 0.01
- t_last: 87.99
