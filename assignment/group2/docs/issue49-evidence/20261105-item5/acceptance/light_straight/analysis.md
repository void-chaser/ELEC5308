# Integration run analysis: item5-light_straight-accept

- scenario: light_straight (junction_test)
- overall: **PASS**
- records: 6429; monitor: route end rest held

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"e199ce8da5307817f65f3479bc54ef3fab9a09f8","branch":"feat/issue49-vision-road-foundation","criteria_sha256":"024d97a1139f31aadeb526419d98ab9d65bcbf5aa272cbee3eefb07d277c9a72","criteria_schema":"item5_integration_tolerances/v1","frames":6429,"t_first":0.01,"t_last":64.29,"source_unchanged":true} |
| channels | PASS | {"channels":{"schema":"issue49_integration_channels/v1","objects":false,"lidar":false,"traffic_lights":true,"signs":false,"enabled":true,"builds_object_detector":true,"obstacle_decisions":false,"path_mode":"unchanged"},"lidar_enabled":false,"raw_detections_max":9,"consumed_detections_max":0,"traffic_condition_frames":5560} |
| speed_and_path_sources | PASS | {"speed_max_mps":4.92,"stale_moving_cycles":0,"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none"],"final_target_regressions":0} |
| light_straight | PASS | {"red_hold_s":8.39,"red_track_id":1012,"red_release_reason":"map_verified_same_signal_green","release_signal_id":1012,"release_t":34.5,"latched_heads":["TL_C2_S"],"release_head":"TL_C2_S","sibling_release":false,"verified_physical_heads":["TL_C2_S","TL_C3_S","TL_C3_S(2)"],"legal_wait_total_s":9.02,"connectors":["G_C2:C00073"],"expected_route":"j-straight","end_rest_s":2.71,"t_last":64.29} |
