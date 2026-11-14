# Integration run analysis: item5-obstacle_adjacent-accept

- scenario: obstacle_adjacent (road_only_test)
- overall: **PASS**
- records: 1499; monitor: passed the adjacent obstacle

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"e199ce8da5307817f65f3479bc54ef3fab9a09f8","branch":"feat/issue49-vision-road-foundation","criteria_sha256":"024d97a1139f31aadeb526419d98ab9d65bcbf5aa272cbee3eefb07d277c9a72","criteria_schema":"item5_integration_tolerances/v1","frames":1499,"t_first":0.01,"t_last":14.99,"source_unchanged":true} |
| channels | PASS | {"channels":{"schema":"issue49_integration_channels/v1","objects":true,"lidar":true,"traffic_lights":false,"signs":false,"enabled":true,"builds_object_detector":true,"obstacle_decisions":true,"path_mode":"unchanged"},"lidar_enabled":true,"raw_detections_max":7,"consumed_detections_max":7,"traffic_condition_frames":0} |
| speed_and_path_sources | PASS | {"speed_max_mps":4.92,"stale_moving_cycles":0,"path_sources":["ego_corridor","none"],"final_target_regressions":0} |
| obstacle_adjacent | PASS | {"window_rows":498,"min_speed_in_window_mps":4.204,"stopped_cycles":0,"obstacle_hold_cycles":0,"y_last":-236.557} |
