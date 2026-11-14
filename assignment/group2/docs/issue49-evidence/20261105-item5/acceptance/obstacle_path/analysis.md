# Integration run analysis: item5-obstacle_path-accept

- scenario: obstacle_path (road_only_test)
- overall: **PASS**
- records: 1180; monitor: obstacle stop held 3.0 s

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"e199ce8da5307817f65f3479bc54ef3fab9a09f8","branch":"feat/issue49-vision-road-foundation","criteria_sha256":"024d97a1139f31aadeb526419d98ab9d65bcbf5aa272cbee3eefb07d277c9a72","criteria_schema":"item5_integration_tolerances/v1","frames":1180,"t_first":0.01,"t_last":11.8,"source_unchanged":true} |
| channels | PASS | {"channels":{"schema":"issue49_integration_channels/v1","objects":true,"lidar":true,"traffic_lights":false,"signs":false,"enabled":true,"builds_object_detector":true,"obstacle_decisions":true,"path_mode":"unchanged"},"lidar_enabled":true,"raw_detections_max":6,"consumed_detections_max":6,"traffic_condition_frames":0} |
| speed_and_path_sources | PASS | {"speed_max_mps":4.833,"stale_moving_cycles":0,"path_sources":["ego_corridor","none"],"final_target_regressions":0} |
| obstacle_path | PASS | {"obstacle_hold_s":3.79,"stop_clearance_m":5.070190678233262,"stop_forward_m":8.747690678233262,"overlap_reason":"corridor_confirmed","phase_at_stop":null,"path_source_at_stop":"none","vision_valid_at_stop":false,"stop_mechanism":"vision_loss_at_obstacle"} |
