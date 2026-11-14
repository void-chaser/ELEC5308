# Integration run analysis: item5-combined_two_junction-accept

- scenario: combined_two_junction (junction_test)
- overall: **PASS**
- records: 11409; monitor: route end rest held

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"e199ce8da5307817f65f3479bc54ef3fab9a09f8","branch":"feat/issue49-vision-road-foundation","criteria_sha256":"024d97a1139f31aadeb526419d98ab9d65bcbf5aa272cbee3eefb07d277c9a72","criteria_schema":"item5_integration_tolerances/v1","frames":11409,"t_first":0.01,"t_last":114.09,"source_unchanged":true} |
| channels | PASS | {"channels":{"schema":"issue49_integration_channels/v1","objects":true,"lidar":true,"traffic_lights":true,"signs":false,"enabled":true,"builds_object_detector":true,"obstacle_decisions":true,"path_mode":"unchanged"},"lidar_enabled":true,"raw_detections_max":11,"consumed_detections_max":11,"traffic_condition_frames":10070} |
| speed_and_path_sources | PASS | {"speed_max_mps":4.92,"stale_moving_cycles":0,"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none"],"final_target_regressions":0} |
| combined_two_junction | PASS | {"green_obstacle_hold_s":0.0,"red_clear_hold_s":16.34,"obstacle_hold_s":6.4,"connectors":["G_C2:C00073","G_C3:C00102"],"end_rest_s":2.88,"t_last":114.09} |
