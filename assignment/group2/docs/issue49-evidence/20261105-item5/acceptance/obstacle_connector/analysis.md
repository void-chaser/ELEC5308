# Integration run analysis: item5-obstacle_connector-accept

- scenario: obstacle_connector (junction_test)
- overall: **PASS**
- records: 5273; monitor: connector obstacle stop held without failure

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"e199ce8da5307817f65f3479bc54ef3fab9a09f8","branch":"feat/issue49-vision-road-foundation","criteria_sha256":"024d97a1139f31aadeb526419d98ab9d65bcbf5aa272cbee3eefb07d277c9a72","criteria_schema":"item5_integration_tolerances/v1","frames":5273,"t_first":0.01,"t_last":52.73,"source_unchanged":true} |
| channels | PASS | {"channels":{"schema":"issue49_integration_channels/v1","objects":true,"lidar":true,"traffic_lights":false,"signs":false,"enabled":true,"builds_object_detector":true,"obstacle_decisions":true,"path_mode":"unchanged"},"lidar_enabled":true,"raw_detections_max":10,"consumed_detections_max":10,"traffic_condition_frames":0} |
| speed_and_path_sources | PASS | {"speed_max_mps":4.92,"stale_moving_cycles":0,"path_sources":["ego_corridor","junction_connector","none"],"final_target_regressions":0} |
| obstacle_connector | PASS | {"obstacle_hold_s":20.63,"hold_phases":["JUNCTION_TRAVERSE"],"legal_wait_total_s":21.24,"connector_id":"G_C2:C00073","failure":null,"t_last":52.73} |
