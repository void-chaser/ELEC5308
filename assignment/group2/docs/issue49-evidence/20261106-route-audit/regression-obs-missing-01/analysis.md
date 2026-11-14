# Vision navigation run: regression-obs-missing-01

- scenario: parking_observation_missing
- overall: **PASS**
- records: 12078; monitor: terminal state PARKING_FAILED and stopped

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"f30067ee088e1d8ee90b9551daee75d6c8afd9c8","criteria_sha256":"e7c4b055fd4251de532717bc32a943ed5e02ce956621cbf23d2edc55ff87c192","world_sha256":"05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a","records":12078,"t_last":120.78,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261106-route-audit\\regression-obs-missing-01\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261106-route-audit\\regression-obs-missing-01\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261106-route-audit\\regression-obs-missing-01\\controller_crash.log","LANE_CHANGE_RUN_ID":"regression-obs-missing-01","GROUP2_VISION_NAV_START_PROFILE":"vision_default","GROUP2_VISION_NAV_TEST_FAULTS":"1","GROUP2_VISION_NAV_OCCUPANCY_FAULT":"no_scan"},"traffic_observation_frames":10709} |
| hold_before_go | PASS | {"cycles":414,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| control_ownership | PASS | {"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none","parking_approach","parking_trajectory"],"connectors":["G_C2:C00077","G_D2:C00175","G_D3:C00190"],"parking_cycles":858,"road_cycles":6237,"visual_road_cycles":5951,"map_on_road_cycles":0,"vision_loss_road_cycles":286,"vision_loss_over_cap":0,"map_cycles_outside_phases":0} |
| parking_observation | PASS | {"expected_failure_reason":"parking_occupancy_unavailable","final_state":"PARKING_FAILED","reason":"parking_occupancy_unavailable","occupancy_status":"no_observation","occupancy_fault":"no_scan","phases":["JUNCTION_APPROACH","JUNCTION_TRAVERSE","LANE_REACQUIRE","PARK_APPROACH","PARK_CONFIRM","PARK_FAILED","ROAD_LANE_KEEP"],"final_speed_mps":0.0} |
