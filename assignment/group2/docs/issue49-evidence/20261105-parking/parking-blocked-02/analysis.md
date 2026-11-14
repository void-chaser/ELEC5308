# Vision navigation run: parking-blocked-02

- scenario: parking_blocked_round2
- overall: **FAIL**
- records: 12431; monitor: terminal state PARKING_FAILED

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"bfd1dc3933c153c3a4cbdcf035541ec2732b6828","criteria_sha256":"e7c4b055fd4251de532717bc32a943ed5e02ce956621cbf23d2edc55ff87c192","world_sha256":"98702e10f5fd6af8b7eb1d430272ee5dba446ef2257061aa1f1181d96fe02b32","records":12431,"t_last":124.31,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-blocked-02\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-blocked-02\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-blocked-02\\controller_crash.log","LANE_CHANGE_RUN_ID":"parking-blocked-02","GROUP2_VISION_NAV_START_PROFILE":"vision_default"},"traffic_observation_frames":10432} |
| hold_before_go | PASS | {"cycles":456,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| control_ownership | PASS | {"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none","parking_approach","parking_trajectory"],"connectors":["G_C2:C00073","G_C3:C00102","G_D3:C00201"],"parking_cycles":423,"road_cycles":6026,"visual_road_cycles":5966,"map_on_road_cycles":0,"vision_loss_road_cycles":60,"vision_loss_over_cap":0,"map_cycles_outside_phases":0} |
| parking_blocked | FAIL | {"final_state":"PARKING_FAILED","reason":"parking_bay_occupied","parking_phase":"PARK_FAILED","phases":["JUNCTION_APPROACH","JUNCTION_TRAVERSE","LANE_REACQUIRE","PARK_APPROACH","PARK_FAILED","ROAD_LANE_KEEP"],"final_x":141.249,"final_y":59.294,"final_speed_mps":0.118,"entered_execute":false,"final_hold":{"obstacle":false,"traffic_light":false,"stop_sign":false,"lane_change":false,"perception_stale":false,"obstacle_age_s":0.010000000000005116,"red_light_age_s":0.010000000000005116,"legal_wait":false,"reasons":[],"evidence_window_s":{"obstacle":0.5,"traffic_light":1.0}}} |

## Failures

- parking_blocked: vehicle is still moving at the end
