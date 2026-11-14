# Vision navigation run: park-blocked-01

- scenario: parking_blocked
- overall: **PASS**
- records: 12442; monitor: terminal state PARKING_FAILED

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"6848efbd44ea3e2e32d82d62f6ca9b711af5e584","criteria_sha256":"877c7b9a46acc617b79bfbb49db818063aea236df848a3544fae81d5bf91a6ca","world_sha256":"98702e10f5fd6af8b7eb1d430272ee5dba446ef2257061aa1f1181d96fe02b32","records":12442,"t_last":124.42,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-blocked-01\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-blocked-01\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-blocked-01\\controller_crash.log","LANE_CHANGE_RUN_ID":"park-blocked-01"},"traffic_observation_frames":10433} |
| hold_before_go | PASS | {"cycles":435,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| control_ownership | PASS | {"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none","parking_approach","parking_trajectory"],"connectors":["G_C2:C00073","G_C3:C00102","G_D3:C00201"],"parking_cycles":434,"road_cycles":6025,"visual_road_cycles":5965,"map_on_road_cycles":0,"vision_loss_road_cycles":60,"vision_loss_over_cap":0,"map_cycles_outside_phases":0} |
| parking_blocked | PASS | {"final_state":"PARKING_FAILED","reason":"parking_bay_occupied","parking_phase":"PARK_FAILED","phases":["JUNCTION_APPROACH","JUNCTION_TRAVERSE","LANE_REACQUIRE","PARK_APPROACH","PARK_FAILED","ROAD_LANE_KEEP"],"final_x":141.249,"final_y":59.293,"final_speed_mps":0.005,"entered_execute":false,"final_hold":{"obstacle":false,"traffic_light":false,"stop_sign":false,"lane_change":false,"perception_stale":false,"obstacle_age_s":0.01999999999999602,"red_light_age_s":0.01999999999999602,"legal_wait":false,"reasons":[],"evidence_window_s":{"obstacle":0.5,"traffic_light":1.0}}} |
