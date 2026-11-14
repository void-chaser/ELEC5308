# Vision navigation run: park-stop-02

- scenario: parking_stop
- overall: **PASS**
- records: 16089; monitor: sim time limit

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"6848efbd44ea3e2e32d82d62f6ca9b711af5e584","criteria_sha256":"877c7b9a46acc617b79bfbb49db818063aea236df848a3544fae81d5bf91a6ca","world_sha256":"05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a","records":16089,"t_last":160.89,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-stop-02\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-stop-02\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-stop-02\\controller_crash.log","LANE_CHANGE_RUN_ID":"park-stop-02"},"traffic_observation_frames":14120} |
| hold_before_go | PASS | {"cycles":435,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| control_ownership | PASS | {"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none","parking_approach","parking_trajectory"],"connectors":["G_C2:C00073","G_C3:C00102","G_D3:C00201"],"parking_cycles":4081,"road_cycles":6026,"visual_road_cycles":5966,"map_on_road_cycles":0,"vision_loss_road_cycles":60,"vision_loss_over_cap":0,"map_cycles_outside_phases":0} |
| parking_stop | PASS | {"stopped_at_s":130.36,"late_go_accepted":0,"stopping_time_s":0.21,"moved_after_rest_cycles":0,"final_state":"STOPPED","parking_cycles_before_stop":4081} |
