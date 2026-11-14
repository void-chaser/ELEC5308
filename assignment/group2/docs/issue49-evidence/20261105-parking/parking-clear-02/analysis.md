# Vision navigation run: parking-clear-02

- scenario: parking_clear
- overall: **FAIL**
- records: 14023; monitor: terminal state PARKING_FAILED

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"0187ed5dcc3d94abc76d95394b8e7cf9436724d1","criteria_sha256":"e7c4b055fd4251de532717bc32a943ed5e02ce956621cbf23d2edc55ff87c192","world_sha256":"05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a","records":14023,"t_last":140.23,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-clear-02\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-clear-02\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-clear-02\\controller_crash.log","LANE_CHANGE_RUN_ID":"parking-clear-02","GROUP2_VISION_NAV_START_PROFILE":"vision_default"},"traffic_observation_frames":11944} |
| hold_before_go | PASS | {"cycles":456,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| control_ownership | PASS | {"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none","parking_approach","parking_trajectory"],"connectors":["G_C2:C00073","G_C3:C00102","G_D3:C00201"],"parking_cycles":2015,"road_cycles":6027,"visual_road_cycles":5967,"map_on_road_cycles":0,"vision_loss_road_cycles":60,"vision_loss_over_cap":0,"map_cycles_outside_phases":0} |
| parking | FAIL | {"destination_id":"PARK_G_V_D_3_4_L_03","bay_id":"PARK_G_V_D_3_4_L_03","final_state":"PARKING_FAILED","final_phase":"PARK_EXECUTE","final_x":137.749,"final_y":79.695,"final_heading_deg":92.843,"takeover":{"at_station_m":20.661491553885114,"entry_station_m":38.6286,"takeover_station_m":20.6286,"lateral_m":0.06066456386062668,"heading_deg":-0.2860277942596514,"speed_mps":4.917150206289522,"approach_lane_id":"G_V_D_3_4:F2","bay_id":"PARK_G_V_D_3_4_L_03","source":"parking_approach"},"phases":["JUNCTION_APPROACH","JUNCTION_TRAVERSE","LANE_REACQUIRE","PARK_APPROACH","PARK_CONFIRM","PARK_EXECUTE","ROAD_LANE_KEEP"],"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none","parking_approach","parking_trajectory"],"road_cycles":6080,"parking_cycles":2015,"run_min_body_clearance_m":1.3886} |

## Failures

- parking: final state is PARKING_FAILED; runtime did not latch parked; parking failure flag is True; phase PARK_COMPLETE never appeared
