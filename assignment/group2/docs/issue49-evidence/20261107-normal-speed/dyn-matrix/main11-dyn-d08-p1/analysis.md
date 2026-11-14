# Vision navigation run: main11-dyn-d08-p1

- scenario: original_exit_d08_p1
- overall: **FAIL**
- records: 3700; monitor: terminal state ERROR and stopped

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"1f203e20a810a7835c9a69d14ceab419dd680332","criteria_sha256":"531ae48a947bafd4d0ef1bdeaf90ce3c7f1cd8224e40b436d7e6efefbd5175e9","world_sha256":"fb883c50bc45397aaa135982d7643d116435271c34e79f0a8b5341b07d64a084","records":3700,"t_last":37.0,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects","signs"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"1","CITY_TRAFFIC_LAYOUT":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\examples\\webots_demo\\controllers\\city_traffic_lights\\traffic_light_positions_vision_navigation.json","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261107-normal-speed\\dyn-matrix\\main11-dyn-d08-p1\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261107-normal-speed\\dyn-matrix\\main11-dyn-d08-p1\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261107-normal-speed\\dyn-matrix\\main11-dyn-d08-p1\\controller_crash.log","LANE_CHANGE_RUN_ID":"main11-dyn-d08-p1","GROUP2_VISION_NAV_START_PROFILE":"vision_default"},"traffic_observation_frames":2951} |
| hold_before_go | PASS | {"cycles":477,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| control_ownership | FAIL | {"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none"],"connectors":["G_C2:X08763026"],"parking_cycles":0,"road_cycles":1938,"visual_road_cycles":1938,"map_on_road_cycles":0,"vision_loss_road_cycles":0,"vision_loss_over_cap":0,"map_cycles_outside_phases":261} |
| parking | FAIL | {"destination_id":"EXIT_G_H_3_A_B","bay_id":"PARK_G_H_3_A_B_R_04","final_state":"ERROR","final_phase":null,"final_x":-1.768,"final_y":-188.924,"final_heading_deg":90.063,"takeover":{},"phases":["JUNCTION_APPROACH","JUNCTION_TRAVERSE","ROAD_LANE_KEEP","STOP"],"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none"],"road_cycles":1991,"parking_cycles":0,"run_min_body_clearance_m":null} |

## Failures

- control_ownership: 261 map-controlled cycles outside their declared phases
- parking: final state is ERROR; runtime did not latch parked; no takeover evidence on the declared approach lane G_H_3_A_B:B2; phase PARK_APPROACH never appeared; phase PARK_CONFIRM never appeared; phase PARK_EXECUTE never appeared; phase PARK_COMPLETE never appeared; parking path sources are missing; the final body is not inside the bay; final heading error -89.94 deg; final position error 293.790 m
