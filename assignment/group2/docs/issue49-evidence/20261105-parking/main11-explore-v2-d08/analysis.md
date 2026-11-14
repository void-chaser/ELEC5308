# Vision navigation run: main11-explore-v2-d08

- scenario: original_exit_explore_d08
- overall: **FAIL**
- records: 23433; monitor: terminal state ERROR and stopped

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"8313014f2492860cffb125b66e00eef03574219e","criteria_sha256":"27da3f0a4c16287e5e5c730b82f295a934a6a322d04bc8a511b34027e3e59b28","world_sha256":"05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a","records":23433,"t_last":234.33,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\main11-explore-v2-d08\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\main11-explore-v2-d08\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\main11-explore-v2-d08\\controller_crash.log","LANE_CHANGE_RUN_ID":"main11-explore-v2-d08","GROUP2_VISION_NAV_START_PROFILE":"vision_default","GROUP2_VISION_NAV_TEST_FAULTS":"1","GROUP2_VISION_NAV_ALLOW_PLAN_ONLY":"1"},"traffic_observation_frames":20294} |
| hold_before_go | PASS | {"cycles":414,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| control_ownership | FAIL | {"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none"],"connectors":["G_B2:C00016","G_C2:C00073","G_C2:C00096","G_C3:C00102","G_D2:C00161","G_D3:C00197"],"parking_cycles":0,"road_cycles":10624,"visual_road_cycles":10549,"map_on_road_cycles":0,"vision_loss_road_cycles":75,"vision_loss_over_cap":0,"map_cycles_outside_phases":227} |
| parking | FAIL | {"destination_id":"EXIT_G_H_3_A_B","bay_id":"PARK_G_H_3_A_B_R_04","final_state":"ERROR","final_phase":null,"final_x":-116.721,"final_y":-151.826,"final_heading_deg":178.987,"takeover":{},"phases":["JUNCTION_APPROACH","JUNCTION_TRAVERSE","LANE_REACQUIRE","ROAD_LANE_KEEP","STOP"],"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none"],"road_cycles":10677,"parking_cycles":0,"run_min_body_clearance_m":null} |

## Failures

- control_ownership: 227 map-controlled cycles outside their declared phases
- parking: final state is ERROR; runtime did not latch parked; no takeover evidence on the declared approach lane G_H_3_A_B:B2; phase PARK_APPROACH never appeared; phase PARK_CONFIRM never appeared; phase PARK_EXECUTE never appeared; phase PARK_COMPLETE never appeared; parking path sources are missing; the final body is not inside the bay; final position error 183.925 m
