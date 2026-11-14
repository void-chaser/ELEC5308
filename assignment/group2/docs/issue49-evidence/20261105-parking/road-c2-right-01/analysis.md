# Vision navigation run: road-c2-right-01

- scenario: c2_right
- overall: **PASS**
- records: 6059; monitor: arrived

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"0105c718918be6899bee10078dd9917a8ca5ddb4","criteria_sha256":"ead0f7286ffb43b3f42ae7a7c53efa6d5941723540b710264b1c9357ded64ba5","world_sha256":"05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a","records":6059,"t_last":60.59,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\road-c2-right-01\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\road-c2-right-01\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\road-c2-right-01\\controller_crash.log","LANE_CHANGE_RUN_ID":"road-c2-right-01"},"traffic_observation_frames":4770} |
| hold_before_go | PASS | {"cycles":456,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| control_ownership | PASS | {"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none"],"connectors":["G_C2:C00074"],"parking_cycles":0,"road_cycles":3774,"visual_road_cycles":3774,"map_on_road_cycles":0,"vision_loss_road_cycles":0,"vision_loss_over_cap":0,"map_cycles_outside_phases":0} |
| go_and_arrival | PASS | {"go_requests":1,"final_state":"ARRIVED","station_m":239.625,"goal_station_m":245.24946210911472,"arrival_hold_s":2.0,"route_epoch":1,"classification":"direct_legal"} |
