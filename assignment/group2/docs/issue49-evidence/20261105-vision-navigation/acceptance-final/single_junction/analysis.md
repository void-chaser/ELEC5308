# Vision navigation run: vn-single_junction-final

- scenario: single_junction
- overall: **PASS**
- records: 5659; monitor: arrived

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"4a8502d899d46362e6f0d37638ce1638b50591e6","criteria_sha256":"15e717ecc842a1de271214cc6d2db7cb07b4093099565c4ac251f6db162253ae","world_sha256":"05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a","records":5659,"t_last":56.59,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-vision-navigation\\acceptance-final\\single_junction\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-vision-navigation\\acceptance-final\\single_junction\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-vision-navigation\\acceptance-final\\single_junction\\controller_crash.log","LANE_CHANGE_RUN_ID":"vn-single_junction-final"},"traffic_observation_frames":4580} |
| hold_before_go | PASS | {"cycles":414,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| control_ownership | PASS | {"path_sources":["ego_corridor","junction_connector","junction_exit_lane","none"],"connectors":["G_C2:C00073"],"road_cycles":3410,"visual_road_cycles":3410,"map_on_road_cycles":0,"vision_loss_road_cycles":0,"vision_loss_over_cap":0,"map_cycles_outside_phases":0} |
| go_and_arrival | PASS | {"go_requests":1,"final_state":"ARRIVED","station_m":226.804,"goal_station_m":232.42860000000002,"arrival_hold_s":1.65,"route_epoch":1,"classification":"direct_legal"} |
