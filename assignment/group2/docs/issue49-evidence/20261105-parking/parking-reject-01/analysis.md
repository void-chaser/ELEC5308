# Vision navigation run: park-reject-01

- scenario: parking_reject
- overall: **PASS**
- records: 740; monitor: destination rejected

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"6848efbd44ea3e2e32d82d62f6ca9b711af5e584","criteria_sha256":"877c7b9a46acc617b79bfbb49db818063aea236df848a3544fae81d5bf91a6ca","world_sha256":"05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a","records":740,"t_last":7.4,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-reject-01\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-reject-01\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-parking\\parking-reject-01\\controller_crash.log","LANE_CHANGE_RUN_ID":"park-reject-01"},"traffic_observation_frames":41} |
| hold_before_go | PASS | {"cycles":414,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| parking_reject | PASS | {"final_state":"ERROR","reason":"PARK_G_V_D_3_4_L_01 is occupied in the authored parking catalogue","accepted_requests":0,"moving_cycles":0} |
