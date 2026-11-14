# Vision navigation run: vn-idle-final

- scenario: idle
- overall: **PASS**
- records: 1240; monitor: held stationary without GO

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"4a8502d899d46362e6f0d37638ce1638b50591e6","criteria_sha256":"15e717ecc842a1de271214cc6d2db7cb07b4093099565c4ac251f6db162253ae","world_sha256":"05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a","records":1240,"t_last":12.4,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-vision-navigation\\acceptance-final\\idle\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-vision-navigation\\acceptance-final\\idle\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261105-vision-navigation\\acceptance-final\\idle\\controller_crash.log","LANE_CHANGE_RUN_ID":"vn-idle-final"},"traffic_observation_frames":541} |
| hold_before_go | PASS | {"cycles":1240,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| idle | PASS | {"max_speed_mps":0.014,"cycles":1240} |
