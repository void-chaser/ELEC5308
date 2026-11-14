# Vision navigation run: regression-stop-01

- scenario: stop
- overall: **PASS**
- records: 6039; monitor: sim time limit

| check | status | measured |
| --- | --- | --- |
| provenance | PASS | {"candidate_commit":"f30067ee088e1d8ee90b9551daee75d6c8afd9c8","criteria_sha256":"15e717ecc842a1de271214cc6d2db7cb07b4093099565c4ac251f6db162253ae","world_sha256":"05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a","records":6039,"t_last":60.39,"source_unchanged":true,"controller_crash":false} |
| entry_and_channels | PASS | {"frame_modes":["vision_navigation"],"channels":["lidar","lights","objects"],"env":{"GROUP2_VISION_NAV_AUTHORISED":"1","GROUP2_INTEGRATION_OBJECTS":"1","GROUP2_INTEGRATION_LIDAR":"1","GROUP2_INTEGRATION_LIGHTS":"1","GROUP2_INTEGRATION_SIGNS":"0","GROUP2_FRAME_TRACE":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261106-route-audit\\regression-stop-01\\frames.jsonl","GROUP2_VISION_NAV_REQUEST":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261106-route-audit\\regression-stop-01\\vision_navigation_request.json","GROUP2_CRASH_LOG":"D:\\Projects\\ELEC5308_Assignment2\\26-S2-Assignment2-Group2\\docs\\issue49-evidence\\20261106-route-audit\\regression-stop-01\\controller_crash.log","LANE_CHANGE_RUN_ID":"regression-stop-01","GROUP2_VISION_NAV_START_PROFILE":"vision_default"},"traffic_observation_frames":5390} |
| hold_before_go | PASS | {"cycles":414,"max_speed_mps":0.014,"max_target_mps":0.0,"first_state":"WAITING_FOR_DESTINATION"} |
| stop | PASS | {"stopped_at_s":24.28,"late_go_accepted":0,"stopping_time_s":0.59,"moved_after_rest_cycles":0,"final_state":"STOPPED"} |
