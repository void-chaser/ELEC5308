# World meta integrity checklist (all current records)

All 12 records under `examples/webots_demo/worlds/*.meta.json` are enumerated by `examples/webots_demo/tools/check_world_metas.py`. Unknown schemas, missing files/fields and digest or line-ending mismatches fail. The one legacy record that stores 16-hex prefixes by its own schema is reported as `prefix_digest_record`; it is not silently treated as a full byte check.

| meta | schema | classification | status | note |
| --- | --- | --- | --- | --- |
| group2_item5_combined_single.meta.json | integration_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |
| group2_item5_combined_two_junction.meta.json | integration_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |
| group2_item5_obstacle_adjacent.meta.json | integration_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |
| group2_item5_obstacle_connector.meta.json | integration_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |
| group2_item5_obstacle_path.meta.json | integration_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |
| group2_item5_obstacle_release.meta.json | integration_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |
| group2_junction_f0.meta.json | junction_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |
| group2_junction_f1.meta.json | junction_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |
| group2_road_only_test.meta.json | road_only_test_world/v1 | prefix_digest_record | PASS | records 16-hex prefixes by design; full-byte equality is not claimed for this schema |
| group2_vision_navigation.meta.json | integration_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |
| group2_vision_navigation_city_start.meta.json | derived_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |
| group2_vision_navigation_parking_blocked.meta.json | derived_world/v1 | derived_scene | PASS | full byte, base, line-ending and text contract checked |

Summary: 12 records, 12 passed, 0 failed, verdict PASS.

The pre-fix clean checkout (`32aca75`, no item-5 CRLF pin) produced 6 passed and 6 failed, verdict FAIL. All six failures were the item-5 worlds with `derived_world_sha256 mismatch`; the other six records passed. The post-fix clean checkout (`33dd404`) produced 12/12 PASS.

The legacy prefix record is `group2_road_only_test.meta.json` (`road_only_test_world/v1`). It records `derived_world_sha256` and `source_world_sha256` as 16-hex prefixes; the checker verifies that the actual SHA-256 starts with each prefix and reports the limitation explicitly.
