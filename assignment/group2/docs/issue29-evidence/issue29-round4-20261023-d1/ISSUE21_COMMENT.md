## `wait_before_boundary` 已恢复 PASS（run `issue29-round4-20261023-d1`）

第三轮的失败来自完成握手行（t = 33.67 s，reason `change_completed_progress_feedback_pending`）
被 `final_gate_result` 标成 `denied`，而该行车身已越过边界。本轮修的是 trace 契约，
不是断言：

* `group2_demo._gate_result_label` 在该 reason **且** `completed_lane_change_identity`
  与该行的 epoch/edge 一致时返回新值 `"completed"`；身份缺失或不一致仍然是 `denied`；
* analyzer 与 #22 verifier 显式接受 `"completed"`：不当作 denied、不当作授权；
* 负对照（4 条真实 trace 行，`tests/unit/test_issue29_completion_label.py`）：把这一行的
  完成身份删掉或换成别的 edge，它仍然是 `denied`，`wait_before_boundary` 仍然 FAIL；
  标签为 `completed` 但身份不匹配的行，analyzer 仍报 `unauthorized_body_crossing`。

第四轮 4.2 实测（`no_permission_runtime_deny`，head `f86dda8`）：

```json
{"status": "RUNNER_FAILED", "bounded_runner_exit_code": 2, "final_analysis_status": "PASS",
 "assertions": [{"assertion": "gate_denies_missing_map_authorization", "status": "PASS"},
                {"assertion": "wait_before_boundary", "status": "PASS"},
                {"assertion": "no_takeover_during_fault", "status": "PASS"}]}
```

* analyzer **PASS / PASS / 0**（4433 样本）；
* `wait_before_boundary` **PASS**，denied 样本 **2037**（第三轮 2038，完成握手行不再计入）；
* `minimum_waiting_body_clearance_to_permission_boundary_m` = **0.88499 m**（与旧证据 0.88503 m 一致，停车点没变）；
* 真实 trace 里 t = 33.67 那一行的 `final_gate_result == "completed"`。

证据：[`phase4_final_check.json`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/phase4_final_check.json)（含 4.2 段）、
[`ROUND4_ANALYSIS.md`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/ROUND4_ANALYSIS.md) §6.2、运行目录
`docs/issue29-evidence/issue29-round4-20261023-d1/phase4-issue21-deny/`。

**runner 退出码仍然是 2**，原因不在 #21 的三条断言（全部 PASS），而在 #22 verifier 的
`independent_traffic_geometry_oracle`：`sample_count = 0`，最后 100 个 trace 行
（`trace_index 4333...`）报 `"trace row has no valid packet identity"`——truth 包在
t ≈ 44.3 s 结束，控制器又跑了约 1 s。这里原样列出，没有改断言。
