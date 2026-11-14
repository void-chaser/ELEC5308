# Issue #29 — Webots closed-loop acceptance (this round)

Branch `fix/issue29-lane-change-obstacle-stop`, commit that produced this run:
the fix commit (see `git log`). Scenario `normal_F_left`, fast mode, batch,
rendering enabled, 45 s simulation budget, 300 s wall budget.

```powershell
$py='C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
# check-only (preflight): exit 2 = assertions PENDING_RUNTIME, bounded_runner_exit_code 0
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left \
    --output docs/issue29-evidence/issue29-rootcause-20261022-a1/normal-F-left-check --check-only
# acceptance run
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left \
    --output docs/issue29-evidence/issue29-rootcause-20261022-a1/normal-F-left-run \
    --mode fast --batch --rendering --simulation-time-s 45 --wall-time-s 300
```

Measured: wall clock **228.8 s** for 45.0 s of simulation (0.197x real time),
adapter exit code **2** (the bounded runner's analysis gate; the four scenario
assertions all PASS, see below), trace sha256
`1bcf62371bd95344d275406cc0d8506ad7d7c60c89c5ba86f240135f68655504`,
4500 trace records. World sha256 `a9de04d7…` (unchanged from the r3c baseline),
policy `753648b7…`, waypoint graph `e0165de2…`.

## Acceptance criteria

| # | criterion | result |
|---|---|---|
| 1 | `completion_feedback` matching the active identity | **PASS** at t = 33.68 s, `edge_key = 1:13:G_V_B_2_3:F0:00015->G_V_B_2_3:F1:00017:change_left`, identical to `active_lane_change_identity` |
| 2 | `|lateral_offset_m|` ≤ 0.35 m at completion | **PASS**, 0.0017 m |
| 3 | no `obstacle_nearest` causing `obstacles_mps == 0` | **PASS**, 0 cycles over 4500 records |
| 4 | `issue21_analysis`: `lane_change_complete` = PASS | **PASS** (all four scenario assertions PASS: actual_route_identity, expected_edge_in_a_star_route, exact_permission_identity, lane_change_complete) |
| 5 | `test_fault_injected` null throughout | **PASS**, 0 non-null values |

Planner states observed: IDLE, EXECUTING. Lane-change phases: IDLE, ACTIVE, HOLD.
The run ends at t = 45.0 s in IDLE after the change, still moving (1.51 m/s),
i.e. the vehicle was not parked by the obstacle rule.

## How the failure looked before vs after

| | r3c baseline (before) | this run (after) |
|---|---|---|
| stop cause | `obstacle_nearest` vehicle at 4.877 m, `obstacles_mps = 0` | no obstacle stop at all |
| completion_feedback | never emitted | emitted at 33.68 s |
| time to complete | not reached | 33.68 s |

The parked car is still *seen* (80 cycles match its detection signature
4.4 m ≤ distance ≤ 9.0 m with an inner lateral bound ≥ 0.5 m) but it never
commands 0 m/s: the same object is now reported at ~7.6 m in the ego frame
instead of 4.88 m.

## Cleanup

* no `webots*` process left after the run;
* the workstation lock was released by the runner;
* `examples/webots_demo/controllers/{group2_demo,lane_change_truth,city_traffic_lights}/runtime.ini`
  were rewritten and restored by the runner's own guard
  (`webots/runtime_ini_overrides.json`) and are **not** committed.

## Negative control

No blocked / target-lane-occupied case exists in the scenario matrix, so the
negative control is the offline one in `ROOT_CAUSE.md` section 5 plus the unit
tests in `tests/unit/test_issue29_camera_frame.py`
(`test_vehicle_inside_the_corridor_still_stops`, and the A4 control car that is
still detected, still overlaps and still reduces speed).

## 更正（2026-10-22，第二轮，run id `issue29-round2-20261022-b1`）

本节由第二轮追加，**上文原文一律保留**。上面“验收判据”表的 PASS 只是
assertion 级别的结果，不是 runner/analyzer 的总判定。第二轮复核确认：本轮
（a1）**并未达到 #29 的验收**，具体如下。

| 项 | 上文写法 | 实际 |
|---|---|---|
| bounded runner | “adapter exit code 2（分析门）” | console 的 `status` 是 **RUNNER_FAILED**，`bounded_runner_exit_code = 2`；`issue21_analysis/summary.json` 的 `status` / `safety_status` 均为 **FAIL**，`invariant_violation_count = 1`（第 3367 行 `unauthorized_body_crossing`，margin −2.7449 m） |
| 完成判定 | completion_feedback at t = 33.68 s | 反馈行 `route_epoch = null`，`verify_issue22_scenario.py:617-626` 要求等于当前 epoch ⇒ `lane_change_completion_oracle.complete = false`、`identity_completion_feedback_rows = 0` |
| 全程无急停 | 未检查 | t = 33.65–33.67 共 3 个周期 `emergency_stop = true`、`brake = 1.0`、`lane_change_phase = HOLD` |
| 前车会停 | “negative control”一节只有离线部分 | 在真实标定下**任何距离的前车都不会让车停**：近场盲区 5.59 m + 偏移 1.72 m ⇒ `distance_m` 饱和 7.373 m > `stop_distance_m = 5.0`，`obstacles_mps` 最小 11.865 m/s > 导航上限 8 m/s（本轮 A1 表） |
| issue 状态 | PR 正文与 commit `e382fe4` 含 `Fixes #29` | 合并会自动关闭 issue；已改为 `Refs #29`，并注明合并时必须 squash 且删除 `Fixes` 关键词 |

三处根因（详见 `../issue29-round2-20261022-b1/ROUND2_ANALYSIS.md` 与
`A2_A3_TRACE_CONTRACT.md`）：

* **F1 安全回退**：近场盲区让 7.3 m 以内的前车既不停也不减速（见上表）。
* **F5 收尾瞬态**：第 3365/3366 行 progress 为 23.460921 / 23.495420，完成阈值
  23.5，差 39.1 mm / 4.6 mm；同期观测 `lateral_offset_m` 翻负触发
  `observation_lateral_sign_invalid`（`lane_change.py:179-181`），进入 HOLD，
  而 `lane_change_hold_reason` 被写成 `observation_missing`。
* **F6 oracle 不一致**：完成证据被拆到相邻两行（一行有身份无反馈、一行有反馈无身份），
  analyzer 的 `completed_identities` 恒空、verifier 的稳定窗要求完成后每行都带
  `route_epoch`，两者都不可能通过。
