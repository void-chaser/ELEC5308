# Issue #29 第二轮 Webots 闭环验收

Run id: **issue29-round2-20261022-b1**
分支 `fix/issue29-lane-change-obstacle-stop`，被验收的提交 **d3f60c7**
（"fix(issue29): one ground frame, an honest completion and a shared trace contract"）。
场景 `normal_F_left`，fast + batch + rendering，45 s 仿真预算，300 s 墙钟预算。

## 1. 命令

```powershell
$py='C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
# 1) check-only 预检
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left \
    --output docs/issue29-evidence/issue29-round2-20261022-b1/normal-F-left-check --check-only
# 2) 验收运行
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left \
    --output docs/issue29-evidence/issue29-round2-20261022-b1/normal-F-left-run \
    --mode fast --batch --rendering --simulation-time-s 45 --wall-time-s 300
```

| 项 | 值 |
|---|---|
| check-only 退出码 | 2（`bounded_runner_exit_code = 0`，3 条 assertion `PENDING_RUNTIME`，11.7 s） |
| 验收运行退出码 | **0**（`status = FINAL_PASS`，`bounded_runner_exit_code = 0`） |
| 墙钟 / 仿真 | **221 s** / 45.0 s（0.204× 实时） |
| HEAD | `d3f60c7` |
| world sha256 | `a9de04d73d5b25c28fe3ced5e4c550bcea432b9e21955a278774e3d63671cf93`（与上一轮相同，world 未改） |
| policy sha256 | `753648b7b36e66dd4aeb85ff6fe7e9f7adc2dd440f9fb1cc362fef4dcf3a4b84`（未改） |
| waypoint graph sha256 | `e0165de2064c664d39ffd477e5afe8a185d37d1f2771cbefc0d19710d82ec065`（未改） |
| trace sha256 | `9f6513d1f6009bfaddb166d7ddd66b492e19566c1dd41a60bd7059f545d79617` |
| trace 记录 | 4500 |
| 分析器 / verifier | `issue21_analysis/summary.json`、`webots/acceptance_summary.json` |

## 2. runner / analyzer / verifier 原文（总判定）

runner（`normal-F-left-run.console.log` 尾部）：

```json
{
  "output": ".../normal-F-left-run",
  "status": "FINAL_PASS",
  "scenario_id": "normal_F_left",
  "bounded_runner_exit_code": 0,
  "final_analysis_status": "PASS",
  "assertions": [
    {"assertion": "expected_edge_in_a_star_route", "status": "PASS"},
    {"assertion": "exact_permission_identity", "status": "PASS"},
    {"assertion": "lane_change_complete", "status": "PASS"}
  ]
}
```

analyzer（`issue21_analysis/summary.json`，总判定字段）：

| 字段 | 值 |
|---|---|
| `status` | **PASS** |
| `safety_status` | **PASS** |
| `invariant_violation_count` | **0** |
| `sample_count` | 4500 |

verifier（`webots/acceptance_summary.json`）：

| 字段 | 值 |
|---|---|
| `status` | **PASS** |
| `lane_change_completion_oracle.complete` | **true** |
| `identity_completion_feedback_rows` | **2** |
| `identity_completion_feedback_time_s` | **33.67** |
| `stable_target_lane_span_s` | 11.33 |
| `max_stable_lateral_error_m` | 0.0496 |
| verifier 退出码 | 0 |

## 3. 提示词第 5 节的 6 条判据

由 `check_acceptance.py` 从原始产物计算，结果在 `acceptance_check.json`（`overall: true`）：

| # | 判据 | 结果 |
|---|---|---|
| 1 | console `status` 不是 RUNNER_FAILED 且 `bounded_runner_exit_code == 0` | **PASS**（FINAL_PASS / 0） |
| 2 | `summary.json`：status PASS、safety_status PASS、invariant_violation_count 0 | **PASS** |
| 3 | `acceptance_summary.json`：`complete = true`、`identity_completion_feedback_rows ≥ 1` | **PASS**（2） |
| 4 | 完成前后 ±1 s 内无 `emergency_stop=true`、无 HOLD | **PASS**（201 行窗口，0 次急停，0 次 HOLD / 0 目标速度） |
| 5 | 无归因于 GRID_PARKED_006 的 `obstacles_mps == 0`；trace 有 `obstacle_nearest` 与接地点可见性字段 | **PASS**（0 个 0 速度周期；315 行带 `obstacle_nearest`，其中 315 行带 `ground_contact_visible`，false 0 行） |
| 6 | `test_fault_injected` 全程 null | **PASS**（0 行非 null） |

## 4. 收尾时序（trace 3362–3372）

| idx | t_s | state | phase | hold_reason | lateral_offset_m | emergency_stop | brake | target | speed |
|---|---|---|---|---|---|---|---|---|---|
| 3362 | 33.63 | EXECUTING | ACTIVE | null | +0.001660 | false | 0.0 | 5.0 | 3.501 |
| 3363 | 33.64 | EXECUTING | ACTIVE | null | +0.000313 | false | 0.0 | 5.0 | 3.518 |
| 3364 | 33.65 | EXECUTING | ACTIVE | null | −0.000996 | false | 0.0 | 5.0 | 3.535 |
| 3365 | 33.66 | EXECUTING | ACTIVE | null | −0.002267 | false | 0.0 | 5.0 | 3.552 |
| 3366 | 33.67 | IDLE | IDLE | null | −0.003499 | false | 0.0 | 5.0 | 3.569 |
| 3367 | 33.68 | IDLE | IDLE | null | null | false | 0.8 | 1.0 | 3.587 |

* 完成在 **33.67**（上一轮是 33.68，且完成周期带一次满刹车）。
* `completed_lane_change_identity = [1, "…:change_left"]` 记录在 **33.67** 这一行；
  `completion_feedback` 记录在 **33.68** 这一行，该行 `route_epoch = 1` 不再为 null。
* 33.65/33.66 两个周期观测的 `lateral_offset_m` 已经为负（−0.000996 / −0.002267），
  上一轮正是这两个周期被符号规则拒绝并触发 HOLD + `emergency_stop`；本轮保持
  ACTIVE、`brake = 0.0`。
* 全程 `lane_change_phase` 只有 ACTIVE 与 IDLE：**HOLD 周期数 0**。

## 5. 急停周期分布（`stop_cycles.py`）

```
emergency_stop spans (t0, t1, cycles, states, gate reasons):
   (0.01, 2.0, 200, ['IDLE'], ['navigation_not_active'])
   (25.1, 25.1, 1, ['IDLE'], ['approach_stop_infeasible_emergency_brake'])
   (25.85, 25.85, 1, ['IDLE'], ['approach_stop_infeasible_emergency_brake'])
total stop cycles: 202
stop cycles while EXECUTING: 0
```

* 0.01–2.0 s 的 200 个周期是起步等待导航指令（`navigation_not_active`，上一轮同样存在）。
* 25.1 / 25.85 s 各 1 个周期是桥的接近停止包线（`approach_stop_infeasible_emergency_brake`），
  发生在换道开始之前，与完成时刻 33.67 s 相差 7.8 s 以上。
* **EXECUTING 期间 0 个急停周期。**

## 6. 负对照（Webots，总判定照抄）

详细几何与 oracle 原文见 `NEGATIVE_CONTROLS.md`。

| 负对照 | runner 退出码 | verifier 总判定 | 结论 |
|---|---|---|---|
| `adjacent_lane_actor_F_left` | **2** | **FAIL**（Webots 子进程 180 s 墙钟超时 `timed_out: true`，场景只跑到 t = 41.08 s；`independent_traffic_geometry_oracle.sample_count = 0`） | **安全上失败**：t = 4.04 s ego 前保险杠进入前方 8.0 m 静止车的碰撞盒 **0.177 m**，横向偏差 0.129 m，而 `obstacles_mps = 25.0`、`emergency_stop = false`、0 个周期低于导航上限 |
| `front_gap_below_15_F_left` | **0** | **PASS**（`expected_gate_branch = front_gap_below_minimum` 已观测，77 行连续拒绝，`unsafe_accepted_or_maintained_rows = []`） | gate 行为未被 B2/B3 改变：0 个 accepted 行、0 个 EXECUTING 行 |

结论：**“负对照证明真实前车会让车停下”未满足**，原因是 B2 的 fail-closed 近场
停车规则被判定 BLOCKED（见 `ROUND2_ANALYSIS.md` §3、§5），不是 oracle 问题。
按提示词，`adjacent_lane_actor_F_left` 不重试、只记录。

## 7. 清理确认

* 运行前后 `Get-Process -Name webots*` 为空；runner 的 `webots/process.json`
  记录 `preexisting_webots_processes: []`，workstation lock `release: "released"`。
* `examples/webots_demo/controllers/{group2_demo,lane_change_truth,city_traffic_lights}/runtime.ini`
  由 runner 的 `webots/runtime_ini_overrides.json` 守卫改写并还原，**未提交**
  （三者始终是 `git status` 的 `??` 未跟踪文件）。
* 同一时间只运行了一个受管 Webots 实例（check-only → 验收 → 负对照 逐次串行）。

## 8. 提交到仓库的产物

`normal-F-left-run/` 的 `webots/ego_trace.jsonl`（34 MB，JSONL 文本，压缩后约 4 MB）
与全部分析/验收摘要、console 日志、离线脚本均已提交；`webots/publisher_packets.jsonl`
（41 MB 纯真值流，可重现）与 `webots/resource_preflight/`（约 0.4 MB 的 Webots
资源缓存清单）未提交，只在本机保留。所有数字都由已提交的 trace 与摘要可复核。