# 单例断言清单（normal_F_left，serial-round-20261022-r2a）

判定口径来自提示词 §2.4/§2.5 与 README 的关闭门槛。原始证据目录：

- 运行 1（修复前）：`run-normal-F-left/`（`adapter_report.json`、`webots/acceptance_summary.json`、`webots/ego_trace.jsonl` 4000 行、`webots/process.json`）
- 运行 2（时间基准修复后）：`run-normal-F-left-r2/`（同上，ego_trace 6000 行）
- check-only：`check-only/adapter_report.json`
- provenance：`provenance.json`

## 结论

**单例不通过。** 两条断言 PASS，换道完成 INSUFFICIENT_EVIDENCE；失败点为 `visual_map_conflict`（运行 2）。按提示词 §2.6，停在该失败点，不扩展矩阵。

## 逐条

| # | 断言 | 状态 | 证据 |
|---|---|---|---|
| 1 | 真实 A* 路线含准确 typed edge | **PASS** | `adapter_report.json` → `assertions[0].status = PASS`（checker `preflight_and_actual_route:exact_edge_identity`）；`webots/acceptance_summary.json`；trace 首个 EXECUTING 周期 `edge_key = 1:13:G_V_B_2_3:F0:00015->G_V_B_2_3:F1:00017:change_left`、`route_epoch = 1` |
| 2 | 许可与观测的身份/时间匹配 | **PASS** | `adapter_report.json` → `assertions[1].status = PASS`；trace 中授权周期 `boundary_permission_key = 729306dd...`、`permission_range_m = [20,59]`、`crossing_range_m = [20,84]`、`observation_timestamp_s` 与 `now` 差 0.01 s、`packet_source = webots_supervisor_world_truth` |
| 3 | 授权前没有普通 NavigationGoal 偷渡目标车道 | **PASS** | 授权前 2387 个带 `planned_local_path_m` 的周期，所有路径点横向最大值 **0.003712 m**（源车道内），没有目标车道几何 |
| 4 | 合法授权后 planner 接管（EXECUTING） | **PASS** | trace：25.88 s `gate = accepted / planner_accepted_exact_edge`，`planner_state = EXECUTING`，此后 3413 个周期保持 EXECUTING（运行 2） |
| 5 | 实际横向运动越过分隔线（虚线在 +1.75 m） | **FAIL** | 运行 2 执行期 ego 相对源车道中心最大左移 **1.428 m**（运行 1 为 0.875 m）；未跨 1.75 m |
| 6 | 同一 route epoch/edge 的完成反馈 | **INSUFFICIENT_EVIDENCE** | 两轮 `completion_feedback` 都为 null（6000/4000 行）；`active_lane_change_identity` 未出现完成态 |
| 7 | 目标车道稳定 ≥3 s | **INSUFFICIENT_EVIDENCE** | 从未进入目标车道：执行末尾（59-60 s）相对目标中心横向仍为 2.072 m，相对源中心 1.428 m |
| 8 | analyzer 与 adapter 证据绑定检查 | **FAIL（overall）** | `adapter_report.json` → `status = RUNNER_FAILED`、`final_analysis_status = INSUFFICIENT_EVIDENCE`；两条 PASS 见上 |
| 9 | 换道完成后跑通（`expected.outcome = lane_change_complete`） | **INSUFFICIENT_EVIDENCE** | 失败点 `visual_map_conflict`（§ 下） |

## §2.5 附加核对（运行 2，执行期 3413 个周期）

| 项 | 要求 | 实测 | 状态 |
|---|---|---|---|
| `perception_age_s` | ≤0.30 | max 0.040 | **PASS** |
| `visual_lane_result_age_s` | >0.20 不参与视觉冲突判定 | max 0.040；>0.20 周期数 0 | **PASS（分支未触发）** |
| `observation_age_s` | ≤0.15 | max 0.010（338 个已构造观测） | **PASS** |
| `packet_rejection_reason` | 无积压类拒绝 | 全为 null；`packet_age_s` max 0.010 | **PASS** |
| sim/wall | 对照 §0.3（0.28） | 0.247（243.3 s / 60 s） | **PASS（同量级）** |
| 12° 航向修复真机验证 | 旧门会拒的真实姿态应被接受 | 航向误差 max **13.40°**（3098 周期 >12°），修正误差 max 1.78°，横向偏差 max 0.146 m | **PASS** |
| 时间基准修复 | 执行期不应再有 `observation_from_future` | 运行 1：287/1413；运行 2：**0/3413** | **PASS** |

## 失败点（运行 2）

- 29.10 s 起 `builder_denial_reason = visual_map_conflict`，占执行周期 **3075/3413 = 90%**；最终 `final_gate_reason = observation_timestamp_invalid` 是空观测的派生原因（trace 中 `observation_constructed = false`、`packet_age_s = 0.01`）。
- 该周期的视觉-地图偏差：`visual_source_max_delta_m = 2.02`、`visual_target_max_delta_m = 2.26`（5/10/15 m 最大值），两条车道中心相距 3.5 m → 视觉中心线在"两车道走廊"之外约 0.38 m。静态停住后（32.5-60 s）仍为 2.18 / 1.99。
- 直接后果：`BasicPlanner` 的 `lane_change_hold` 置零速度并 `emergency_stop`，车辆从 4.3 m/s 减速停住，进度停在 11.85 m / 25 m。

## 原始输出（保留）

- `run-normal-F-left-console.log`、`run-normal-F-left-r2-console.log`：adapter 的 stdout/stderr 全文。
- 每次运行的 `webots/verifier_stdout.log`、`webots/verifier_stderr.log`、`webots/acceptance_summary.json`、`issue21_analysis/summary.json`。
- `webots/process.json`：argv、cwd、wall_time、exit_code、锁 owner 与释放记录。
