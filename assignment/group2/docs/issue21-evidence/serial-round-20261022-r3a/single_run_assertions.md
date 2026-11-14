# 单例断言清单（normal_F_left，serial-round-20261022-r3a）

判定口径来自提示词 §5.2 与 README 的关闭门槛；数据取本轮最后一次运行 `run-normal-F-left-r3c/`（36 s，0.225x），并与 `run-normal-F-left-r3/`、`run-normal-F-left-r3b/` 交叉核对。

原始证据：

- `run-normal-F-left-r3c/webots/ego_trace.jsonl`（3600 行）、`acceptance_summary.json`、`process.json`、`command.json`
- `run-normal-F-left-r3/`、`run-normal-F-left-r3b/`（各 4500 行）
- `check-only/adapter_report.json`、`adapter_report.json`、`provenance.json`

## 结论

**单例不通过。** 6 条 PASS、1 条 FAIL、2 条 INSUFFICIENT_EVIDENCE；失败点为"障碍物规则在冻结路径 19.8 m 处把车停住"（感知侧，见 [report.md](report.md) §7.4）。overall `RUNNER_FAILED`。

## 逐条

| # | 断言 | 状态 | 证据 |
|---|---|---|---|
| 1 | 路线中有准确的 typed edge | **PASS** | `acceptance_summary.json → lane_change_completion_oracle.route_contains_exact_edge = true`、`edge_key = 1:13:G_V_B_2_3:F0:00015->G_V_B_2_3:F1:00017:change_left`、`route_epoch = 1`；`adapter_report.json → assertions[0] = PASS` |
| 2 | 许可与观测的身份/时间匹配 | **PASS** | `exact_edge_acceptance_rows = 1`；trace 授权周期 25.88 s `boundary_permission_key = 729306dd…`、`permission_range_m = [20,59]`、`crossing_range_m = [20,84]`、`observation_age_s ≤ 0.01`、`packet_source = webots_supervisor_world_truth` |
| 3 | 授权前没有普通 NavigationGoal 偷渡目标车道 | **PASS** | 授权前 2387 个带 `planned_local_path_m` 的周期，路径点横向最大 **0.00371 m**（源车道内） |
| 4 | 授权后 planner 接管 | **PASS** | 25.88 s `final_gate_result = accepted`、`final_gate_reason = planner_accepted_exact_edge`，此后 1013 个周期保持 `EXECUTING`，`lane_change_phase = ACTIVE` |
| 5 | 实际越过 1.75 m 分隔线 | **PASS** | 相对目标车道中心 3.500 → **0.372 m**，即相对源车道中心 **3.128 m** > 1.75 m（R2 最大只有 1.428 m，从未越线） |
| 6 | 同一 route epoch/edge 的完成反馈 | **FAIL / INSUFFICIENT_EVIDENCE** | `identity_completion_feedback_rows = 0`、`completion_feedback` 全为 null；原因：`progress = 19.82 m < 23.5 m`，车辆在 32.99 s 被障碍物规则停住（`obstacles_mps = 0`，YOLO `vehicle` 5.58–6.03 m） |
| 7 | 目标车道稳定 ≥3 s | **PASS（横向）/ INSUFFICIENT（分析器口径）** | 实测：横向误差 ≤0.75 m 持续 **4.75 s**（31.25–36.00 s，最大 0.748 m）；分析器要求完成反馈后 `IDLE` 的稳定窗口，故其 `stable_target_lane_samples = 0` |
| 8 | analyzer 与 adapter 证据绑定 | **FAIL（overall）** | `adapter_report.json → status = RUNNER_FAILED`、`final_analysis_status = INSUFFICIENT_EVIDENCE`；两条 PASS 见上 |
| 9 | `expected.outcome = lane_change_complete` | **INSUFFICIENT_EVIDENCE** | 见 #6；`lane_change_completion_oracle.complete = false` |

## §5.3 附加核对（执行期 1013 周期）

| 项 | 要求 | 实测 | 状态 |
|---|---|---|---|
| 执行期视觉冲突周期数与占比 | 越低越好 | **0 / 1013 = 0%**（R2：3075/3413 = 90%；诊断运行 1075/1413 = 76.1%） | **PASS** |
| HOLD 次数与最长时长 | 有界 | **0 次**，`lane_change_hold_elapsed_s` 全为 null | **PASS（未触发）** |
| `perception_age_s` | ≤0.30 | 最大 **0.040** | **PASS** |
| `observation_age_s` | ≤0.15 | 最大 **0.010** | **PASS** |
| `observation_from_future` | 0 | **0** | **PASS** |
| `packet_age_s` | ≤0.05 | 最大 **0.010** | **PASS** |
| 真值覆盖 | valid | `coverage_valid` 全 true，`packet_rejection_reason` 全 null | **PASS** |
| sim/wall | 参照 0.19–0.23x | 36 s / **160.2 s = 0.225x** | **PASS** |
| 最大车速 | — | 4.555 m/s | 记录 |

## 失败点（r3c）

- 32.99 s 起静止：`target_speed_mps = 0`、`emergency_stop = false`、`throttle = 0`、`brake = 0`。
- `speed_limit_sources = {cruise 25.0, curvature 15.0, traffic 25.0, obstacles 0.0}` → 由障碍物规则产生。
- `obstacle_nearest = {class_name: vehicle, distance_m: 5.58–6.03, lateral_bounds_m: [0.52, 3.02], confidence: 0.38–0.66, overlapping_count: 1}`。
- 同周期真值：`front_gap_m = null`、`front_clear = true`、`front_coverage_valid = true` → 登记车辆中目标车道为空。
- 结论：感知障碍物与真值不一致（假阳性 / 未登记物体 / 投影误差），属 hazard 规则，不属 Issue #21 换道契约。

## 原始输出（保留）

- 三次运行的 `webots/`（trace、supervisor 事件、publisher packets、acceptance summary、process/command）全部保留。
- `diag-run/` 保留诊断运行的 trace 与 4000 帧录像；`frames_overlay/` 是 `diagnosis_r3.md` 里的 5 张代表帧。
- 离线脚本保留在未跟踪目录 `.issue21-diag-r3/`（`validate_band2.py`、`final_classify.py`、`mechanism.py`、`frames_flip.py`、`make_figures.py` 等）。
