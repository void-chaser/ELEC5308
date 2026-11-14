## 第四轮结果（run `issue29-round4-20261023-d1`，PR #30 head `f86dda8`）

**建议：合并后在 `main` 上按 [POST_MERGE_CHECKLIST.md](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/POST_MERGE_CHECKLIST.md) 复验一次，通过后再关闭。#29 不由本轮关闭，PR 也不合并。**

### 验收条款逐条对照

| 条款 | 结果 | 证据 |
|---|---|---|
| 误差预算说明哪些项造成误判，并给出实测数字 | **PASS** | 第一轮 ROOT_CAUSE §3 的 R1–R6；第三轮 §1.2 复测相机测距偏差 +1.73~+2.98 m（中位 +1.94 m）；本轮 §0 的 E1–E5 复核：[`phase0_facts.json`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/phase0_facts.json) |
| 单测锁定修正后的行为（含"走廊内/目标车道有车仍会停"的负对照） | **PASS** | `test_issue29_completion_label.py`（4 条真实 trace 行）、`test_issue29_range_fusion_hardening.py`（窄簇/走廊内优先/真实 S1/过期扫描）、`test_issue29_obstacle_envelope.py`；全套 **1069 passed**，ruff clean |
| 新的 Webots `normal_F_left`：`completion_feedback`、结束横向误差 ≤ 0.35 m、没有归因到 GRID_PARKED_006 的障碍停车、trace 有 `obstacle_nearest` | **PASS** | 第四轮 4.1：runner **FINAL_PASS / exit 0**，analyzer **PASS/PASS/0**，verifier `lane_change_complete` PASS（33.68 s），完成时 `x = -155.2548`（距目标车道中心 **0.0048 m**），**0 个 `obstacles_mps==0` 周期**、0 HOLD、0 急停；`obstacle_nearest` 字段齐全。[`phase4_normal_check.json`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/phase4_normal_check.json) |
| 不因为换道进行中而放宽任何安全阈值；Supervisor 真值不否决感知障碍 | **PASS** | stop 5.0 / slow 10.0 / margin 0.35 / hysteresis 1.0 / missed 1 / 12° / 0.15 s / 15 m / 3 s TTC 与 main 逐项相同；只新增"更保守"的包络（默认 None）与扫描时效（默认关闭）；`src/` 无 Webots 依赖；Supervisor 真值只用于离线 oracle |
| CI 绿 | 本地 `1069 passed` + ruff clean；远端 CI 见 PR #30 checks（本轮未合并） | — |

### 本轮补上的闭环证据（接近前车）

预注册判据 A1–A4 与包络触发规则写在
[`ROUND4_ANALYSIS.md`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/ROUND4_ANALYSIS.md)（开跑前 06:45，head `f86dda8`）。

| case | 完成换道 | 首次 `obstacles_mps==0` | 最终保险杠间隙 | A1 不接触 | A2 ≥2 m | A3 不释放 | A4（记录） |
|---|---|---|---|---|---|---|---|
| 5 m/s | 10.18 s | 14.35 s / 4.957 m | **4.758 m** | PASS | PASS | PASS | 是 |
| 8 m/s | 7.91 s | 10.85 s / 4.997 m | **4.764 m** | PASS | PASS | PASS | 是 |

曲线：[5 m/s](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/approach_5mps_gap_speed.png) · [8 m/s](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/approach_8mps_gap_speed.png)；
判定原文：[`approach_5mps_oracle.json`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/approach_5mps_oracle.json)、
[`approach_8mps_oracle.json`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/approach_8mps_oracle.json)。

离线模型（生产 `_speed_from_obstacles` + demo 控制律 + 标定动力学）在 8 m/s 下
预测接触（最终间隙 −0.23 m），因此按预注册规则实现了运动学包络
`obstacle_envelope_decel_mps2`（demo 传入与 `traffic_comfort_deceleration_mps2`
相同的 2.5 m/s²），重预测 4.19 / 4.15 m；实测比模型多 0.57 / 0.61 m，原因是 demo 的
曲率限速（3000 个周期里 1915 个 `curvature_mps = 1.0`）把实际接近峰值压到 3.98 / 5.78 m/s。

### 本轮修掉的两个旧问题

1. **#21 完成握手行被标成 denied**：`final_gate_result` 新增 `"completed"`（只在
   reason 与 `completed_lane_change_identity` 都匹配时），`wait_before_boundary`
   恢复 **PASS**（见 #21 的评论）。
2. **融合丢弃条件过宽 + 扫描无时效检查**：丢弃改为"bbox 宽度覆盖率 ≥ 0.5 且没有
   走廊内簇覆盖"；过期/未来时间戳的扫描本周期不融合（`range_fusion.skipped_reason`）。
   真实运行里丢弃数从 410 降到 335，**没有**产生 0 速度周期或 HOLD。

### 仍然存在的已知限制

见 #31（本轮已补充：减速带按 cruise 缩放、包络现状、融合/时效、P2 窗口判据作废、
`physics_solid_stationary` 的 4.2 m 碰撞盒与帕车 PROTO 的 0.70 m 车尾差 1.4 m、
以及地图换道边 30.5° kink 导致曲率限速）。

### 复验建议

合并（squash，提交信息 `Refs #29 #21 #20`）后按
[POST_MERGE_CHECKLIST.md](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/POST_MERGE_CHECKLIST.md) 在 `main` 的 worktree 上
跑一次 `normal_F_left`（需自带 `checkpoints/` 与 `yolo26n.pt`），判据同 4.1，
把结果追加到本 issue 再关闭。
