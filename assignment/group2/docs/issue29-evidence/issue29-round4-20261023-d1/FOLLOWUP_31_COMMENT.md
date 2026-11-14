## 第四轮更新（run `issue29-round4-20261023-d1`，PR #30 head `f86dda8`）

### 1. 第 2 项（#21 完成握手行与 `wait_before_boundary`）**已修**，不再是 follow-up

trace 契约新增 `final_gate_result = "completed"`（只在 gate reason 与完成身份都匹配时），
`wait_before_boundary` 在第四轮 4.2 恢复 **PASS**（denied 样本 2037，
`minimum_waiting_body_clearance_to_permission_boundary_m = 0.88499 m`）。
详见 #21 的评论与 [`ROUND4_ANALYSIS.md`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/ROUND4_ANALYSIS.md) §6.2。

### 2. 减速区间按 cruise 缩放（第三轮 E2，本轮实测确认）

`_speed_from_obstacles` 在 stop 与 slow 之间取 `cruise_speed_mps × ratio`，而 demo 的
cruise 是 25.0，导航上限只是之后的 min。因此减速带从"间隙 10 m"开始并不成立：
5 m/s 目标要间隙 < **5.6 m** 才开始限速，8 m/s 目标要 < **6.6 m**
（[`phase0_facts.json`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/phase0_facts.json) 的 E2 表）。这解释了第三轮"按 5 m/s
接近最终间隙约 1.9 m"的估算为什么偏低，也是本轮必须加包络的原因。

### 3. 包络：已实现并启用（只在收紧方向）

`BasicPlanner.obstacle_envelope_decel_mps2`（默认 None，行为不变）把非零目标再压到
`sqrt(2 a max(0, clearance − 5.0))`；demo 显式传 **2.5 m/s²**（与
`traffic_comfort_deceleration_mps2` 同值）。触发规则是**开跑前**写死的：离线模型在
8 m/s 下预测接触（−0.23 m），于是实现包络并重预测到 4.19 / 4.15 m；实测最终间隙
**4.758 / 4.764 m**。P1 仍为 0/4300 个 0 速度周期、P3 仍 22/22。

### 4. 融合加固与扫描时效

* 丢弃条件改为：bbox 宽度覆盖率 ≥ 0.5 的簇里没有任何走廊内簇 + 至少一个走廊外簇覆盖
  ≥ 0.5 + 该簇在 2.0 m 距离容差内；有走廊内簇时永远按威胁处理；
* 扫描时间戳超过 `max_perception_age_s`（或晚于 perception）时本周期不融合，
  `range_fusion.skipped_reason` 记录原因；`max_perception_age_s=None` 时行为不变；
* 真实 `normal_F_left` 里 `dropped_detections` 从 410 降到 **335**：75 个保留下来的
  相机检测在 45 个周期把目标速度压到 9.61 m/s，但**没有**产生 0 速度周期或 HOLD。

### 5. 第三轮 P2 的窗口判据 [4.0, 6.0] m **作废**

该场景 t = 0 的保险杠间隙只有 3.6225 m（8.000 − 0.70 − 3.6775），窗口在该几何下不可达；
第三轮的其余三条（不释放、不接触、停下时间隙 ≥ 2 m）成立。第四轮的接近场景改用
"完成时间隙 12 m、停车点 7 m 之后"的几何，并用 A1–A3 判定。

### 6. 新增（本轮发现，只记录）

* **`physics_solid_stationary` 的碰撞体不是帕车 PROTO**：运行时把它替换成 4.2 × 1.8 ×
  1.25 m 的 Solid 盒（`lane_change_scenario_runtime._physics_solid_export`），盒心在节点
  原点，可碰撞车尾在原点后 **2.1 m**，比 ToyotaPriusSimple PROTO 的 0.70 m 深 1.4 m。
  第三轮的 N1（`parked_proto`）不受影响；第四轮的接近场景按 2.1 m 更正了 oracle 与
  模型的几何（判据没改）。
* **地图换道边 30.5° kink 触发曲率限速**：`G_V_B_2_3:F0:00016 → F1:00018` 在 5.94 m
  内横移 3.5 m，路径曲率规则把 `curvature_mps` 反复压到 1.0（第四轮 5 m/s 运行 3000 个
  周期里 1915 个），实际接近速度只有 1–2.5 m/s，远低于 5/8 m/s 的命令上限。
  这不是安全问题，但会让"按命令速度接近"的场景跑不出命令速度。

复现：[`ROUND4_ANALYSIS.md`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/ROUND4_ANALYSIS.md)、
[`phase2_drop_replay.json`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/phase2_drop_replay.json)、
[`phase3b_replay_envelope.json`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/phase3b_replay_envelope.json)、
[`phase4_final_check.json`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue29-lane-change-obstacle-stop/docs/issue29-evidence/issue29-round4-20261023-d1/phase4_final_check.json)。
