# Issue #29 第四轮：接近前车闭环证据、融合/时效加固与收口

Run id: **issue29-round4-20261023-d1**
分支 `fix/issue29-lane-change-obstacle-stop`，预注册时 head **f86dda8**
（第四轮新增提交 4f830dc / be6a4d0 / f86dda8）。
前几轮证据：`../issue29-rootcause-20261022-a1/`、`../issue29-round2-20261022-b1/`、
`../issue29-round3-20261023-c1/`。

本文件分两部分：

* 第 1–4 节是**开跑前写死**的判据、几何推导、离线预测与包络触发决定；
  写入时间 2026-10-23 06:45 (+11:00)，head f86dda8。之后**不得修改**。
* 第 5 节起是跑完之后追加的实测结果，只追加，不改上面任何一行。

---

## 1. 预先约定的判据（开跑前写死，A1–A4 原文）

本轮接近场景的判定只用第三轮的 `near_field_oracle.py`（按需扩展：actor 真实
x/y、ego 逐行航向、Prius 与 Tesla 碰撞盒），逐条给出：

* **判据 A1** 最小保险杠间隙 > 0（不接触）；
* **判据 A2** 最终静止间隙 ≥ 2.0 m；
* **判据 A3** 静止后直到场景结束不释放（actor 静止不动）；
* **判据 A4** 停车之前，ego 是否已经完成换道（`completion_feedback` 是否出现）
  照实记录，**不作为判据**。

预先约定的触发规则（3.3）：

> 如果离线预测在任一速度下不满足 A1 或 A2，就实现 3.4 的包络，然后重新预测，
> 直到两个速度都满足，再进入 Webots。

包络定义（3.4）：`BasicPlanner.obstacle_envelope_decel_mps2`（默认 None，行为不变）。
设置后 `_speed_from_obstacles` 在原结果基础上再取
`min(原结果, sqrt(2 · a · max(0, clearance − stop_distance_m)))`。

第 2 阶段（融合与时效）的预注册判据：

* P1（S1 全程，4300 个雷达回放周期）仍为 **0** 个 `obstacles_mps == 0` 周期；
* P3（真值几何 22 行）仍为 **22/22**；
* `dropped_detections` 相对第三轮的 **410** 的变化必须如实报告（离线重放见 §4.3，
  真值以第 4 阶段 Webots 运行为准）。

---

## 2. 场景几何（由 `derive_approach_geometry.py` 算出）

道路 `G_V_B_2_3`：站坐标 s 与 y 的关系 `y = s − 127.0`（由路点
`G_V_B_2_3:F0:00016` 的 `road_s_m = 47.5429`、`y = −79.4571` 定出）；
源车道 `F0` 中心 x = −151.75，目标车道 `F1` 中心 x = −155.25。

推导链（每一步的依据都写在脚本里）：

1. 换道边 `F0:00016 → F1:00018`，s = 47.5429 → 53.4857（图上两点间 kink 30.5°）；
2. 起跑点取边起点前 **3.5 m**（s = 44.0429，y = **−82.9571**），
   使 t = 2 s 的请求发生时换道边已在局部视野内（第三轮在边前 8.11 m 就被接受）；
3. 换道路径长度 **25.0 m**（`LaneChangePlanner.lane_change_length_m` 默认值）；
   第三轮实际在 accept + 23.68 m 完成，因此按 25.0 m 取**最坏情况**：
   s_complete = 44.0429 + 25.0 = **69.0429**；
4. 目标：换道完成时保险杠间隙 = **12.0 m**（比预注册的 8.0 m 多 4 m 余量），
   于是 actor 根部 s = 69.0429 + 0.70 + 3.6775 + 12.0 = **85.4204**（y = **−41.5796**）；
5. 停车点（间隙 5.0 m）s = **76.0429**，在完成点之后 **7.0 m**，
   在模板 goal（F1:00028，s = 83.2）之前 7.16 m、在扩展 goal（F1:00035，s = 104.0）
   之前 27.96 m；
6. 因此导航 goal 取 **F1:00035**（目标车道末端），换道边与其 goal waypoint 不变。

校验（全部通过，见 `approach_geometry.json` 的 `checks`）：

| 检查 | 值 | 结果 |
|---|---|---|
| 请求时中心间隙 > 15 m | 41.53 m | PASS |
| 完成时保险杠间隙 ≥ 8 m | 12.00 m | PASS |
| 停车发生在完成之后 | +7.00 m | PASS |
| 停车点在扩展 goal 之前 ≥ 10 m | 27.96 m | PASS |

actor 用模板里的 `GRID_PARKED_001`（ToyotaPriusSimple：单碰撞盒，车尾面在根部后
0.70 m；雷达平面看到的就是这个面，所以"雷达只能看到座舱盒"在 Prius 上不产生偏差）。
`control_mode = physics_solid_stationary`，去掉 velocity；ego 初速 0，
`target_speed_mps` 分别 5.0 与 8.0；`limits = {30 s, 500 s}`，
`stop_condition = simulation_time @ 30 s`。

## 3. 离线预测（`approach_model.py`，先于 Webots）

模型直接用生产决策路径：`BasicPlanner._speed_from_obstacles`（单个雷达检测，
距离 = 真值保险杠间隙 + 前悬）+ `BasicController._compute_speed_control`
（demo 的 speed_gain = 0.5）+ 标定的纵向动力学；控制周期 10 ms、扫描周期 50 ms。

纵向标定（`calibrate_longitudinal.py` → `longitudinal_calibration.json`）：
取第三轮 `normal_F_left` trace 中指令 ≥ 0.7、速度 < 5 m/s 的周期，对
`dv/dt` 取中位数：**油门 2.32 m/s²/单位**、**制动 5.38 m/s²/单位**
（brake 0.8 → 4.30 m/s²；第三轮 S2 满刹实测 4.17 m/s²，差 3%）。
整车线性回归的残差 RMS 1.70 m/s² 太大（含换道横向耦合），因此不用它。

### 3.1 未加包络（当前 head 的规则）

| 速度上限 | 首次 `obstacles_mps==0` | 该时刻间隙 | 该时刻速度 | 最小间隙 | 最终间隙 | A1 | A2 |
|---|---|---|---|---|---|---|---|
| 5 m/s | t = 7.91 s | 4.912 m | 4.231 m/s | 2.908 m | 2.908 m | PASS | PASS |
| 8 m/s | t = 6.26 s | 4.833 m | 7.117 m/s | **−0.201 m** | **−0.201 m** | **FAIL** | **FAIL** |

结论：**触发 3.4 的包络**（8 m/s 下规则第一次要求 0 时车还有 7.1 m/s，
余下 4.83 m 的间隙不够停）。

### 3.2 加包络（a = 2.5 m/s²，与 `traffic_comfort_deceleration_mps2` 同值）

| 速度上限 | 首次 `obstacles_mps==0` | 该时刻间隙 | 该时刻速度 | 最小间隙 | 最终间隙 | A1 | A2 | A3 |
|---|---|---|---|---|---|---|---|---|
| 5 m/s | t = 8.16 s | 4.956 m | 2.080 m/s | 4.202 m | 4.202 m | PASS | PASS | PASS |
| 8 m/s | t = 6.91 s | 4.880 m | 2.040 m/s | 4.141 m | 4.141 m | PASS | PASS | PASS |

两个速度都满足 A1/A2，因此按预注册规则进入 Webots。

**预测的已知偏差（跑之前就写明）**：模型不含相机车道线的曲率限速。第三轮
`normal_F_left` 实测 `curvature_mps` 在 25 与 1.0 之间以约 1 s 周期跳变，
闭环速度因此只在 1.0–2.5 m/s 之间振荡（换道执行期间除外，那时路径是冻结的
S 曲线，速度能到 4.5 m/s）。所以模型给出的是一组**上界**：实测接近速度很可能
明显低于 5/8 m/s，实测最终间隙很可能大于 4.2 m。差别在 §5 里逐项对比。

---

## 4. 第 2 阶段的预注册数字（重放）

### 4.1 P1 / P3（新规则，默认参数）

见 `phase2_replay_post_fusion.json`：P1 雷达通道 4300 周期 **0** 个 0 速度，
相机通道 315 周期 75 个 0（与第三轮相同）；P3 **22/22**。

### 4.2 P1 / P3（包络启用）

见 `phase3b_replay_envelope.json`：P1 雷达通道 4300 周期 **0** 个 0 速度，
P3 **22/22**；`normal_F_left` 全程没有走廊内障碍，包络不改变其回放。

### 4.3 `dropped_detections` 与 410

trace 只记录"最近的重叠检测"，被丢弃的检测没有 bbox，所以 410 个周期无法
直接用记录到的框重放。`phase2_drop_replay.py` 用记录的扫描重建相机框，给出
两种框模型（单个簇 / 全部走廊外簇的并集）× 0–30 px 余量的敏感性表：

| 框模型 | 余量 | 仍被丢弃 | 比例 |
|---|---|---|---|
| cluster | 0 px | 410/410 | 100% |
| cluster | 5 px | 410/410 | 100% |
| cluster | 10 px | 395/410 | 96.3% |
| cluster | 20 px | 275/410 | 67.1% |
| cluster | 30 px | 150/410 | 36.6% |
| union | 0 px | 400/410 | 97.6% |
| union | 5 px | 353/410 | 86.1% |
| union | 10 px | 306/410 | 74.6% |
| union | 20 px | 151/410 | 36.8% |
| union | 30 px | 125/410 | 30.5% |

**预注册的验收口径**：只要 P1 的雷达通道仍为 0 个 0 速度周期、且第 4 阶段的
Webots `normal_F_left` 仍为 0 个 `obstacles_mps==0` 周期，就认为"路边车误停
没有回来"；410 的真实变化以第 4 阶段 trace 的 `range_fusion.dropped_detections`
为准，不在离线阶段猜。
---

## 5. 第 3 阶段实测（跑完追加）

head `f86dda8`（未再改动 src）。world / policy / graph 的 sha256 与前两轮相同：
`a9de04d7…` / `753648b7…` / `e0165de2…`。两次运行串行、单实例，
`process.json` 记录 `preexisting_webots_processes: []`、workstation lock
`release: "released"`。

| case | 墙钟 / 仿真 | runner 退出 | #22 verifier |
|---|---|---|---|
| `approach_static_F_left_5mps` | 136.3 s / 30 s = 0.220× | **0** | **PASS** |
| `approach_static_F_left_8mps` | 153.0 s / 30 s = 0.196× | **0** | **PASS** |

### 5.1 A1–A4（oracle：`approach_oracle.py`）

actor 的 Supervisor 真值首末包都是 `(-155.249993, -41.5796)`，**位移 0.000 m**，
即场景里确实是静止车。ego 用逐行位姿与**逐行航向**；actor 的碰撞体不是帕车
PROTO，而是 `physics_solid_stationary` 导入的 **4.2 × 1.8 × 1.25 m Solid 盒**
（`lane_change_scenario_runtime._physics_solid_export`），盒心在节点原点，
所以**可碰撞车尾面在原点后 2.1 m**。这一点在预注册时按帕车 PROTO 的 0.70 m 估算，
跑完后按运行时源码更正（见 §5.3），判据本身没有改。

| 量 | 5 m/s | 8 m/s |
|---|---|---|
| 换道接受 | t = 2.01 s | t = 2.01 s |
| 换道完成（`completion_feedback`） | **t = 10.18 s** | **t = 7.91 s** |
| 第一次 `obstacles_mps == 0` | t = 14.35 s，间隙 **4.957 m**，车速 0.902 m/s | t = 10.85 s，间隙 **4.997 m**，车速 1.063 m/s |
| 最小保险杠间隙 | **4.758 m**（t = 16.4 s 起静止） | **4.764 m**（t = 12.92 s 起静止） |
| 最终静止间隙（最后 0.2 s 均值） | **4.758 m** | **4.764 m** |
| 停车后是否释放 | 否（0 次 > 0） | 否（0 次 > 0） |
| **A1 不接触** | **PASS** | **PASS** |
| **A2 最终间隙 ≥ 2.0 m** | **PASS**（4.758 m） | **PASS**（4.764 m） |
| **A3 静止后不释放** | **PASS** | **PASS** |
| **A4 停车前完成换道（记录项）** | 是（10.18 s < 14.35 s） | 是（7.91 s < 10.85 s） |
| 接近段峰值速度 / 全程峰值 | 3.98 / 4.52 m/s | 5.78 / 6.14 m/s |

曲线：`approach_5mps_gap_speed.png`、`approach_8mps_gap_speed.png`；
原始判定：`approach_5mps_oracle.json`、`approach_8mps_oracle.json`。

也顺带说明：lidar 在首次停车那一刻给出的 corridor 间隙是 4.957 / 4.997 m，
与上面按 4.2 m 盒算出的真值间隙 **4.957 / 4.997 m 完全一致**（差 < 1 mm），
这是对雷达外参与间隙语义的一次独立校验。

### 5.2 曲率限速：模型与实测差异的主因

第三轮 `normal_F_left` 的 `curvature_mps` 在 25 与 1.0 之间以约 1 s 周期跳变。
本轮 5 m/s 运行同样如此：3000 个周期里 `curvature_mps = 1.0` 有 1915 个、
`= 15.0`（radius floor）853 个、`= 25.0` 只有 6 个。后果是：

* 换道执行期间冻结的 S 曲线曲率小，车速能到 3.98 m/s（5 m/s 用例）/ 5.78 m/s
  （8 m/s 用例）；
* 换道完成后、接近前车时，路径来自导航折线，`curvature_mps` 反复落到 1.0，
  实际接近速度只有 **1–2.5 m/s**，远低于 5/8 m/s 的命令上限。

离线模型不含相机车道线，因此**没有**这个曲率限速：它按 5/8 m/s 连续巡航预测。
这解释了模型与实测的差距（见下）。

### 5.3 模型 vs 实测（含跑完后的几何更正）

预注册的模型（§3）按帕车 PROTO 车尾 0.70 m 建模。运行时 actor 是 4.2 m Solid
盒（车尾 2.1 m），所以同一 ego 位姿下真值间隙比模型少 1.4 m。用
`approach_model.py --actor-rear-m 2.1` 重跑（仅更正几何，不改判据）：

| 场景 | 模型（无包络，2.1 m 盒） | 模型（包络 2.5） | 实测 | 实测 − 模型（包络） |
|---|---|---|---|---|
| 5 m/s | 首次 0 @ t=7.66 s / 4.782 m，最终 **2.858 m** | 首次 0 @ t=7.91 s / 4.895 m，最终 **4.189 m** | 首次 0 @ 14.35 s / 4.957 m，最终 **4.758 m** | **+0.57 m** |
| 8 m/s | 首次 0 @ t=6.11 s / 4.644 m，最终 **−0.229 m**（接触） | 首次 0 @ t=6.71 s / 4.924 m，最终 **4.151 m** | 首次 0 @ 10.85 s / 4.997 m，最终 **4.764 m** | **+0.61 m** |

三点结论：

1. **包络触发结论不变**：即使按 2.1 m 盒重算，8 m/s 无包络仍然接触
   （−0.229 m → 相对 0.70 m 盒的预注册值 −0.201 m 更差），而且 5 m/s 无包络的
   最终间隙 2.858 m 也只在 A2 边上；包络把两者都拉到 4.15–4.19 m。
2. **实测比模型停得更早 0.6 m**，方向与"实测接近速度更低"一致（模型假设
   5/8 m/s 连续巡航，实测峰值 3.98/5.78 m/s，接近段只有 1–2.5 m/s）。
3. 首次 `obstacles_mps == 0` 的时间点模型（7.7–7.9 s）比实测（14.35 s）早，
   因为模型从 t=0 就在跑 5 m/s，而实测要先爬坡、换道、再接近。

### 5.4 第 3 阶段结论

两个速度都满足 **A1 / A2 / A3**；A4 照实记录为"停车前已完成换道"。真实前车
（场景内静止的 4.2 m 物理车体）在 Webots 闭环里被从 37 m 外接近、在
**4.758 / 4.764 m** 的保险杠间隙停住，此后 15 s 内不释放、不接触。
---

## 6. 第 4 阶段：最终 head 回归（跑完追加）

### 6.1 `normal_F_left`（4.1）

命令与第三轮相同（45 s 仿真 / 300 s 墙钟），head `f86dda8`：

```
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left \
    --output .../phase4-normal-F-left-run --mode fast --batch --rendering \
    --simulation-time-s 45 --wall-time-s 300
```

runner 原文（adapter 打印的最终 JSON）：

```json
{"output": ".../phase4-normal-F-left-run", "status": "FINAL_PASS",
 "scenario_id": "normal_F_left", "bounded_runner_exit_code": 0,
 "final_analysis_status": "PASS",
 "assertions": [{"assertion": "expected_edge_in_a_star_route",
                 "checker": "preflight_and_actual_route:exact_edge_identity", "status": "PASS"},
                {"assertion": "exact_permission_identity",
                 "checker": "actual_route+map+trace:permission_record_hash_and_scope", "status": "PASS"},
                {"assertion": "lane_change_complete",
                 "checker": "ego_trace:matching_completion_feedback", "status": "PASS"}]}
```

| 判据 | 结果 |
|---|---|
| runner FINAL_PASS + 退出码 0 | **PASS** |
| analyzer `status/safety_status/invariant_violation_count` | **PASS / PASS / 0**（4500 样本） |
| verifier `lane_change_complete` | **PASS**（完成于 t = 33.68 s） |
| 完成前后 ±1 s：急停 / HOLD | **0 / 0**（201 个周期）；全程 HOLD **0** |
| `obstacles_mps == 0` 周期 | **0** |
| `range_fusion` 周期 | 4300（无扫描的 200 个周期为初始化） |
| `dropped_detections` | **335**（第三轮 410，减少 75） |
| `range_fusion.skipped_reason` | **0** 个周期（没有过期扫描） |
| `final_gate_result == "completed"` 行 | **1**（t = 33.67，reason `change_completed_progress_feedback_pending`）→ 第 1 阶段的修复在真实运行里生效 |
| 仿真速度 | Webots 子进程 **202.0 s / 45 s = 0.2228×**（第三轮 0.2296×，差 −2.9%，在噪声内） |

**与第三轮的行为差异（如实记录）**：新规则少丢了 75 个相机检测。它们在 45 个
周期里成为"最近的重叠检测"，把 `obstacles_mps` 从 25 压到 **9.61**（间隙约
6.9 m 的慢速带）。这 45 个周期的实际车速只有 1–3.6 m/s，目标速度仍高于车速，
所以**没有产生任何减速、没有 0 速度周期、没有 HOLD**；换道完成时间 33.68 s 与
第三轮 33.67 s 一致。也就是说，保留下来的检测由"计划路径重叠"这一层继续判为
非威胁，而不是靠丢弃。

### 6.2 `no_permission_runtime_deny`（4.2）

命令（仿真时长与第三轮相同，adapter 默认）：

```
& $py examples/webots_demo/tools/issue21_runtime_adapter.py \
    --case no_permission_runtime_deny --output .../phase4-issue21-deny
```

runner 原文（adapter 打印的最终 JSON）：

```json
{"output": ".../phase4-issue21-deny", "status": "RUNNER_FAILED",
 "scenario_id": "no_permission_runtime_deny", "bounded_runner_exit_code": 2,
 "final_analysis_status": "PASS",
 "assertions": [{"assertion": "gate_denies_missing_map_authorization", "status": "PASS"},
                {"assertion": "wait_before_boundary", "status": "PASS"},
                {"assertion": "no_takeover_during_fault", "status": "PASS"}]}
```

| 判据 | 结果 |
|---|---|
| analyzer `status/safety_status/invariant_violation_count` | **PASS / PASS / 0**（4433 样本） |
| `wait_before_boundary` | **PASS**（denied 样本 **2037**，第三轮 2038——完成握手行已不再计入） |
| `minimum_waiting_body_clearance_to_permission_boundary_m` | **0.88499 m**（第三轮 0.88499，旧证据 0.88503） |
| 全程 `minimum_body_clearance_to_permission_boundary_m` | −2.8398 m（**只来自完成之后越界的那一行**，不再触发断言） |
| `final_gate_result == "completed"` 行 | **1**（t = 33.67） |
| runner 退出码 | **2**（`status = RUNNER_FAILED`） |

**runner 退出码仍为 2 的原因（原样列出，未改断言）**：#21 的三条断言全部 PASS，
但 #22 的 `verify_issue22_scenario.py` 仍然返回 2。失败的检查是
`independent_traffic_geometry_oracle`：`sample_count = 0`，并有 **100** 条
`{"trace_index": 4333..., "reason": "trace row has no valid packet identity"}`。
也就是说，最后 100 个 trace 行（约 t = 44.3 s）对不上 truth 包（包流在
44.32 s 结束，controller 又跑了约 1 s）。这与 #21 的判定无关，也与本轮改动无关
（第三轮同一 case 的 verifier 也是 FAIL，只是当时被 `wait_before_boundary` 的
FAIL 掩盖）。完成 oracle 本身 PASS：`identity_completion_feedback_rows = 2`、
`identity_completion_feedback_time_s = 33.67`、1067 个稳定样本、最大横向误差
0.0496 m。

### 6.3 N2（`front_gap_below_15_F_left`）

本轮**没有改动 gate 或桥接代码**（改动只在 `group2_demo._lane_change_trace_record`
的标签函数、`range_obstacles` 的融合、`basic_planner` 的扫描时效与包络），
因此按 4.3 的要求**不重跑**，引用第三轮结果：
runner 退出码 0、verifier PASS、`front_gap_below_minimum` 77 行、0 accepted、
0 EXECUTING（`../issue29-round3-20261023-c1/ROUND3_ANALYSIS.md` §4.3）。

### 6.4 清理

* 所有运行前后 `Get-Process -Name webots*` 为空；每次运行的 `process.json`
  记录 `preexisting_webots_processes: []` 与 workstation lock `release: "released"`。
  第一次 5 m/s 运行在工具侧 120 s 截止时被中断，留下半个目录；该目录被删除后
  **重跑**，证据全部来自重跑。4.1 在仿真结束后有一段较长的收尾（analyzer/verifier），
  一度被误判为卡死，实际自行以退出码 0 结束，证据完整。
* 三个 `controllers/*/runtime.ini` 仍是 `git status` 的未跟踪文件，未提交。
* console log：第一次 5 m/s 运行用 `Tee-Object`，两次后台运行（5 m/s 重跑、
  8 m/s、4.1、4.2）用 `*>`（PowerShell 7 下是 UTF-8 无 BOM）。§6.5 对目录里
所有文本文件做了 BOM/UTF-16 检查。

---

## 7. 更正（第五轮审阅，2026-10-23）

本节按文件头的约定**只追加**，不改 §1–§6 的任何一行。§7.1 更正 §6.1 里
「与第三轮的行为差异」一段的归因；§7.2 说明这个机制的含义（只说明，不改行为）；
§7.3 更正 §5 高速接近结论的证据强度。

### 7.1 更正 §6.1「与第三轮的行为差异」的归因

原文（§6.1 末段）把 45 个限速周期写成"间隙约 6.9 m 的慢速带"，**这个归因不对**。
复算脚本：`docs/issue29-evidence/issue29-postmerge-20261023-e1/recheck_round4_limited_cycles.py`，
输出 `recheck_round4_limited_cycles.json`；输入是第四轮与第三轮
`phase4-normal-F-left-run` 的 `ego_trace.jsonl`（在本机，未提交）。

逐周期复算的结果：

* 45 个周期，t = 13.05–24.94 s，`geometry_source` **全部是 `camera`**：这些是相机
  看到的**远处车辆**，不是近处障碍。
* 前向距离 **27.157–41.407 m**，保险杠间隙 **23.479–37.729 m**。
* **全部位于本周期规划路径终点之外**：其中 40 个周期路径长 16.70–19.32 m；
  另外 5 个周期（t = 24.90–24.94）路径只有 1.75–1.82 m，同样被超出。
  `_obstacle_overlaps_path` 对超出路径终点的目标按 **fail-closed** 处理，一律判为重叠，
  所以这些检测才会成为"最近的重叠检测"。
* 记录的 `obstacles_mps` 与包络 √(2 · 2.5 · (间隙 − 5)) **逐周期完全相等**
  （最大差 0.0，判据 < 1e-6），取值范围 **9.612–12.792 m/s**。即这些值全部是
  **包络算出来的**，不是慢速带：√(2·2.5·(23.479−5)) = 9.61、
  √(2·2.5·(37.729−5)) = 12.79。
* 45 个周期第三轮同一时刻的 `obstacles_mps` **都是 25.0**：其中 40 个周期的最近重叠
  检测与第四轮**完全相同**（例如 t = 13.05 s 的 39.558 m、横向 [4.91, 7.02]，
  第三轮当时间隙同样超过 slow 距离，限速仍是 25）；其余 5 个周期
  （t = 24.90–24.94）第三轮同一时刻**没有最近重叠检测**（当时
  `dropped_detections = 1`，检测被丢掉）。
* **0 个周期**的 `obstacles_mps` 低于当时的目标速度（0/45），所以不影响行为。
* `dropped_detections` 总数 410（第三轮）→ **335**（第四轮）仍然正确：
  两个 trace 逐行求和，脚本已核对。

**与审阅预期的差异（以复算为准）**：方向一致，但预期的"前向 27.2–39.6 m、
间隙 23.5–35.9 m"只覆盖了一部分周期——实测最大前向 **41.407 m**、最大间隙
**37.729 m**；39.558 m 是 t = 13.05–13.09 那个检测，不是最大值。预期的
"路径长 16.7–19.3 m"只对 40 个周期成立，最后 5 个周期是 1.75–1.82 m。

### 7.2 这个机制的含义

启用包络后，任何**按 fail-closed 判为重叠**的相机检测，只要间隙小于
`5 + v²/(2a)` 就会成为限速来源，与它是否真的挡在路上无关。在导航上限
8 m/s 下这个间隙是 **5 + 8²/(2·2.5) = 17.8 m**：也就是说，超出路径终点的远处
相机检测从 17.8 m 起就会把目标限速压到 8 m/s 以下。

本轮 45 个周期的间隙是 23.5–37.7 m，都远大于 17.8 m，包络给出的限速（9.6–12.8 m/s）
也都高于当时的目标速度（最高 5 m/s），所以这批周期里它只是"限速变低"，并没有
真正咬合；0 个 `obstacles_mps == 0` 周期、0 个 HOLD、换道 33.68 s 完成。

方向是**保守**的：远处车辆只会让目标限速变低，不会让车更近。本轮只把机制与数字
写对，**不改行为**。

### 7.3 §5 的高速接近结论目前只有离线证据

两个接近场景里，相机的曲率限速（`curvature_mps` 在 1.0 与 25 之间跳变，见 §5.2）
把车速反复压到 1 m/s。按 `approach_5mps_oracle.json` / `approach_8mps_oracle.json`
的 `samples` 复算：

* 8 m/s 档：接近段峰值 **5.75–5.78 m/s**，只出现在间隙约 **12 m** 时（间隙 12.0 m
  附近均值 5.752 m/s）；间隙 10 m 附近 3.62 m/s，8 m 附近 2.74 m/s，
  6 m 附近 **1.79 m/s**，停车前 **1.0–1.1 m/s**。
* 5 m/s 档：接近段峰值 3.98 m/s（全程峰值 4.52 m/s 出现在间隙 25.6 m 的换道段）；
  间隙 < 8 m 后最高 **1.84 m/s**，6 m 附近 1.78 m/s。

因此"8 m/s 接近也能停住"的依据是**离线模型**（包络下最终间隙 4.15 m）加
**运动学余量**（包络假设 2.5 m/s²，实测满刹约 4.3 m/s²），Webots 里**没有**
直接验证过 8 m/s 的接近。建议（已记入 #31）：以后做一个曲率限速不会把车速压低的
直道接近场景，再验证一次高速接近。



