# Issue #21 串行轮 20261022-r3a 报告

- 分支 `fix/post-merge-pr18-followup`，HEAD `e9bb67de029115ac0ad4755f27488c166f9ed9ed`（工作区 151 个未提交/未跟踪条目，HEAD 不代表实现）。
- 本轮只推进 Issue #21：先补诊断字段，再跑一次诊断运行定性视觉冲突，随后按诊断结果改判定契约、实现执行期失证处理规则，最后跑 `normal_F_left` 单例。未跑 #22 矩阵，未跑负例，未提交，Issue 保持开放。
- 交付目录：`docs/issue21-evidence/serial-round-20261022-r3a/`。

## 1. 结论

| 项 | 结论 |
|---|---|
| 视觉冲突根因 | **B：ego-corridor 头在跨越虚线时把两条车道并成一条走廊，中心压在虚线上**（冲突周期的 99.6% 中心距虚线 ≤0.7 m，中位 0.245 m）。A/C/D 无独立证据。详见 [diagnosis_r3.md](diagnosis_r3.md)。 |
| 次要根因 | **判定契约的比较方法有缺陷**：12–13° 偏航下用"最近节点"比较，站点不同步、节点跳变，同一走廊时对时错（29.15 s 目标差 1.21 m vs 29.19 s 0.83 m）。 |
| 修复 | **改判定契约，不动感知**：执行相改用"视觉中心必须落在源↔目标车道带内（插值到同一前向站）+ 走廊宽度 ≤8 m + 左右边界不得颠倒"。IDLE 判定完全不变。见 §3。 |
| 离线重放 | 旧契约 1075/1413 = **76.1%** 冲突 → 新契约 **0/1413 = 0%**；重放同时复现旧判定 1408/1413（5 个例外全部是置信度 0.467 < 0.5 的帧）。 |
| 失证处理规则 | 已实现（§4）：`EXECUTING_ACTIVE`/`HOLD`/`WAIT_IN_PLACE`/`RETURNING`，3 个新鲜同身份样本恢复、`T_hold_max = 3.0 s`、按几何判据退回源车道或按真值继续，超时分支有单元测试。契约写入 [docs/lane_change_data_contract.md](../../lane_change_data_contract.md)。 |
| 测试 | **911 passed**（基线 890 + 本轮 21 条）。改动文件 Ruff 0 告警（`lane_change_observation.py` 5 条、`test_lane_change_observation.py` 10 条为既存）。 |
| 单例运行 | **不通过**：视觉冲突 0、HOLD 0、车辆已越过虚线并停在目标车道中心 0.372 m 处，但**在冻结路径 19.8 m / 25 m 处被障碍物规则停住**（YOLO `vehicle` 6.0 m、置信度 0.38–0.66），完成反馈未触发。失败点已换到"感知障碍物与真值不一致"，不在换道契约内。见 §7.4。 |
| 断言 | `expected_edge_in_a_star_route` **PASS**、`exact_permission_identity` **PASS**、`lane_change_complete` **INSUFFICIENT_EVIDENCE**；overall `RUNNER_FAILED`。 |

## 2. 根因证据（诊断运行 `diag-run/`）

诊断运行：40 s sim / **169.9 s** wall（**0.235x**，含 4000 帧录像）；`ego_trace.jsonl` 4000 行；`frames/` 4000 张（320×180）。`EXECUTING` 1413 周期（25.88–40.00 s），冲突 **1075 = 76.1%**（R2 的 90% 是 60 s 运行里 3075/3413；本轮只跑 40 s，冲突从 29.10 s 起持续到结束，占比按执行周期计）。

| 类 | 判据 | 满足周期 | 占冲突 |
|---|---|---:|---:|
| A 认错边线 | 某侧边界与虚线差 ≤0.5 m 且中心距两车道中心均 >1.0 m | 0 | 0% |
| **B 两条车道合并** | **中心距虚线 ≤0.7 m** | **1071** | **99.6%** |
| B（宽度判据同时满足） | 宽度 ≥5.5 m 且中心 ≤0.7 m | 25 | 2.3% |
| C 拟合偏差 | 宽度 3.5±0.7 m 但整体偏移/旋转 | 0（独立证据） | 0% |
| D 其他（选错连通域等） | — | 0 | 0% |

- 走廊中心相对虚线：中位 **0.245 m**，99.6% ≤0.7 m；宽度 5 m 处中位 3.92 m、15 m 处 5.01 m（2%/98% 分位裁剪把 7 m 的合并区域裁到 3.9–5.0 m，因此宽度判据本身未达 5.5 m，如实记录）。
- 走廊中心**不跟随** ego 横移（`corr(中心, ego 偏移) = −0.05`），**不随偏航变化**（`corr(中心, |ψ|) = −0.05`），而是钉在虚线上 —— 这是 B 而不是 C 的判据性证据。
- "来回跳"不是连通域选择抖动：1413 个执行周期里 1208 个只有 1 个连通域（无第二名），有竞争解的周期得分差 1323–18044；抖动发生在**概率图**本身（相邻相机帧在"合并走廊"与"分车道走廊"之间切换）。284 个执行相机帧中 7 次判定翻转，同一帧内判定一致（唯一例外是置信度 0.467 的帧 585）。
- 静止锁死与行驶中**同类（B）**：t ≥ 34 s 的 601 个周期全部冲突，几何形态相同（1 个连通域、宽 4.0–5.2 m、中心在虚线附近），车不动画面不变，所以冲突不会自行消失。

反证（若根因是 C/投影错误会看到什么）：中心线应随偏航单调偏移、宽度应保持单车道；实测两者都不成立。若根因是 D：应有得分接近的两个候选，实测二是分离的。

## 3. 修复：执行相视觉一致性契约（`lane_change_observation.py`）

### 3.1 新契约

执行相（`active_change=True`）改用 `_execution_visual_band_conflict`：在车辆坐标系把视觉中心线、左/右边界、地图源/目标中心线**线性插值到同一前向站 5/10/15 m** 后比较（偏航项两端相同而抵消）：

1. 视觉中心必须落在 `[min(源,目标) − 1.0, max(源,目标) + 1.0]`（源↔目标车道带）内；
2. 视觉走廊宽度 ≤8.0 m（两条车道 7.0 m + 1.0 m 余量；更宽说明并入了第三条车道）；
3. 左边界不得在右边界右侧（横向符号取反的直接判据）；
4. 视觉折线必须按前向单调交付（点序反转 = 契约违规，拒绝）；
5. 3 个站中至少 2 个可用，否则 fail-closed。

**IDLE 判定完全不变**：仍是"视觉中心距源车道中心 ≤1.0 m"（`_sample_visual_conflict` 原样保留）。`VISUAL_CONFLICT_LIMIT_M = 1.0` 未改，只是换了比较对象（从"某条车道中心"换成"两条车道之间的带"）。

### 3.2 为什么改判定而不是改感知

- 检测器输出对"ego 走廊"是自洽的：中心在虚线上、宽度随距离从 3.9 m 增到 5.0 m、与 ego 横移/偏航都无关。要求它在跨越时输出"单车道中心线"没有标注依据，也无法保证直行段不退化。
- 真正错的是**问题本身**：跨越虚线的车辆不在任何一条车道中心，"必须贴合某条车道中心 ±1.0 m"在几何上不可满足。这与 R2 修复的 12° 航向（参考量选错）是同一类错误。
- 新契约仍是**实质约束**：旧契约从不看宽度和边界顺序，新契约增加了"不得并入第三条车道""边界不得颠倒""点序不得反转"三条新判据，并把这些反例都写成了测试。

### 3.3 反例与回归测试（`examples/webots_demo/tests/test_lane_change_observation.py`）

| 测试 | 内容 | 结果 |
|---|---|---|
| `test_execution_accepts_the_real_straddling_cycles_from_the_diagnostic_run` | 用本轮诊断运行 29.10 / 29.15 / 29.40 三个**真实周期**（真实位姿、航向、视觉三折线、真实边身份）重放，新契约必须接受 | PASS |
| `test_execution_rejects_a_third_lane_lock` | 同一真实周期整体外移 3.5 m（第三条车道） | PASS（拒绝） |
| `test_execution_rejects_behind_camera_heading` | 航向 + π | PASS（拒绝） |
| `test_execution_rejects_reversed_visual_point_order` | 视觉点序反转 | PASS（拒绝，`visual_polyline_reversed`） |
| `test_execution_rejects_a_mirrored_lateral_convention` | 横向符号取反 | PASS（拒绝，`corridor_boundaries_inverted`） |
| `test_execution_rejects_a_three_lane_corridor` | 宽 12 m 的三车道走廊 | PASS（拒绝，`corridor_wider_than_lane_band`） |
| `test_pre_execution_still_requires_the_source_lane_only` | IDLE 时视觉锁定目标车道 | PASS（仍拒绝） |
| `test_active_change_vision_accepts_either_lane_and_a_merged_band_only` | 执行相：源/目标/合并三种走廊接受，第三条车道拒绝（替换 R2 遗留的"合并即拒绝"断言） | PASS |

### 3.4 离线重放（§3.5）

重放器：`.issue21-diag-r3/validate_band2.py`（未跟踪），输入 `diag-run/webots/ego_trace.jsonl` 与 `group2_city_demo_waypoints.json`，逐周期重建 ego 坐标系下的地图/视觉折线，按当时数据重放两套判定。

| 契约 | 冲突周期 | 占比 |
|---|---:|---:|
| 旧（最近节点，源或目标 ±1.0 m） | 1075 | **76.1%** |
| 新（插值同站 + 车道带 + 宽度/边界/点序判据） | **0** | **0%** |

重放可信度：同一脚本重建旧判定得到 1080 个冲突（与 trace 的 1075 差 5 个，全部是帧 585：`visual_lane_confidence = 0.467 < 0.5`，旧判定在置信度门槛处直接放行，重放未复现该门槛）。

## 4. 失证处理规则（§4）

契约追加在 [docs/lane_change_data_contract.md](../../lane_change_data_contract.md#lane-change-evidence-loss-during-execution-exit-policy)，实现主要在 `src/group2_autonomy/planning/basic_planner.py`：

- `EXECUTING` 内分 `ACTIVE` / `HOLD` / `WAIT_IN_PLACE`，新增顶层 `RETURNING`（退回源车道）。冻结世界路径在 HOLD 期间逐值不变，速度 0 + 全制动。
- 恢复：3 个**连续新鲜同身份**样本（同一 `route_epoch`/`edge_key`/`boundary_permission_key`/起终点，且每个来自新相机帧）才回 ACTIVE；身份不同永不恢复。
- `T_hold_max = 3.0 s`；超时按几何判据分支：`|横向进度| + 0.865 < 1.75 + 0.30`（车身未越虚线）且源车道真值安全 → 冻结反向 quintic 退回舍车道（≤2.0 m/s，不发完成反馈）；已越虚线且失效原因**仅**视觉、目标真值安全 → 沿原冻结路径以 ≤2.0 m/s 完成（`complete_under_truth_after_visual_timeout`，每周期复核，真值不安全立即转 `wait_in_place`）；否则原地等待并持续制动。
- `T_return_max = 10 s` 兜底退回超时。分析器已能识别 HOLD/恢复/退回/超时等待（`lane_change_phase`、`lane_change_exit_decision`、`lane_change_hold_elapsed_s`、`lane_change_aborted_identity`），并据此判定 `execution_loss_recovery` 的三条断言。
- 单元测试 7 条：`tests/unit/test_lane_change_evidence_loss.py`（0.6 s 丢观测→HOLD→同身份恢复且路径逐值相等、异身份不恢复、未越线退回且无完成反馈、已越线按真值完成且证据消失即撤回、两侧不安全原地等待、HOLD 期间不重规划、覆盖失效任何分支都不行驶）。

## 5. 变更清单（按来源分类）

| 来源 | 文件 | 本轮动作 |
|---|---|---|
| 本轮 | `src/group2_autonomy/perception/multitask_road.py` | `last_diagnostics`（连通域数、第一名/第二名得分、质心、每行像素宽度）；`LaneResult` 逐值不变（新测试用 HEAD 实现的金标准断言） |
| 本轮 | `examples/webots_demo/controllers/group2_demo/lane_change_observation.py` | 视觉诊断字段；执行相 band 契约；源车道真值间隙；`TargetLaneObservation` 新字段；真值块后置视觉拒绝 |
| 本轮 | `src/group2_autonomy/planning/lane_change.py` | `return_is_safe`、模块级 `_clearance_reason`、observation 新字段 |
| 本轮 | `src/group2_autonomy/planning/basic_planner.py` | HOLD/恢复/退回/等待状态机、速度来源诊断、`last_obstacle_nearest` |
| 本轮 | `examples/webots_demo/controllers/group2_demo/navigation_planner_bridge.py` | `RETURNING` 作为受管机动，退回完成不发完成反馈 |
| 本轮 | `examples/webots_demo/controllers/group2_demo/group2_demo.py` | trace 新增视觉/连域/地图对照/生命周期/速度来源字段 |
| 本轮 | `examples/webots_demo/tools/analyze_lane_change_trace.py` | 接受 `RETURNING`/新字段；每身份 hold/exit/退回统计；恢复断言加入生命周期校验 |
| 本轮 | `tests/unit/test_multitask_road.py`、`tests/unit/test_lane_change_evidence_loss.py`、`examples/webots_demo/tests/test_lane_change_observation.py`、`examples/webots_demo/tests/test_lane_change_demo_integration.py` | 21 条新测试 + 2 条既有断言更新（合并走廊合法化、恢复需 3 个样本） |
| R2 轮（保留，未改） | `navigation_planner_bridge.py` 时间基准、`test_navigation_planner_bridge.py`、`test_lane_change_observation.py` 12° 回归 | 只读 |
| 性能轮（保留，未改行为） | `perf.py`、`perception/gating.py`、`pipeline.py`、`runtime.py`、`unified_signs.py`、`core/types.py`、`adapters/webots/adapter.py`、`demo_pipeline.py`、`lane_change_truth.py` + 测试 | 只读 |
| 更早 #21（保留） | `navigation_advisor.py`、`navigation_guidance.py`、`navigation_route_planner.py`、`perception_bridge.py`、`control/basic_controller.py`、world/waypoints/policy | 只读 |

本轮**没有**改：`VISUAL_CONFLICT_LIMIT_M`（仍 1.0）、12° 航向阈值、感知周期契约、真值 TTL、world/policy/graph、任何 `runtime.ini`。

## 6. 测试与静态检查（本轮实测）

```
$env:PYTHONPATH='D:\Projects\26-S2-Assignment2-Group2\src;...\.pytest-scratch-workstation-lock\plugin'
python -m pytest tests examples/webots_demo/tests -q -p no:cacheprovider -p no:tmpdir -p acl_tmp_path
    911 passed in 37.95s        # 基线 890 + 本轮 21
```

Ruff（`--no-cache`）：本轮改动/新增文件 0 告警。`lane_change_observation.py` 5 条（190 C408、215 C401、396/1301/1306 RUF007，均为未触碰的既有代码；本轮把原 1144 行的 2 条 RUF059 通过重构消掉）、`test_lane_change_observation.py` 10 条既存告警（均在本轮插入点之前）。

## 7. 单例运行

### 7.1 check-only

`serial-round-20261022-r3a/check-only/`：`CHECKED / PREFLIGHT_ONLY`，`bounded_runner_exit_code = 0`，三条断言 `PENDING_RUNTIME`（未启动 Webots，符合预期）。

### 7.2 三次真实运行

| 目录 | 预算 | sim/wall | 实测 | 执行周期 | 视觉冲突 | HOLD | 结果 |
|---|---|---|---:|---:|---:|---:|---|
| `run-normal-F-left-r3` | 45 s / 330 s | 0.193x | 233.3 s | 1913 | **0** | 0 | `lane_change_complete` 未触发 |
| `run-normal-F-left-r3b` | 45 s / 330 s | 0.196x | 230.1 s | 1913 | **0** | 0 | 同上（加"速度来源"诊断） |
| `run-normal-F-left-r3c` | 36 s / 280 s | 0.225x | 160.2 s | 1013 | **0** | 0 | 同上（加"最近障碍物"诊断） |

三次运行都：授权 25.88 s（与 R2 同点）、`observation_from_future` 0、`perception_age_s` ≤0.040、`observation_age_s` ≤0.010、`packet_age_s` ≤0.010；`normal_F_left` 的视觉冲突从 R2 的 3075/3413 降到 **0**。

### 7.3 车辆实际动作（r3c）

- 授权 25.88 s，`planner_accepted_exact_edge`，边身份 `1:13:G_V_B_2_3:F0:00015->G_V_B_2_3:F1:00017:change_left`。
- 相对目标车道中心的横向距离 **3.500 → 0.372 m**，即相对源车道中心 **3.128 m**（> 1.75 m 虚线）→ **实际越过分隔线**并停在目标车道中心 0.372 m 处。
- 目标车道横向误差 ≤0.75 m 持续 **4.75 s**（31.25–36.00 s，最大 0.748 m）。
- 但 `progress`（沿冻结路径起点的里程）只到 **19.82 m / 25 m**，而完成判据要求 ≥23.5 m → 无完成反馈，`lane_change_complete` = INSUFFICIENT_EVIDENCE。

### 7.4 失败点定位：障碍物规则把车停在 19.8 m

r3b 起把"速度来源"写入 trace，r3c 加入"最近重叠障碍物"明细。结论（**已证明**）：

```
32.99 s 起静止，target_speed = 0，emergency_stop = false
speed_limit_sources: cruise 25.0, curvature 15.0, traffic 25.0, obstacles 0.0
obstacle_nearest: {class: vehicle, distance_m: 5.58–6.03,
                  lateral_bounds_m: [0.52, 3.02], confidence: 0.38–0.66}
```

- `_speed_from_obstacles` 在 `stop_distance_m = 5.0 m`（含滞回 1.0 m）内被这一个检测触发 0 速度；`_obstacle_overlaps_path` 判定其横向范围 [0.52, 3.02] m 与冻结路径（±1.21 m 带）重叠。
- **同一周期真值说目标车道是空的**：`front_gap_m = null`、`front_clear = true`、`front_coverage_valid = true`；真值对目标车道整条折线投影，若真有一辆登记车辆在该车道 2.5 m 内，`front_gap_m` 不会是 null。
- 因此这是**感知/障碍物规则与真值不一致**（假阳性 `vehicle`，或未登记/投影错误的物体），位于 `_speed_from_obstacles` + `_obstacle_overlaps_path` 路径上，**不属于 Issue #21 的换道契约**。修复它需要动 hazard/障碍物判定（#22 范围），本轮不动。
- 与视觉契约的关系：R2 时代车根本到不了这个位置（停在 11.85 m），本轮修好视觉后车开到 19.8 m 才首次暴露该问题；它不是本轮改动的回归。

剩余假设（下一轮用一帧录像即可判定）：

1. **假阳性**：YOLO 在该视角把路边设施/阴影判成 `vehicle`（置信度 0.38–0.66，接近阈值）。判别：回放 31–33 s 相机帧，看框落在哪个物体上。
2. **真值漏检**：目标车道上真有一辆未登记车辆（`actor_defs` 不含它）——但那样 `coverage_valid` 应为 false（未登记车辆会触发 `unregistered_actor_ids`），实测 true，故此假设可能性低。
3. **地平面投影误差**：远处物体（如路口信号灯）的框底投影到 6 m，横向范围被放大到 2.5 m。判别：看 `lateral_bounds_m` 与框底像素。

## 8. 单例断言

见 [single_run_assertions.md](single_run_assertions.md)：9 条中 4 条 PASS（路线精确边、许可身份、授权前无偷渡、planner 接管）、2 条 PASS（越线、横向稳定）、1 条 FAIL/INSUFFICIENT（完成反馈）、overall `RUNNER_FAILED`。

## 9. Provenance

- `provenance.json`：HEAD/分支、解释器（elec5308 / 3.12.14 / torch 2.14.0+cu126 / CUDA 12.6）、12 个源码 SHA-256、world/policy/graph SHA-256、每次运行的 argv/cwd/wall/exit/lock 记录、三次 `runtime.ini` 恢复状态、锁已释放。
- OSM 场景指纹三次运行一致：world `a9de04d7…`、policy `753648b7…`、graph `e0165de2…`（与 R2 相同）。
- 说明：`provenance.json` 的源码哈希取的是**最终树**。三次运行之间只增加了只读诊断（r3→r3b：`last_speed_limit_sources`；r3b→r3c：`last_obstacle_nearest`、授权周期 `phase` 置 ACTIVE；r3c 之后：trace 增加 `visual_band_*` 四个字段）。这些改动不改变任何判定；r3 与 r3b 的 trace 因此没有 `speed_limit_sources`，r3c 没有 `visual_band_*`。

## 10. 边界与未做项

- 未提交任何改动；Issue #21 保持开放（关闭门槛要求单例 + 负例矩阵，当前两者都未满足）。
- 未跑 #22 矩阵、未跑任何负例场景、未跑 17 例清单。
- `execution_loss_recovery` 的 HOLD/恢复路径只有单元测试覆盖，**没有真实仿真证据**（下一轮第一例）。
- 单例未通过，失败点在障碍物规则（感知侧），按 §5.4 停在明确失败点，交付证据与剩余假设。

## 11. 负例矩阵排期（只排期，不运行）

每例独占一次运行（合成测试不计为真实仿真证据）。sim 时间按本轮实测 0.19–0.23x、启动约 30 s 估算，`wall ≈ 40 + sim/0.21`。

| 顺序 | 场景 | 依赖 | 断言来源 | 预计 sim / wall |
|---:|---|---|---|---|
| 1 | `execution_loss_recovery` | §4 实现（已就绪）；B/right 方向 | `frozen_world_path_retained` / `emergency_brake_output` / `fresh_same_edge_evidence_resumes` | 40 s / 230 s |
| 2 | `missing_evidence_hold` | 1 通过（共享 HOLD 状态机） | 同上（缺失分支） | 40 s / 230 s |
| 3 | `stale_evidence_hold` | 1；`LANE_CHANGE_TEST_MODE=1` 故障注入 | `frozen_world_path_retained` / `emergency_brake_output` | 40 s / 230 s |
| 4 | `wrong_identity_hold` | 1（异身份不恢复） | `no_takeover_during_fault` | 40 s / 230 s |
| 5 | `wrong_then_correct_recovery` | 1、4 | `correct_fresh_evidence_reauthorizes_same_route_edge` | 45 s / 250 s |
| 6 | `no_permission_route` | 无（静态） | `no_change_path_is_not_misreported_as_change_success` | 30 s / 180 s |
| 7 | `no_permission_runtime_deny` | 6 | `gate_denies_missing_map_authorization` | 30 s / 180 s |
| 8 | `normal_F_right` | 本轮单例先通过 | `lane_change_complete` | 45 s / 250 s |
| 9 | `normal_B_left` | 8 | `lane_change_complete` | 45 s / 250 s |
| 10 | `normal_B_right` | 8、9 | `lane_change_complete` | 45 s / 250 s |
| 11 | `interval_edge_F_left` | 8 | `candidate_inside_start_interval` / `full_crossing_inside_marked_range` | 45 s / 250 s |
| 12 | `interval_edge_B_right` | 11 | 同上 | 45 s / 250 s |
| 13 | `turn_then_change_F_left` | 8 | `turn_and_change_order_preserved` / `turn_precedes_change_edge` | 50 s / 280 s |
| 14 | `cancel_then_replan` | 8；Supervisor 动作 | `old_authorization_stays_revoked` / `old_feedback_not_consumed_by_new_epoch` | 50 s / 280 s |
| 15 | `continuous_two_changes_F` | 8；**分析器对两条 edge 的运行时关联仍是 UNSUPPORTED，需先补** | `first_25m_completion_feedback` / `second_edge_not_skipped_or_crossed_while_waiting` | 55 s / 300 s |
| 16 | `max_approach_speed_8mps` | 8 | `measured_stop_distance_recorded` / `stop_inside_waiting_clearance` | 40 s / 230 s |

前置阻塞项：第 1 例之前必须先解决 §7.4 的障碍物假阳性（否则 `normal_F_left` 本身仍无法完成，`execution_loss_recovery`（B/right，station 45）同样会在目标车道里被同一个检测拦住）。
