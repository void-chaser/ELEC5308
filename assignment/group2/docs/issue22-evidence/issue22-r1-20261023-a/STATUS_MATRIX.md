# Issue #22 条款复核矩阵（round 1）

- 复核对像：Issue #22 "[P0][S1 Critical] Validate target-lane front and rear clearance in the Webots city scene"
- 基线：`upstream/main = e3225bc`（PR #30 squash 为 2997a18；`git diff --name-only 2997a18 e3225bc` 只含 `docs/ai-journal/*` 三个文件，故 2997a18 上所有代码级结论适用于 e3225bc）
- 工作分支：`fix/issue22-clearance-validation`（阶段 A 起点 `e3225bc`；阶段 B 提交 `85195f9`、`43293ac`，docs 提交见 `git log`）
- 本轮基线测试：`python .pytest-workaround/run_pytest.py -q -p no:cacheprovider` → **1069 passed**，`pytest_session_exitstatus=0`（`baseline_pytest.log`、`pytest_exit.txt`）
- 证据目录：`docs/issue22-evidence/issue22-r1-20261023-a/`；阶段 B 的脚本与 JSON 在 `docs/issue22-evidence/issue22-r1-20261023-b/`
- **节点 1 评审修订（R1–R7）**：W3 已按 R2/R5 修场景；W5 与 A3 改写为“机制已满足；城市场景故障路径证据待 Tier A”；D5 的 #31 (C) 归因更正为墙钟预算；`baseline_pytest.log` 转为 UTF-8 无 BOM。修订位置标 **[R#]**。
- 结论标记：**已满足** / **实现已有但缺真实运行证据** / **仍有缺陷** / **超出范围**

> 说明：Issue #22 正文写于 2026-10-21，当时 truth 通道未合并。本次复核以正文的 5 条 Work + 3 条 Acceptance 为准，逐条对照**当前代码**与**本轮可核实的证据**。历史报告（docs/issue22-evidence/*.md、round2–5 handoff）只作线索，未作为结论依据。

---

## 1. Work 项

### W1 Supervisor / Emitter / Receiver / actor registry / source timestamp / queue 处理 / 故障行为（运行中的城市场景）

**状态：已满足（Tier A #7/#8/#9 PASS + Tier B #5/#6/#7/#8 全部 PASS：7/7 故障路径）**

| 子项 | 位置 | 结论 |
|---|---|---|
| Supervisor 真值快照 | `examples/webots_demo/controllers/lane_change_truth/lane_change_truth.py:315-379`（`make_snapshot`） | 有实现：schema_version=2、`source=webots_supervisor_world_truth`、`timestamp_s=supervisor.getTime()` |
| actor registry 全量盘点 | 同文件 `190-256` `discover_scene_vehicle_ids`；`259-312` `SceneInventoryCache`；`361-363` unused/missing 计算 | 有实现：missing / unregistered / inventory_error 三者任一非空 → `coverage_valid=False` |
| Emitter 发送与 packet 日志 | `lane_change_truth.py:474-493`；channel 42 在 `lane_change_scenario_runtime.py:121,533-549` | 有实现 |
| Receiver 队列处理 | `lane_change_observation.py:265-353`（`getQueueLength` 循环 274-350） | 有实现：逐包解析、只保留最新合法包 |
| source timestamp / 时效 | `lane_change_observation.py:36` `MAX_TRUTH_AGE_S = 0.15`；`161-166`；`1382-1385` | 有实现：`age<-0.02 或 age>0.15` 一律 `truth_snapshot_stale_or_future` |
| sequence / session / 冲突 | `lane_change_observation.py:291-348` | 有实现：duplicate / conflict / out_of_order / timestamp_not_advanced / session 重握手 |
| 故障注入 | `lane_change_scenario_runtime.py:492-531`（fault 状态机）、`533-564`（publisher 层 4 种） | 有实现：pause_publisher / change_emitter_channel / remove_registered_actor / insert_unregistered_vehicle / out_of_order_sequence / conflicting_duplicate_sequence |

**本轮真实运行证据（健康路径）**
- `docs/issue29-evidence/issue29-postmerge-20261023-e1/postmerge-normal-F-left-run/webots`（head 2997a18）
  - `publisher_packets.jsonl` 4500 行、`ego_trace.jsonl` 4500 行（仿真 0.01–45.0 s）；
  - verifier `status=PASS`，`receiver_publisher_correlation.status=PASS`，`coverage_valid=true`，58 个注册 actor 集合一致。
- 跨 run 汇总见 `unsafe_authorization_scan.json`：24 个已录 run，0 行“无效证据下的授权”。

**缺口**：7 个故障/恢复 case（pause_before / pause_during / wrong_channel / remove_actor / insert_unregistered / out_of_order / conflicting_duplicate）在**任何 head 上都没有真实 Webots 运行记录**。因此“failure behavior in the running city scene”这一半无法判定，本轮列为待跑。

---

### W2 目标车道 actor 归属 + 前后纵向 gap 符号（F 和 B 两个方向）

**状态：已满足（Tier A #3/#4 PASS：F/B 双向 front/rear 归属与 gap 与独立 oracle 一致）**

- 归属与符号：`lane_change_observation.py:681-749` `_lane_clearance`
  - 横向过滤 `lateral_error > lane_half_width + 0.75` → 忽略（`694-695`）；
  - 边界模糊 `lateral_error > lane_half_width - 0.25` → `ambiguous`，整条观测 fail closed（`698-699`、`1403-1405`）；
  - 方向相关符号：`delta_s = (ego_s-actor_s) if direction=="B" else (actor_s-ego_s)`（`702-703`）——B 车道 polyline 按行驶顺序存放、而 `road_s_m` 沿 B 递减，所以取反；
  - `delta_s>0` → front、`<0` → rear（`706-711`）；
  - gap 为**中心到中心**的站位差（`725` 注释 `centre-to-centre metres from world XY`）；
  - closing：front = `max(0, ego_v - actor_v)`，rear = `max(0, actor_v - ego_v)`（`726,734`）。
- verifier 独立重算：`verify_issue22_scenario.py:374-390`，用**沿 polyline 的弧长**而非 `road_s_m`，`signed = actor_station - ego_station`，front 取 `signed>0`。
- 两套公式在 F/B 上均应一致；本轮离线验证见 `offline_gap_sign_check.json`（ANALYSIS_A.md §A2）：F_left 与 B_right 的 front/rear 归属、38.0 m gap 完全一致（差 0.000 m）。
- 已有单测（B 方向“前方 actor 必须是 front、gap 为正”已被覆盖，无需新增）：
  - `examples/webots_demo/tests/test_lane_change_observation.py:421` `test_f_b_left_right_signed_gaps_velocity_projection_nearest_and_adjacent_lane`（F/B × left/right 参数化，B 方向 `front_station = station - 25`，断言 `nearest_front_gap_m ≈ 25`）；
  - 同文件 `348` `test_target_lane_front_rear_both_clearance_and_lane_assignment`；
  - 同文件 `385` `test_rear_vehicle_blocking_ttc_and_missing_stale_truth_reject`（B/right，rear gap 10 m、closing 5 m/s）。

**缺口**：B 方向没有任何真实 Webots run（现状只有 F_left 的 `normal_F_left` 与 `front_gap_below_15_F_left`）。

---

### W3 注册的**运动**后车场景 + closing speed / TTC 处理

**状态：已满足（Tier A #1/#2 PASS：触发 0.95 s、连续 0.76 s、停止 gap 22.117 m、R1 0.0 m/s）**

- 运动 actor 实现：`lane_change_scenario_runtime.py:194-200`（`physics_solid_constant_velocity` 替换为 Physics-backed Solid）、`431-479` `_drive_actors_and_log`（只测量并记录）、`481-507` `after_publish`（发包后 setVelocity，**[R1]**）；
- 运动学 oracle：`verify_issue22_scenario.py:502-598` `_actor_motion_oracle`（速度与位移导数一致、稳定窗 ≥0.75 s）；
- TTC oracle：`verify_issue22_scenario.py:409-423`（rear、gap>15、closing>0、TTC<3、trace 值与 oracle 值在容差内）。
- **阶段 A 确认的缺陷**：当时唯一的动态 case `dynamic_rear_ttc_F_left` 后车 15 m/s、触发窗 `gap_window_m=[19.5,21]`、停止条件要求 `rear_ttc_below_3s` 连续 0.75 s。
  - 由 `lane_change.py:71-85` 的判定顺序，`gap<15` 会先返回 `rear_gap_below_minimum`，所以 TTC 分支只在 `15<gap<3v` 成立；
  - 触发窗上限 21 m → 可用区间仅 21→15 m = 6 m，15 m/s 下 **0.40 s < 0.75 s**，判据不可达（`dynamic_rear_feasibility.json`）；
  - 且 B 方向完全没有动态后车 case（F/B 双向要求未满足）。
- **阶段 B 修复（commit 43293ac）**：v=12 m/s、触发窗 `[30,31]`、初始间距 42 m，`dynamic_rear_ttc_F_left` + 新增 `dynamic_rear_ttc_B_right`；
  最坏 `T=(30−15)/12=1.25 s ≥ 1.10 s`，触发 t=0.916667 s；actor 起点距车道端 **2.5429 m**（`generator_geometry.json`）；
- **R1 修复（commit 85195f9）**：[R1] 包内速度改为实测值后，`_actor_motion_oracle` 才可能 PASS（详见 ANALYSIS_A §A4 补记）。

---

### W4 保持“仿真真值”与“可复用道路感知”的区分

**状态：已满足**

- `src/group2_autonomy` 内 `import controller` / `from controller` / `import vehicle` / `supervisor` 命中数 = 0；字面量 `webots_supervisor_world_truth` 命中数 = 0（本轮 PowerShell 全量扫描，命令见 commands.log）。
- 真值只出现在：`controllers/lane_change_truth/*`（发布侧）与 `controllers/group2_demo/lane_change_observation.py`（接收侧），并强制 `source == "webots_supervisor_world_truth"`（`167-170`、`1361-1365`）；verifier 亦按同一标签核验（`301`、`326`）。
- `src/group2_autonomy/adapters/webots/adapter.py` 只接受注入的 `driver` 对象，不 import Webots SDK，属于“适配器”而非“感知依赖”。

---

### W5 拒绝缺失 / 过期 / 不完整 / 冲突的覆盖；“没有检测”不得等于“净空”

**状态：已满足（故障路径 7/7 PASS；两轮扫描 19 run、0 unsafe）** **[R6]**

- 已核实：代码路径 + 单测 + 24 个已录 run 的跨 run 扫描；健康路径与 F 方向 deny 有真实运行证据，但 7 个故障/恢复 case 还没有在城市场景跑过，Tier A 通过后再升级为“已满足”。

- gate 判定顺序 `lane_change.py:71-85`：`coverage → gap is None → gap 非法 → gap<15 → closing 非法 → TTC<3`；`coverage is not True` 永远第一条。
- “没有 actor”只在**完整注册表**前提下才置 `front_clear/rear_clear=True`（`728-737`）；覆盖无效时 `front_coverage_valid=False`，gate 直接返回 `front_coverage_invalid`。
- 观测构建端 fail closed：覆盖/注册表（`1358-1378`）、时效 0.15 s（`1382-1385`）、归属模糊（`1403-1405`）、时间戳（`1387` `observed_at = min(ego_state_time, packet_time)`）。
- 单测：`test_lane_change_observation.py:512`（ambiguous / same-station fail closed）、`550`（schema/freshness/registry/receiver）、`734`（单调包 + batch fail closed + TTL 恢复）、`tests/unit/test_planning_control_lane_change.py:171`（rear=None 不发起换道）、`186-196`（15 m 门限双向）。
- 跨 run 扫描：`unsafe_authorization_scan.json` —— 24 个 run、**0 行**“coverage 无效 / 包缺失或过期 / actor 集合不一致 / 空注册表”下的 accepted/maintained。

---

## 2. Acceptance criteria

### A1 真实 Webots 场景展示：clear lane、blocked front、approaching rear、missing actor、stale/missing packet

**状态：已满足（clear lane：`open_lane_B_left`；blocked front：`front_gap_below_15_B_right`；approaching rear：`dynamic_rear_ttc_F/B`；missing actor：`remove_registered_actor_*`；stale/missing packet：`publisher_pause_*`）**

| 行为 | 真实运行证据 | 结论 |
|---|---|---|
| clear lane | `normal_F_left`（2997a18，`docs/issue29-evidence/issue29-postmerge-20261023-e1/postmerge-normal-F-left-run/webots`）FINAL_PASS | 有，但用的是 #21 adapter；矩阵自带的 `open_lane_*` 从未跑过 |
| blocked front | `front_gap_below_15_F_left`（b1/c1 head，`docs/issue29-evidence/issue29-round2-20261022-b1/neg-front-gap-below-15-F-left`）PASS | 有，仅 F_left |
| approaching rear | 无 | 判据不可达（W3），B 方向缺失 |
| missing actor | 无 | 故障 case 从未运行 |
| stale/missing packet | 无 | 故障 case 从未运行 |

### A2 Gate 决策与实测 gap 带原始观测时间记录

**状态：已满足（机制 + Tier A #3/#4 的 F/B 双向真实证据）**

- trace 每行携带：`ego_state_timestamp_s`、`observation_timestamp_s`（= min(ego 状态时刻, 包时刻)，`lane_change_observation.py:1387`）、`packet_timestamp_s`、`packet_sequence`、`packet_session_id`、`packet_age_s`，以及 `front_gap_m / rear_gap_m / *_closing_speed_mps / *_ttc_s`；
- verifier 用 packet 内 `timestamp_s` 与 trace 的 `simulation_time_s` 独立重算 age 并强制 `-0.02 ≤ age ≤ 0.15`（`224`、`312-321`）；
- 真实证据：`normal_F_left` 的 4500 行、`front_gap_below_15_F_left` 的 277 行（首拒绝行 `simulation_time_s=2.01`、`packet_timestamp_s≈2.00`、`observation_timestamp_s≈2.00`）。

### A3 合成 gap 或未经验证的后方覆盖不得授权换道

**状态：已满足（机制 + 两轮 19 个 run 扫描 0 违规）**

- 机制见 W5；
- `unsafe_authorization_scan.json`：24 run、0 违规；
- 需要在阶段 C 用同一脚本对新 Tier A 全部 run 复跑，并作为 PR 交付。

---

## 3. 已知缺陷（D1–D6）复核结论

| 编号 | 结论 | 依据 |
|---|---|---|
| D1 动态后车判据不可达 | **成立，已修（43293ac + 6942591）；Tier A #1/#2 PASS** | 旧场景 0.40 s < 0.75 s；T1 修复后触发 0.95 s、连续 0.76 s、停止 gap 22.117 m |
| D2 C2-b 0.59 s 提前退出 | **当前 head 不复现**（Tier A #1/#2 都完整触发并 PASS；历史 run 仍不可归因） | ANALYSIS_A §A4；`issue22-r2-20261023-a/dynamic_rear_ttc_F_left/` |
| D3 adjacent_lane_actor 几何 | **成立，已修（43293ac）** | 旧：中心 8.0 m → 真实保险杠间隙 3.6225 m，已进入 5 m 停车带；新：后方 20 m → 15.6225 m（ego 后悬 0.8775 + Prius 前悬 3.50），≥ 9.4 m | ANALYSIS_A §A5-D3；`generator_geometry.json` |
| D4 预算 | **成立，已修（43293ac）** | 旧 120 s / 180 s 在 0.2× 下只够 36 s；新：deny {10,120}、complete {60,420}、fault {30,240}（fault 约第 7 s 才 EXECUTING） | ANALYSIS_A §A5-D4 |
| D5 trace 尾部被记为 correlation failure | **不成立（非语义缺陷）；#31 (C) 归因更正为墙钟预算** | 1133 行无 packet identity 的行全部是 `not_requested`/`IDLE`/`no_lane_change_edge_in_local_horizon`，授权行 0 行；#31 (C) 对应 d1，FAIL 来自 **180.451 s** > 180 s 的 `timed_out`/exit 1，correlation 为 PASS（2817+1616、4432 包）、completion=true；c1 同类（180.487 s、2817+1284、4101 行） | ANALYSIS_A §A5-D5 |
| D6 故障恢复判据与设计矛盾 | **不成立** | `basic_planner.py:829-866` 的 HOLD 状态机保留 `_lane_change_world_path` 与 `_active_lane_change_identity`，连续 3 个新帧 ID 的安全样本后恢复 ACTIVE；`tests/unit/test_lane_change_evidence_loss.py:103` 已证明“冻结路径 + 同一次执行恢复” | ANALYSIS_A §A5-D6 |

---

## 4. 超出 #22 范围

| 项 | 归属 |
|---|---|
| 相机测距 / 单层 LiDAR 近场通道的精度 | #23 / #24 |
| 曲率限速、弯道 Frenet 换道 | #31 |
| adjacent_lane_actor 的真实几何缺陷细节 | #31 第 1 项（本轮只修场景参数，不修感知） |

---

## 5. 阶段 B 修订与验证（节点 1 评审）

| 评审项 | 落实 | 证据 |
|---|---|---|
| R1 truth 包发布实测速度 | `85195f9`：`tick()` 只测量，发包后 `after_publish()` 下指令；1e-4 容差未放宽 | `test_lane_change_truth_publish_order.py`；`issue22-r1-20261023-b/r1_fake_scenario_table.json`（旧 0/4、新 4/4 相关样本） |
| R2 动态 case 42 m + B 方向 | `43293ac`：v=12、[30,31]、42 m，F/left 与 B/right | `generator_geometry.json`：距车道端 2.5429 m、t=0.916667 s、T=1.25 s |
| R5 adjacent 真实车体尺寸 | `43293ac`：后方 20 m；ego 后悬 0.8775 + Prius 前悬 3.50 | 保险杠 15.6225 m（≥ 9.4 m）；走廊中心距更正为 26.2211 m |
| R3 #31 (C) 归因更正 | verifier 不改；#22/#31 评论同步 | ANALYSIS_A §A5-D5：d1 180.451 s > 180 s、timed_out、exit 1；correlation PASS(2817+1616)、complete=true；c1 同类（180.487 s、2817+1284） |
| R6 状态措辞 | W5、A3 改为“机制已满足；城市场景故障路径证据待 Tier A”；W1 不变 | 本文件 |
| R7 证据卫生 | `baseline_pytest.log` UTF-8 无 BOM；ANALYSIS_A 增加证据索引；删除 4 个未引用脚本 | `issue22-r1-20261023-b/commands.log` |
| 全量测试 | **1076 passed**（基线 1069，+7） | `issue22-r1-20261023-b/full_pytest.log`、`full_pytest_exit.txt`（exit 0） |
| Lint | `ruff check --no-cache .` → All checks passed | `issue22-r1-20261023-b/commands.log` |

安全门槛（15 m / 3 s / 0.15 s / 12°）零改动；`src/`、verifier、observation、gate 均未改。

---

## 6. 阶段 C（Tier A）结果

HEAD `a50f4ce`；9 个 run 在 `../issue22-r1-20261023-c/`，逐项数字与命令见 `../issue22-r1-20261023-c/RUN_LOG.md`，每个 run 另有 `tier_a_summary.json`。

| # | case | verifier | 结论 |
|---|---|---|---|
| 1 | `dynamic_rear_ttc_F_left` | BLOCKED | R1 PASS（177/177，包内-实测 0.0）；触发从未发生：10/10 个窗口内 tick 被 `_actor_speed_stable` 的 `no_full_0.5s_history` 拒绝 |
| 2 | `dynamic_rear_ttc_B_right` | BLOCKED | 同上（B 方向） |
| 3 | `front_and_rear_far_F_left` | PASS | front 38.0014 / rear 37.9986 m；accept 2.01 s，complete 10.31 s |
| 4 | `front_and_rear_far_B_right` | PASS | 同上，B 方向；complete 10.24 s |
| 5 | `front_gap_below_15_B_right` | PASS | 首拒绝 2.01/2.0/2.0；front gap 10.0014 m；77 行拒绝 |
| 6 | `rear_gap_below_15_F_right` | PASS | 首拒绝 2.01/2.0/2.0；rear gap 9.9986 m；77 行拒绝 |
| 7 | `publisher_pause_before_edge_execution_F` | FAIL | pause 0.5–0.9 s 时 `observation_constructed=false`，期望分支未出现 |
| 8 | `publisher_pause_during_execution_B_left` | PASS | fault 10.03–10.63；HOLD 10.17–10.69；10.64 同 identity/路径恢复 |
| 9 | `remove_registered_actor_during_execution_B_left` | FAIL | 恢复后 fresh packet = 0，coverage 未恢复，墙钟 240.47 s 超时 |

扫描：`../issue22-r1-20261023-c/unsafe_authorization_scan_tierA.json` — 9 run、**0 unsafe**。

结论：W2 / A2 / A3 升级为“已满足”；W1、W5 只部分成立（7/9）；W3 仍为缺陷（触发判据）；A1 仍缺 approaching rear 与 missing actor 的 PASS 证据。

---

## 7. 第二轮（T1–T3 修复与 Tier B）结果

证据目录 `../issue22-r2-20261023-a/`，逐项数字见 `../issue22-r2-20261023-a/RUN_LOG.md`。

| # | case | verifier | 关键数字 |
|---|---|---|---|
| C1-1 | `dynamic_rear_ttc_F_left` | **PASS** | 触发 0.95 s；首行 0.96 s；连续 0.76 s；停止 gap 22.117 m；R1 32/32，0.0 m/s |
| C1-2 | `dynamic_rear_ttc_B_right` | **PASS** | 同上（B 方向） |
| C1-3 | `remove_registered_actor_during_execution_B_left` | **PASS** | 恢复 10.63 s；fresh 10.64 s；HOLD 0.64 s；同 identity 10.64 s |
| C1-4 | `publisher_pause_before_edge_execution_F` | **PASS** | 2.01 s stale（age 0.22）；0 授权；接受 2.41 s；完成 10.58 s |
| C2-5 | `wrong_channel_during_execution_B_right` | **PASS** | fault 10.03–10.63；stale 10.17；恢复 10.64 同 identity |
| C2-6 | `insert_unregistered_vehicle_during_execution_F_right` | **PASS** | mismatch 10.05（59 行）；恢复移除；77 fresh |
| C2-7 | `out_of_order_sequence_F_left` | **PASS** | fault 10.03–10.23；out-of-order 10.04（9 行） |
| C2-8 | `conflicting_duplicate_sequence_B_left` | **PASS** | fault 10.03–10.23；conflict 10.04（20 行） |
| C2-9 | `open_lane_B_left` | **PASS** | 接受 10.03；完成 18.61；横向误差 0.0406 m |
| C2-10 | `adjacent_lane_actor_F_left` | **PASS** | 接受 2.01；完成 10.24；actor 始终不在目标车道；最小保险杠间隙 15.618 m |

- 第二轮扫描：`../issue22-r2-20261023-a/unsafe_authorization_scan_r2.json` — 10 run、**0 unsafe**。
- **最终：Tier A 9/9 PASS（第一轮 5 + 本轮补跑 4）；Tier B 6/6 PASS；两轮共 19 个 run、0 行不安全授权。**
- 安全门槛（15 m / 3 s / 0.15 s / 12°）零改动；`verifier`、`observation`、`gate`、`src/` 未改。

