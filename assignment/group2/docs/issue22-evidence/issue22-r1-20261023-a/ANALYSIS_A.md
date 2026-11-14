# Issue #22 复核分析（round 1，阶段 A + 节点 1 评审修订）

- 基线：`upstream/main = e3225bc`（≡ 2997a18 的代码）
- 分支：`fix/issue22-clearance-validation`
- 本文件在节点 1 评审后按 R1–R7 修订；修订处标 **[R#]**。阶段 A 的结论未被推翻的保持原文数字。
- 本阶段未启动 Webots，未修改业务代码（阶段 B 的改动见文末）。

## 证据索引（每个数字 → 脚本 → 输出）

所有路径相对本目录（`docs/issue22-evidence/issue22-r1-20261023-a/`），新的阶段 B 脚本在
`../issue22-r1-20261023-b/`。`*.txt` 由 `../issue22-r1-20261023-b/capture_probe_outputs.py`
把对应脚本的 stdout 原样落盘（UTF-8 无 BOM、LF）。

| 数字 / 结论 | 脚本 | 输出 |
|---|---|---|
| F/B 归属、38.000 m gap、两套公式差 0.000 m | `analyze_issue22_offline.py` | `offline_gap_sign_check.json` |
| v=6/8/10/12/15 的 TTC 窗与最大触发 gap | `analyze_dynamic_rear_feasibility.py` | `dynamic_rear_feasibility.json` |
| 请求→首次 gate 延迟 0.01 s（deny 几何）；normal_F_left 的 3.51 s 是几何而非 harness 延迟 | `probe_latency.py` | `probe_latency.txt` |
| 4500 行 trace、1133 行尾部 not_applicable、0 行授权 | `probe_normal_fl.py` | `probe_normal_fl.txt` |
| acceptance 25.88 s、EXECUTING 25.88–33.66 s、completion 33.67 s | `probe_completion.py` | `probe_completion.txt` |
| 首拒绝行 sim 2.01 / packet 2.00 / observation 2.00 | `probe_deny_row.py` | `probe_deny_row.txt` |
| 首条带 packet 的 trace 行 5.51 s / 2.01 s | `probe_first_packet.py` | `probe_first_packet.txt` |
| C2-b：exit 0、墙钟 34.55 s、0.59 s controller_exit、无 stop/limit 事件 | `inspect_c2b.py` | `inspect_c2b.txt` |
| C2-b：59 行 trace、全部 coverage_valid=false、接收侧无包 | `inspect_c2b_trace.py` | `inspect_c2b_trace.txt` |
| C2-b 各 controller 的启动阶段 | `inspect_stages.py` | `inspect_stages.txt` |
| 旧 head：0xC0000022 / 0xC0000005 与 run head | `inspect_runs_meta.py` | `inspect_runs_meta.txt` |
| adjacent 旧 run：1500 行、1300 行 EXECUTING、末 50 行速度≈0 | `inspect_adjacent_run.py` | `inspect_adjacent_run.txt` |
| 走廊出口 16.84 m、保险杠 21.84 m、中心距 26.2211 m | `compute_corridor_exit.py` | `compute_corridor_exit.txt` |
| 24 个已录 run、0 行无效证据授权 | `scan_unsafe_authorizations.py` | `unsafe_authorization_scan.json` |
| 1069 passed / 38.65 s；`pytest_session_exitstatus=0` | `.pytest-workaround/run_pytest.py -p exitcode_plugin` | `baseline_pytest.log`、`pytest_exit.txt`（插件 `exitcode_plugin.py`） |
| 42 m、[30,31]、t=0.916667 s、起点内 2.5429 m、保险杠 15.6225 m | `../issue22-r1-20261023-b/check_generator_geometry.py` | `../issue22-r1-20261023-b/generator_geometry.json` |
| R1：同一 fake 场景 15.000 / 14.700 / 0 与 4 个相关样本 | `../issue22-r1-20261023-b/r1_fake_scenario_table.py` | `../issue22-r1-20261023-b/r1_fake_scenario_table.json` |
| #31 (C)：d1 墙钟 180.451 s、timed_out=true、exit 1、correlation PASS(2817+1616，4432 包/4433 行 trace)、complete=true；c1 同类（180.487 s、2817+1284、4101 行） | 直接读两个 run 的 `acceptance_summary.json` / `publisher_packets.jsonl` / `ego_trace.jsonl` | `../../issue29-evidence/issue29-round4-20261023-d1/phase4-issue21-deny/webots/`；`../../issue29-evidence/issue29-round3-20261023-c1/phase4-issue21-deny/webots/` |

---

## A2 F/B 符号与归属

### 方法

用矩阵里 F 与 B 各一个 `front_and_rear_far_*` 的**初始位姿**离线重算：

1. 观测侧公式：直接 import 生产代码
   `examples/webots_demo/controllers/group2_demo/lane_change_observation.py`
   的 `_project_polyline`（`390-414`）与 `_lane_clearance`（`681-749`）；
2. verifier 侧公式：直接 import `examples/webots_demo/tools/verify_issue22_scenario.py`
   的 `_polyline_projection`（`39-68`），按 `_traffic_oracle`（`374-390`）的方式重算
   `signed = actor_station - ego_station`；
3. 两个 case 的 ego 位姿、actor 位姿、车道图全部取自
   `examples/webots_demo/scenarios/issue22_city_matrix.json` 与
   `examples/webots_demo/waypoints/group2_city_navigation_waypoints.json`。

两套公式的站位定义不同，这是**刻意**的：
- 观测侧用 `road_s_m`，B 车道沿行驶方向递减，所以 `delta_s = ego_s - actor_s`（`lane_change_observation.py:702-703`）；
- verifier 用 polyline 弧长（waypoint 顺序 = 行驶顺序），所以 B 车道沿行驶方向递增，直接用 `actor_along - ego_along`。

### 结果（`offline_gap_sign_check.json`）

| case | direction/side | actor | 观测侧角色 | verifier 角色 | gap（观测 / verifier） | closing | TTC |
|---|---|---|---|---|---|---|---|
| front_and_rear_far_F_left | F/left | GRID_PARKED_001（+38 m） | front | front | 38.000 / 38.000 m | 0.0 m/s | None |
| front_and_rear_far_F_left | F/left | GRID_PARKED_002（−38 m） | rear | rear | 38.000 / 38.000 m | 0.0 m/s | None |
| front_and_rear_far_B_right | B/right | GRID_PARKED_001（+38 m 沿行驶方向） | front | front | 38.000 / 38.000 m | 0.0 m/s | None |
| front_and_rear_far_B_right | B/right | GRID_PARKED_002（−38 m 沿行驶方向） | rear | rear | 38.000 / 38.000 m | 0.0 m/s | None |

- `roles_agree = True`、`gaps_agree_within_1m = True`（差值 0.000 m）；
- 两个 actor 都是 `physics_solid_stationary`，closing=0 所以 TTC=None，不触发 TTC 分支，符合 `traffic_oracle_condition = front_and_rear_ids` 的设计。

### 结论

**未发现符号或归属错误**，B 方向的“前方 actor 必须是 front、gap 必须为正”已有单测覆盖：

- `examples/webots_demo/tests/test_lane_change_observation.py:421`
  `test_f_b_left_right_signed_gaps_velocity_projection_nearest_and_adjacent_lane`
  （`@pytest.mark.parametrize` F/B × left/right；B 方向 `front_station = station - 25`，
  断言 `nearest_front_gap_m == pytest.approx(25.0)`、`nearest_rear_gap_m == pytest.approx(30.0)`）；
- `test_lane_change_observation.py:348` `test_target_lane_front_rear_both_clearance_and_lane_assignment`；
- `test_lane_change_observation.py:385` `test_rear_vehicle_blocking_ttc_and_missing_stale_truth_reject`
  （B/right：rear 10 m + closing 5 m/s → `is_safe() == False`）。

因此 B4 在阶段 B **不需要**改 observation/gate；缺的只是 B 方向的真实 Webots 运行。

---

## A3 动态后车 TTC 判据可达性（D1）

### 判据推导（数字 + 行号）

`src/group2_autonomy/planning/lane_change.py:71-85`：

```
73  if coverage is not True:      -> "{side}_coverage_invalid"
75  if gap is None:               -> None / "{side}_clearance_unproven"
77  if gap 非法:                  -> "{side}_gap_invalid"
79  if gap < minimum:             -> "{side}_gap_below_minimum"        (minimum = 15.0, 行 120/140)
81  if closing 非法:              -> "{side}_closing_speed_invalid"
83  if closing > 0 and gap/closing < 3.0: -> "{side}_ttc_below_3s"    (3.0 硬编码, 行 83)
```

因为 `gap < 15` 在 TTC 之前返回，后车场景里 `rear_ttc_below_3s` 成立的 gap 区间是

```
15 ≤ gap < 3v        （ego 静止，closing = v）
```

从触发窗上限 g0 开始计，该分支的可持续时间

```
T(v, g0) = (g0 - 15) / v
```

停止条件 `stop_condition = {"type":"gate_branch_duration","equals":"rear_ttc_below_3s","duration_s":0.75}`
（`issue22_city_matrix.json` 的 `dynamic_rear_ttc_*`），因此要求

```
T(v, g0) ≥ 0.75 + 2L + 0.25
```

### 延迟 L 的实测

`L` = “请求触发 → 路线计算 → 首次 gate”。取本轮可核实的同几何 run（ego 静止、换道 edge 在前方 3 m，与动态 case 完全同构）：

- `docs/issue29-evidence/issue29-round3-20261023-c1/phase4-neg-front-gap-below-15-F-left`：
  `production_navigation_request_written` 在 `simulation_time_s = 2.00`，
  第一行 `final_gate_reason = front_gap_below_minimum` 在 `2.01` → **L = 0.01 s（1 个 10 ms 控制周期）**；
- `docs/issue29-evidence/issue29-round2-20261022-b1/neg-front-gap-below-15-F-left` 同值 0.01 s。

`normal_F_left`（`docs/issue29-evidence/issue29-postmerge-20261023-e1/postmerge-normal-F-left-run/webots`）里
“请求 → 第一行带 edge_key 的 gate” = 3.51 s（5.51 − 2.00），但那是**几何**造成的：该 run 的 ego 距换道 edge 还很远
（第一次 `planner_accepted_exact_edge` 在 25.88 s），不是 harness 延迟，不能用于本推导。故取保守上界
**L = 0.05 s（5 个周期）**。

于是要求 `T ≥ 0.75 + 0.10 + 0.25 = 1.10 s`。

### 速度扫描（`dynamic_rear_feasibility.json`）

| v (m/s) | TTC 分支 gap 区间 (m) | 满幅持续时间 (s) | ≥1.10 s? | 满足要求的最大触发 gap (m) |
|---|---|---|---|---|
| 6 | 15 – 18 | 0.50 | 否 | 21.6 |
| 8 | 15 – 24 | 1.125 | 是（但触发窗只剩 0.2 m ≈ 0.016 s ≈ 2 拍） | 23.8 |
| 10 | 15 – 30 | 1.50 | 是（触发窗须 ≤ 26 m，余量≈0） | 26.0 |
| 12 | 15 – 36 | 1.75 | 是 | 28.2 |
| 15 | 15 – 45 | 2.00 | 是 | 31.5 |

**v=6 物理上不可能**：`3v = 18`，只有 3 m / 6 m/s = 0.5 s < 0.75 s，与规划会话的 D1 推导一致（规划会话用 v=15、窗 [19.5,21] 得 0.40 s，同一结论）。

### 选定配置 **[R2]**

```
rear_speed_mps = 12.0
gap_window_m  = [30.0, 31.0]      # 触发窗宽 1.0 m = 0.083 s = 8 拍
initial_gap_m = 42.0              # 触发 t=(42-31)/12=0.917 s；45 m 会越出车道起点
```

- 触发窗口下限 30 m 时（最坏情况）：`T = (30-15)/12 = 1.25 s ≥ 1.10 s`，**余量 0.15 s**；
- 首次 gate 时 gap ≈ 30 − 12×0.01 = 29.88 m，TTC = 2.49 s < 3.0 ✓（`lane_change.py:83`）；
- 停止条件满足时 gap ≈ 29.88 − 12×0.75 = 20.88 m，TTC = 1.74 s，**仍 > 15 m**，不会翻成 `rear_gap_below_minimum`；
- 触发时刻 t = (42−31)/12 = **0.916667 s**；actor 从静止起用约 0.2 s 达到稳定速度（C2-b），0.5 s 的稳定历史仍有约 0.2 s 余量；
- actor 到达 ego 站位需要 42/12 = 3.5 s，停止条件在 t ≈ 0.917+1.25 = 2.17 s 前满足，且 lateral 间隔 3.5 m（目标车道 vs 源车道），**没有碰撞路径**。

**车道起点约束（R2）**：`G_V_B_2_3:F1` 的 polyline 从 y = −127.0 到 −23.0；F 的 ego 在 y = −82.457，
42 m 后 actor 在 y = −124.457，距起点 **2.5429 m**；45 m 则是 −127.457，越过起点 0.457 m，
`_project_polyline` 会把 t 夹到 0，站位和 gap 都失真。B/right 同理：ego 在 −67.543，actor 在 −25.543，
`G_V_B_2_3:B0` 起点 −23.0，距起点 2.5429 m。生成器单测断言每个 dynamic actor 的投影距两端 ≥ 2 m，
见 `../issue22-r1-20261023-b/generator_geometry.json`。

> 为什么不选 v=15 / [33,34]：也可行（1.20 s），但触发窗只有 0.067 s（≈7 拍），且 actor 动能更大、对 `setVelocity` 每步重设的抖动更敏感。v=12 的余量与窗宽同时更好。

### B 方向

同样的公式对 B 成立：`_lane_clearance` 的方向感知符号（`702-703`）保证“沿行驶方向在 ego 前方=front”，
`_start_matches` 的 `actor_gap_window`（`lane_change_scenario_runtime.py:267-291`）用
`signed_delta < 0` 判定“后车”，与 F/B 无关。生成器用 `ego_xy + left_normal*lateral - d*tangent`
把 actor 放在 ego 之后；B/right 变体只换模板，参数相同。

---

## A4 D2：C2-b 在 0.59 s 退出的原因

证据：`docs/issue22-evidence/runs/c2-dynamic-rear-ttc-stage-commit-20261022-b/`

### 可确认的事实

| 事实 | 证据 |
|---|---|
| Webots 正常退出，退出码 0，未超时 | `process.json`：`exit_code=0`、`timed_out=false`、`wall_time_s=34.55`、`wall_time_limit_s=180` |
| 最后一次仿真时刻 0.59 s | `supervisor_runtime.jsonl` 最后一行 `0.59 scenario_controller_exit {"reason":"controller_exit"}` |
| 没有 stop-condition / 时间上限事件 | 该文件里只有 `actor_placed`(0.0)、`scene_initialized`(0.0)、`scenario_started`(0.0)、`scenario_controller_exit`(0.59) |
| 没有异常 | 无 `controller_runtime_error` 行；`webots_stdout.log`/`webots_stderr.log` 均为空 |
| 触发条件从未满足 | ego trace 59 行（0.01–0.59 s），gap 从 38.6 m 只降到 ≈29.7 m，而当时触发窗是 [19.5,21]（约 1.17 s 才进入） |
| 接收侧一直没有包 | 59 行全部 `coverage_valid=false`、`expected_actor_ids=[]`；而发布侧 0.01 s 就 `coverage_valid=true` 并发出 9194 B 包 |

### 机制推断

`lane_change_truth.py` 的主循环只有在 `supervisor.step()` 返回 −1 时才 `break`（`449-450`），
然后 `finally` 调 `runtime.close()`（`510-515`），后者写 `scenario_controller_exit`（`lane_change_scenario_runtime.py:697-703`）。
另一条能走到同一个 `close()` 的路径是异常，但异常分支会先写 `controller_runtime_error` 并 `simulationQuit(2)`（`504-509`），
与 `exit_code=0`、无错误行矛盾。两个主动退出点（stop condition `584`、时间上限 `587`）都会**先写事件再退出**，
事件也都不存在。

**结论：仿真是被 Webots 侧结束的（`step()` 返回 −1），不是我们的 runtime 主动 quit，也不是异常。**
日志里没有 Webots 侧的关闭原因，因此**具体触发者无法从这份证据判定**。

### 这份证据不能归因到某个提交

`scenario_manifest.json` 记录 `git.head = e9bb67de`，但
`git cat-file -e e9bb67d:examples/webots_demo/controllers/lane_change_truth/lane_change_scenario_runtime.py`
返回 128（该 head 里**没有**这个文件），而 run 的 `supervisor_runtime.jsonl` 明确由这个模块写出。
说明该 run 跑的是**未提交的工作区**，manifest 的 head 字段不可信。

因此：不能用这份证据判定“是当前代码的缺陷”；也不能用“后续提交已修”来解释。
同一 case 的另外两次尝试（`c2-dynamic-rear-ttc-20261022-a`：exit 0xC0000022 访问被拒、墙钟 0.1 s；
`round5-S3-dynamic-rear-ttc-real-20261022-b111`：exit 0xC0000005 崩溃、墙钟 20.6 s）也都是旧 head / 不可归因。

### A4 补记：R1（truth 包发布的是指令速度，不是实测速度）

**[R1] 规划会话用 C2-b 的 `publisher_packets.jsonl` / `actor_motion.jsonl` 复算，发现阶段 A 漏掉了一个
当前代码上的确定性缺陷。**

| t (s) | 包内 vy (m/s) | 包内位置差分 (m/s) | `actor_motion` 的 getVelocity (m/s) |
|---|---|---|---|
| 0.07 | 15.000 | 15.000 | 15.000 |
| 0.17 / 0.22 / 0.32 / 0.52 | 15.000 | 14.753 / 14.720 / 14.700 / 14.708 | 14.70–14.71 |

机制（修复前）：`lane_change_truth.py:453` 先调 `runtime.tick()`；tick 在
`lane_change_scenario_runtime.py:447-478` 先 `getVelocity` 记录实测值，再在 474 行 `setVelocity(15)`；
随后 `make_snapshot` 在 342 行再次 `getVelocity`，读回的是**刚设置的指令值** 15.000。
物理实际只有约 14.70 m/s（Solid 盒与地面接触损失约 2%）。

后果：`_actor_motion_oracle` 要求 motion 行与包内速度差 ≤ 1e-4（`verify_issue22_scenario.py:553-554`），
所以从 t ≥ 0.17 s 起每个样本都判 `no unique time-aligned packet actor`，C2-b 只有 2/10 个样本相关成功。
对 `outcome=deny` 且 `gate_branch=rear_ttc_below_3s` 的 case，verifier 的 PASS 条件包含 `motion_oracle=PASS`
（`verify_issue22_scenario.py:1035-1037`），**无论 D2 是否存在，这个判据在当前代码上都过不了**。

修法（阶段 B，commit `85195f9`）：测量 → 发布 → 下指令。`tick()` 只测量并写 `actor_motion.jsonl`；
`make_snapshot` 发布同一物理样本；发包结束后 `lane_change_truth.py` 调 `runtime.after_publish(sim_time)` 下指令。
`parked_proto` / `physics_solid_stationary` 永远不收指令（回归断言）。
1e-4 容差未放宽。fake Supervisor 单测见
`examples/webots_demo/tests/test_lane_change_truth_publish_order.py`，
同一 fake 场景的修复前后对照见 `../issue22-r1-20261023-b/r1_fake_scenario_table.json`。

### 决定

D2 本身仍不可归因；但 R1 已证明当前 truth 包不满足“truth = 世界实测”的契约，阶段 C 跑动态 case 之前必须修，
且修复后 `_actor_motion_oracle` 才可能 PASS。

**阶段 C 结论（D2 关闭）**：第二轮 #1/#2 两个动态 run 都完整跑满触发并 PASS（见
`../issue22-r2-20261023-a/RUN_LOG.md`），没有在触发前退出。**D2 在当前 head 上不复现**；历史 C2-b 的 0.59 s
退出仍不可归因（其 manifest head 早于 runtime 文件）。

---

## A5 D3 / D4 / D5 / D6

### D3 adjacent_lane_actor 几何 **[R5]**

现状（修复前）：actor `parked_proto` 放在**源车道** ego 前方 8.0 m。用真实车体尺寸（节点原点在后轴）：

```
BmwX5.proto             boundingObject x ∈ [-0.8775, 3.6775]   (后悬 0.8775, 前悬 3.6775)
ToyotaPriusSimple.proto boundingObject x ∈ [-0.70,  3.50]     (后悬 0.70,   前悬 3.50)
```

（静态读自 Webots R2025a 的 PROTO 缓存；未启动 Webots。推导见 `compute_corridor_exit.py` 与
`../issue22-r1-20261023-b/check_generator_geometry.py`。）

前方 8.0 m 时保险杠间隙 = 8.0 − 3.6775 − 0.70 = **3.6225 m**，已在 5 m 停车带内；
实测：`docs/issue29-evidence/issue29-round3-20261023-c1/phase4-neg-adjacent-lane-actor-F-left`
（1500 行 / 15 s）里 1300 行 `planner_state=EXECUTING`、末段 ego 速度 ≈ 0，`identity_completion_feedback_rows=0`，
`complete=false` → 期望的 `lane_change_complete` 不可达。

**修法（选 A，阶段 B 已实施）**：把 actor 改放到**源车道 ego 起点后方 20.0 m**。
保险杠间隙 = 20.0 − 0.8775（ego 后悬）− 3.50（Prius 前悬）= **15.6225 m**：

1. ≥ 9.4 m（#31 的目标），远高于 5 m 停车带与 6 m 释放带；
2. 在后方 → ego 向前行驶只会**拉大**距离，换道路径完全不受影响；
3. actor 仍在**源车道**，`expected_adjacent_actor_excluded_from_target_lane` 仍是真实判据；
4. 与 8.0 m 前方相比，不再需要“等 ego 驶出走廊”，判据更稳定。

对照数字（若坚持放在前方）：走廊半宽 = 1.75（`basic_planner.py:1710`）+ 0.35（`basic_planner.py:70`）= 2.10 m；
quintic 横向偏移 `3.5 × (10u³−15u⁴+6u⁵)` 达到 2.10 m 时 u = 0.5537，即 25 m 换道中的 13.84 m；
ego 起点还在入口前 3 m，所以要先走 **16.84 m** 才让左侧那辆车出走廊；
因此前方停放需要 ≥ 5.0 + 16.84 = **21.84 m 保险杠间隙** = **26.2211 m 中心距**（21.8436 + 4.3775）。
比较：阶段 A 用“2.2 m 半长 × 2”得 26.24 m；真实尺寸更正为 **26.2211 m**，结论（前方不如后方稳）不变。

### D4 预算 **[R4]**

实测：
- deny 类：`phase4-neg-front-gap-below-15-F-left` 仿真 2.77 s / 墙钟 26.3 s（含约 22 s 启动）；
- complete 类：`postmerge-normal-F-left-run/webots` 仿真 45 s / 墙钟 191.7 s（0.235× 实时），
  acceptance 25.88 s、EXECUTING 25.88–33.66 s、completion feedback 33.67 s；
- fault 类：`normal_F_left` 从 y=−94.31 开到首次接受（y=−87.43）用 4.88 s（21.00→25.88 s），EXECUTING 持续 7.8 s；
  曲率限速使车速只有 1–2.5 m/s（#31）。fault case 从 y=−94.31 / −55.69 出发，大约第 7 s 才进入 EXECUTING。

按 0.2× 最坏值 + 30% 余量（启动 22 s）：

```
wall = (22 + sim / 0.2) × 1.3
```

| case 类别 | simulation_time_s | wall_time_s | 依据 |
|---|---|---|---|
| deny（front/rear gap、TTC） | 10 | 120（计算 93.6） | 实测 2.77 s，余量 3.6× |
| lane_change_complete（open/far/adjacent） | 60 | 420（计算 418.6） | 实测 45 s 内完成；60 s 给 1.3× 余量 |
| fault_recovery | 30 | 240（计算 224） | 约 7 s 才 EXECUTING + 故障 0.2–0.6 s + 恢复 3 帧 + 0.75 s 稳定窗；15 s 的余量 < 1.5× |

现状（修复前）是 `{120, 180}`：0.2× 下 180 s 墙钟只能跑 36 s 仿真，complete 类必然被墙钟截断。

### D5 trace 尾部与 packet_correlation_failures **[R3]**

复核结论：**不是语义缺陷**。

- `postmerge-normal-F-left-run/webots`：4500 行 trace，其中 1683 行没有 `packet_session_id`；
  最后一行的 packet 行是 index 3366，之后 1133 行全部是
  `final_gate_result=not_requested`、`final_gate_reason=no_lane_change_edge_in_local_horizon`、`planner_state=IDLE`；
- 这些行**没有声称任何覆盖**（`coverage_valid=false`、`expected_actor_ids=[]`），是“本周期根本没构建换道观测”，
  不是“包流结束后仍在决策”；
- `_traffic_oracle`（`293-304`）把它们记进 `packet_correlation_failures`，但该字段**不参与** `verify()` 的 PASS/FAIL
  （`1021-1049` 只读 `longest_contiguous_correlated_rows` 是否非空）；
- 24 个 run 的扫描显示：这些行里授权行数 = **0**。

**#31 (C) 的归因更正**：#31 (C) 引用的是**第四轮** run
`docs/issue29-evidence/issue29-round4-20261023-d1/phase4-issue21-deny/`（`trace_index 4333–4432`、t≈44.32 s）：
`process.json` 的 `timed_out=true`、`exit_code=1`（墙钟 **180.451 s**，上限 180 s），走
`verify_issue22_scenario.py:1021-1022` 的分支；与 `packet_correlation_failures` 无关。
同一个 run 的 `receiver_publisher_correlation.status = PASS`（2817 行相关成功，另有 **1616** 行 not_applicable；
4432 行 packet、4433 行 trace），`lane_change_completion_oracle.complete = true`。
第三轮的 `docs/issue29-evidence/issue29-round3-20261023-c1/phase4-issue21-deny/` 是同类 run
（墙钟 **180.487 s**、2817 + 1284 = 4101 行），根因相同；两组数字属于不同 run，不能混用。
所以 #31 (C) 的 `sample_count = 0` 只是现象，根因是 D4 墙钟预算。

阶段 B **不改 verifier**（取消原计划的 ②），避免改动没有收益的判定代码；更正同步到 #22 与 #31 评论。

### D6 故障恢复判据是否与设计矛盾

**不矛盾。** 证据：

- `src/group2_autonomy/planning/basic_planner.py:503-526`：EXECUTING 期间失证 → `_lane_change_hold_denial` 给出原因，
  `_update_lane_change_hold` 进入 HOLD（返回 True → `emergency_stop=True`、`target_speed=0`），
  **但 `raw_path` 仍是 `_remaining_lane_change_path`（同一条冻结路径）**，`lane_change_state` 保持 EXECUTING；
- `basic_planner.py:829-866`：恢复需要 `lane_change_recovery_cycles = 3`（`86`）个**新相机帧**的安全样本，
  满足后 `_reset_lane_change_hold()` → `lane_change_phase = "ACTIVE"`，身份与冻结路径都没被清除；
- 只有超过 `lane_change_hold_max_s = 3.0 s`（`85`）才会走 `_lane_change_deadline_exit`（`902-918`）
  → 返回源车道或 WAIT_IN_PLACE；本轮 7 个故障 case 的 `duration_s` 都是 0.2–0.6 s，远小于 3.0 s；
- 单测：`tests/unit/test_lane_change_evidence_loss.py:103`
  `test_observation_loss_holds_then_resumes_the_same_frozen_path` —— 断言 HOLD 期间
  `planner._lane_change_world_path == frozen`，第 3 个新帧后 `lane_change_phase == "ACTIVE"` 且路径不变。

因此 `fault_recovery_oracle` 的 `same_execution_resumed_after_recovery`（`verify_issue22_scenario.py:897-903`）
与设计一致，**不需要改**。B2 对 D6 不产生改动。

---

## 阶段 B 执行结果（本文件所在提交之前）

| commit | 内容 |
|---|---|
| `85195f9` | `fix(webots)`：truth 包发布实测速度（R1）；新增 `test_lane_change_truth_publish_order.py`（3 个 fake Supervisor 测试，含负对照与 stationary/parked 回归） |
| `43293ac` | `test(issue22)`：dynamic F/B（v=12、[30,31]、42 m）、adjacent 后方 20 m、limits deny/complete/fault；生成器与几何单测；重新生成 JSON |
| 本提交 | `docs(issue22)`：R3/R5/R6/R7 修订；`baseline_pytest.log` 转 UTF-8 无 BOM；证据索引；删除未被引用的 3 个编码脚本与 `dump_cases.py` |

## 风险

- 动态 case 的 ego 在 deny 状态下速度必须落在 `measured_ego_speed_window_mps=[0,1]`，否则 oracle 会过滤掉匹配行；
  已确认 `front_gap_below_15_F_left` 在请求之后 ego 最大速度为 0.0013 m/s（ego 停在边界前，换道 edge 在前方 3 m）。
- `_actor_speed_stable` 要求 0.5 s 历史，新配置触发时刻 0.916667 s 满足；若 Webots 的 `setVelocity` 抖动使
  实测速度偏离 12±0.5 m/s，触发会推迟，窗口变窄；届时用 `actor_motion.jsonl` 判断。
- R1 的 fake 模型把物理衰减简化为每步 0.98×；真实 Webots 的 15→14.70 过渡还包含落地前无摩擦的约 1–2 拍，
  这正是把触发时刻放在 0.917 s（而不是首个采样点）的原因。
- C2-b 的退出仍不可归因；阶段 C 首个动态 run 若在触发前被 Webots 结束，按计划停下报告，不重跑。
