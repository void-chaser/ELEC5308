# issue #29 第二轮阶段 A：A2 收尾瞬态根因 / A3 oracle 归属

只读分析。基线 trace：`docs/issue29-evidence/issue29-rootcause-20261022-a1/normal-F-left-run/webots/ego_trace.jsonl`（4500 行）。
行号约定：下文“第 N 行”是 1-based 文件行，等于 0-based 索引 N-1（`analyze_lane_change_trace.py:38` 用 `enumerate(lines, 1)` 编号）。

## 0. 结论摘要

1. 第 3365/3366 行（idx 3364/3365）不是“没做完成判定”，而是判定先跑了、返回 False：progress 23.460921 / 23.495420，阈值 `length - 1.5 = 23.5`（`basic_planner.py:929`），分别差 39.1 mm / 4.6 mm；横向误差早就在 1.5 m 容差内（0.000884 / 0.002159）。
2. 收尾真因是一个约 40–70 mm 的“死区”：观测 `lateral_offset_m` 在 progress 23.43–23.46 之间由 +0.000313 翻到 -0.000996，触发 `observation_lateral_sign_invalid`（`lane_change.py:179-181`），而完成要求 23.5 m，于是必然出现 1–2 个“观测被拒 + 完成未达”的周期。
3. 桥把被拒观测直接丢成 `None`（`navigation_planner_bridge.py:437-445`），planner 对 `None` 一律返回 `"observation_missing"`（`basic_planner.py:744-745`），trace 的 `lane_change_hold_reason` 与真实拒绝原因 `final_gate_reason` 因此分裂。这是 trace 契约缺口 (a)，不是安全事实。
4. 第 3367 行（idx 3366）的满刹车是桥在“完成周期”故意返回 `_empty_path`（`navigation_planner_bridge.py:336-348, 259-264`）；该行 `speed_limit_sources.lane_change_hold = false` 可证明刹车不是 planner 发出的。
5. 完成证据被拆到相邻两行：完成周期有身份、无 `completion_feedback`；下一行有 `completion_feedback`、无身份。analyzer 的 `_feedback_matches`（`analyze_lane_change_trace.py:190-194`）要求两者同行，`completed_identities`（336/359/489-490）因此永远为空 → 第 3367 行被误判 `unauthorized_body_crossing`（`issue21_analysis/summary.json:14132-14139`，margin -2.7449 m）。
6. verifier 的 `_lane_completion_oracle` 同构且结构性不可满足：它要求 feedback 行 `route_epoch == 1`（`verify_issue22_scenario.py:624`），而第 3368 行及其后 1133 行 `route_epoch` 全为 null → `complete=false`（`webots/acceptance_summary.json:827-843`），直接把 scenario 判 FAIL（`verify_issue22_scenario.py:1007-1008, 1025`）。
7. 归属：第 3365–3367 行以 (a) trace 契约缺口为主，(b) oracle 缺陷同构放大；(c) 只有“收尾死区 + 完成周期满刹车”这一条行为/舒适性问题，不构成未授权越线。

## 1. 复算方法与基线

- `a2_progress.py`（本目录）复原 `_lane_change_is_complete`：起始位姿取首次出现 `active_lane_change_identity` 的行（idx 2587 / 第 2588 行），因为 `_start_lane_change` 用当周期 `state.position`/`state.heading_rad` 建世界路径（`basic_planner.py:638-656`），且 `frozen_world_path_m[0]` 恰为该位姿（实测 |差| = 0.000e+00 m）。
- 参数：`length = 25.0`（`lane_change.py:122` 默认值；`basic_planner.py:228-230` 构造时只覆盖 `minimum_return_gap_m`；`basic_planner.py:656` 抄入 `_lane_change_length_m`），`lateral_tolerance = 1.5`，判据 `progress >= length - 1.5 and lateral_error <= 1.5`（`basic_planner.py:910-929`）。
- 起始位姿 (`-151.749996665183, -87.427111822707`)、起始航向 1.570801111010 rad、冻结路径 26 点、端点 (`-155.250119605350, -62.427128567764`)、弦长 25.2438 m。
- 命令：`python a2_progress.py <trace> 3358 3367`。输出节选：

```
  idx  line     state    phase     t_s   progress  short_by   lat_err complete   lat_off
 3362  3363 EXECUTING   ACTIVE   33.63  23.390439  0.109561  0.001772    False  0.001660
 3363  3364 EXECUTING   ACTIVE   33.64  23.425593  0.074407  0.000425    False  0.000313
 3364  3365 EXECUTING     HOLD   33.65  23.460921  0.039079  0.000884    False -0.000996
 3365  3366 EXECUTING     HOLD   33.66  23.495420  0.004580  0.002159    False -0.002271
 3366  3367      IDLE     IDLE   33.67  23.529006 -0.029006  0.003363     True -0.003476
 3367  3368      IDLE     IDLE   33.68  23.561695 -0.061695  0.004591     True         -
```

（`short_by = 23.5 - progress`，负值即已越过阈值；`lat_off` 为该行 trace 的 `observation_diagnostics.lateral_offset_m`。）

## 2. A2：收尾瞬态根因

### 2.0 真实执行顺序

一个控制周期的顺序是：控制器先 `navigation_planner.pop_completed_change_edge()`（`group2_demo.py:1443-1448`，发生在 `run_autonomy_step` 之前）→ 桥 `plan()` 内先做观测/边身份复核（`navigation_planner_bridge.py:408-436`），失败就把观测置 `None`（437-440）→ 再调 `planner.plan(...)`（439-445）→ 最后 `_finish_active_change` 收尾（446, 321-352）。planner 内部 EXECUTING 分支先判完成、再判 hold（`basic_planner.py:457-479`，完成判定在 462，hold denial 在 475-476）。因此“先完成、后 hold”的顺序成立，第 3365 行的问题不是顺序，而是判定结果。

### 2.1 (a) 第 3365 行为什么没有先判完成

判定确实先执行了（`basic_planner.py:462`），但 `_lane_change_is_complete`（910-929）返回 False：progress = 23.460921 < 23.5，差 39.1 mm；横向误差 0.000884 m，远小于 1.5 m。于是走 else 分支：保留剩余冻结路径（467）、`lane_change_active = True`（469）、执行 hold denial（475-479）。

第 3366 行同样返回 False，但只差 4.6 mm（23.495420），而横向误差 0.002159 仍远在容差内——说明完成判据在收尾段完全由**纵向** progress 决定。到第 3367 行 progress 23.529006 越线、横向 0.003363 合格，判定 True，planner 记 `completed_lane_change_identity` 后 `_clear_lane_change()`（`basic_planner.py:462-464`；清状态见 931-955，身份在 943 清空、状态在 953-955 置 IDLE）。

为什么 3 个周期内会跨过 23.5：车速 3.4–3.5 m/s、周期 0.01 s（trace `simulation_time_s` 33.64→33.67），progress 每周期增加约 35 mm（23.4256→23.4609→23.4954→23.5290），所以 4.6 mm 的缺口只需不到一个周期就能补上，“差一点”的状态只持续 1–2 个周期。这不是随机抖动，而是**判据本身的死区**：

- 观测横向偏移在第 3364 行还是 +0.000313（合法），第 3365 行变为 -0.000996（非法，`lane_change.py:179-181` 要求 left 变更 `lateral_offset_m > 1e-6`）；
- 该符号翻转发生在 progress 23.425593 → 23.460921 之间，而完成阈值是 23.5；
- 因此存在约 0.039–0.074 m 的区间：冻结路径仍要求继续走（progress 未到 23.5），观测门却已经拒绝（符号为负）。按 3.5 m/s 折算约 0.011–0.021 s，即 1–2 个周期，与实测 2 个 HOLD 周期完全吻合。

### 2.2 (b) `lane_change_hold_reason` 为什么写成 observation_missing

- 真实拒绝原因在桥侧产生：`_observation_matches_edge` 调用 `lane_change_planner.denial_reason`，把返回值写入 `last_lane_change_gate_reason`（`navigation_planner_bridge.py:247-256`），本例即 `observation_lateral_sign_invalid`（`lane_change.py:179-181`）。
- 桥随后只保留布尔结果：`if not valid_observation: lane_change_observation = None`（`navigation_planner_bridge.py:437-438`），再以三参数形式调 `self.planner.plan(vehicle_state, perception, None)`（439-440），**没有把拒绝原因传下去**。
- planner 侧 `_lane_change_hold_denial(observation=None)` 第一行就返回 `"observation_missing"`（`basic_planner.py:744-745`），根本走不到 `denial_reason`（746-748）。因此 `lane_change_hold_reason` 记录的是“观测没传进来”，而不是“观测被拒”。
- 该值还会被锁存：`_update_lane_change_hold` 只在 HOLD 首周期写 `_lane_change_hold_reason`（`basic_planner.py:787-789`），所以第 3366 行仍显示 `observation_missing`，即使这一周期同样收到 `None`。
- 记录器把两条链路各写各的：`lane_change_hold_reason` 来自 planner 生命周期（`group2_demo.py:292-298`），`final_gate_reason` 来自桥 gate（`group2_demo.py:288-289`，取值逻辑 205-214），二者没有任何一致性校验。

补充一个同源缺口：第 3367 行（完成周期）的 `final_gate_reason` 被 `_finish_active_change` 覆盖为 `change_completed_progress_feedback_pending`（`navigation_planner_bridge.py:347`，随后 449 落账），而该周期观测的 `lateral_offset_m = -0.003476` 说明它同样会被符号规则拒绝——真实拒绝原因在这一行被完成簿记**抹掉**了。

### 2.3 (c) 第 3367 行为什么出现 emergency_stop 满刹车

- planner 在该周期判定完成，返回的路径本身**不是**紧急停车：`lane_change_hold` 为 False，`emergency_stop` 由 `lane_change_hold or not waypoints or perception_is_stale` 决定（`basic_planner.py:619-626`），trace 里 `speed_limit_sources.lane_change_hold = false` 可证。
- 满刹车来自桥的收尾：`_finish_active_change` 发现 planner 状态 IDLE 且 `completed == expected`（`navigation_planner_bridge.py:336-337`），先把完成写成 `_completed_change_feedback`（340-341）、清空授权边（342-344），再 `return self._empty_path(path.timestamp)`（348）。`_empty_path` 生成 `waypoints=()`、`target_speed_mps=0.0`、`emergency_stop=True`（259-264），控制器因此 `brake=1.0`。注释说明这是“不在首次报告完成的同一周期释放下一条边”（338-339），即故意的一个刹车周期。
- 时间位置：写反馈在周期 N（第 3367 行），而 `pop_completed_change_edge()` 在周期 N+1 的开头才取走（`group2_demo.py:1443-1448`，桥侧 81-85），所以 trace 里 `completion_feedback` 出现在第 3368 行、且那一行的 gate 已无 lane-change 边（`edge_key=null`）。也就是说：**刹车行没有反馈，反馈行没有身份，身份行没有刹车**，三件事被拆到两行。
- 该行 `planned_local_path_m = []` 是 `_empty_path` 的直接指纹，与第 3365/3366 行的 3 点剩余路径（`_remaining_lane_change_path`，`basic_planner.py:894-908`）形成对照。

### 2.4 三个周期的时序与量化影响

```
周期  行    桥 gate 给出的原因                      planner 判定            桥收尾                          该行 trace
N-1  3365  observation_lateral_sign_invalid→None   EXECUTING / 完成 False  _finish_active_change 原样返回   HOLD、target 0、brake 1.0、feedback null、路径 3 点
N    3367  （被完成簿记覆盖为 change_completed_…）  EXECUTING / 完成 True   状态 IDLE 且 completed==expected → _empty_path   gate denied、路径 []、target 0、brake 1.0
N+1  3368  no_lane_change_edge_in_local_horizon    IDLE / 普通巡航          不进入 active 分支               feedback 出现、身份 null、target 1.0、brake 0.8
```

- 实测减速度：`ego_speed_mps` 33.65→33.68 依次 3.5353 → 3.4526 → 3.3614 → 3.2725，每 0.01 s 掉约 0.083–0.091 m/s，等效 8.3–9.1 m/s²，且第 3368 行（brake 0.8）仍在同一量级。也就是说第 3367 行的 `_empty_path` 并没有额外制造一次冲击，真正被它改变的是**记录语义**：该行被 analyzer 计为 `denied`/hold（`analyze_lane_change_trace.py:501`），并让 `completion_feedback` 推迟一行出现。
- 因此 (c) 的物理影响有限（0.03 s、约 0.09 m 行程、速度 3.54→3.36 m/s），但审计影响明显：一个“已完成”的周期在 trace 里长得像“被拒绝”。
- “完成时刻”的定义三方不一致：planner 认为完成发生在周期 N（`basic_planner.py:462-464`），桥认为必须在 N+1 才消费（`navigation_planner_bridge.py:338-341` + `group2_demo.py:1443-1448`），trace 则把反馈写在 N+1 的行上。三方没有共同的完成时刻定义，这正是后面 A3 全部误判的根。

## 3. A3：逐行 oracle 归属（第 3365–3369 行）

### 3.0 analyzer 的完成证据链与 `completed_identities`

- `completed_identities = set()`（`analyze_lane_change_trace.py:336`）；每行先算 `completed_here = bool(identity and _feedback_matches(row, identity))`（359），只有 `completed_here and identity` 才加入集合（489-490）。
- `_feedback_matches`（190-194）要求该行**自己的** `completion_feedback` 字典里 `route_epoch`/`edge_key` 与身份一致；而 `identity` 来自该行 gate 的 `route_epoch`+`edge_key`（342-345，`_identity` 182-187 要求 epoch 为 int 且 edge_key 非空）。
- 于是形成互斥：第 3367 行有身份、`completion_feedback=null`；第 3368 行有反馈、`route_epoch/edge_key=null`（`_identity` 返回 None）。两行单独都不满足 `completed_here`，集合恒为空。
- 后果一：`phase_allows_crossing`（368-374）在第 3367 行为 False（`planner_state` 已是 IDLE，`completed_here` False，身份不在集合里）→ 触发 `unauthorized_body_crossing`（375-383）。
- 后果二：逐身份事件循环（512-529）永远不会追加 `completed` 事件，`phase_order_valid` 因“没有 completed 事件”而恒为 true（`summary.json:14113`）；事件表以 3 个 `hold` 结束（`summary.json:14097-14111`）。

### 3.1 逐行对照

| 行（idx） | trace 实际 | analyzer 期望/结果 | verifier 期望/结果 | 归类 |
| --- | --- | --- | --- | --- |
| 3365（3364） | EXECUTING/HOLD，gate denied `observation_lateral_sign_invalid`，hold_reason `observation_missing`，target 0、brake 1.0、路径 3 点 | 身份齐全、EXECUTING 且 active 身份一致 → 不报 `executing_without_matching_active_identity`；EXECUTING 行 `phase_allows_crossing` 为真 → 越线放行；emergency_stop 三项合规（388-400）。结果：无 invariant | 只认 `final_gate_reason == planner_accepted_exact_edge` 的接受行（614-618）与 feedback 行（619-629），此行两者都不是。结果：不参与 | (a) 主因（reason 误标）；无 (c) |
| 3366（3365） | 同上，hold_elapsed 0.01 s，progress 只差 4.6 mm | 同上；计入 `held`（501）与 `lifecycle_hold_count`（568-571，实测 2） | 不参与 | (a) 主因；无 (c) |
| 3367（3366） | IDLE，身份仍在（route_epoch 1 + edge_key），`change_completed_progress_feedback_pending`，emergency_stop、target 0、brake 1.0，`completion_feedback=null` | 有身份 + 车身越线（margin -2.7449）+ 无完成证据 → `unauthorized_body_crossing`（365-383） | 不是接受行、也不是 feedback 行；`final_gate_reason` 不匹配 `planner_accepted_exact_edge` | (a)+(b) 误报；无真实越线 |
| 3368（3367） | `completion_feedback={route_epoch:1, edge_key:...}`，route_epoch/edge_key 均 null，IDLE，target 1.0、brake 0.8、emergency_stop false | 身份 None → 不进 `by_identity`；`completion_feedback_identity_mismatch`（474-479）因 `identity` 为 None 被跳过；无 completed 事件 | `feedback_rows` 要求 `route_epoch == 1`（624）→ 0 行；`post_feedback_trace_rows=0`（635） | (a) 主因；(b) 检查空转 |
| 3369（3368） | 同上（无反馈），`curvature_mps=1.0` 导致 target 1.0 的到点慢速巡航 | 无身份、无反馈 → 所有身份类判据跳过 | 稳定窗要求 `route_epoch == 1`（663）→ 该行被清零，窗口无法累积 | (a) 主因（完成后的行不带路线身份） |

### 3.2 第 3367 行为什么被判 `unauthorized_body_crossing`（margin -2.7449 m）

推导链（全部可在代码里定位）：

1. 该行 `from_lane_id=G_V_B_2_3:F0`、`to_lane_id=G_V_B_2_3:F1` 非空，`_boundary_clearance` 可算（`analyze_lane_change_trace.py:289-312`），得到车身最近角点到 source/target 中心线中点的有符号距离 -2.7449 m（负值表示已越过分界线）。
2. `was_authorized` 为真（存在 1 个 accepted 行，`acceptance_summary.json:831`；集合填充见 480-488），`epoch_is_current` 也为真（369）。
3. 但 `phase_allows_crossing`（370-373）三项全假：`planner_state` 是 IDLE（不是 EXECUTING）、`completed_here` 为 False、身份不在 `completed_identities`。
4. 于是 `not (was_authorized and epoch_is_current and phase_allows_crossing)` 成立 → 追加 invariant（374-383），`acceptance_condition=unauthorized_body_crossing`（382）。

数值自洽性（不依赖地图文件）：该行 `ego_source_left_offset_m = 3.5034759627712333`，即自 source 中心线左移 3.5035 m，而车道间距 3.5 m → 车身中心已越过目标中心线约 3.5 mm；加上半宽 0.865 m 与 3.6775 m 前悬在 0.0217 rad 航向误差下的横向投影（约 0.08 m），最前角点约在分界线外 2.7 m，与 -2.7449 一致（足迹模型见 `analyze_lane_change_trace.py:14-18`）。

结论：这是**标签错误**而非越线。该边此前被接受、车身在 EXECUTING 阶段已完成跨越（第 3365/3366 行 `planner_state=EXECUTING`，同样越线却因 `phase_allows_crossing` 第一条而被放行），完成动作只是发生在“桥尚未把完成写成 trace 字段”的那一行。

### 3.3 verifier 侧：`complete=false` 是结构性的

- `feedback_rows` 需要 `completion_feedback` 命中、`edge_key in (None, required_key)`、且 `row["route_epoch"] == route_epoch`（`verify_issue22_scenario.py:619-626`）。第 3368 行前两项都满足，唯独 `route_epoch` 是 null（记录器只从 gate 取该字段，`group2_demo.py:223-224`，而该周期 gate 是 `{'reason': 'no_lane_change_edge_in_local_horizon'}`，`navigation_planner_bridge.py:479`）。
- 因此 `feedback_rows` 为空 → `feedback_index = len(trace)`（629）→ `post_feedback_rows` 为空（643）→ `stable_span = 0`（676-677）→ `complete = False`（694-696）。实测与 `acceptance_summary.json:833-842` 完全一致（feedback 行 0、post-feedback 行 0、complete false）。
- 即使只修好 feedback 行的 epoch：稳定窗还要求每一行 `row.route_epoch == 1`（663），而第 3368 行起 1133 行的 `route_epoch` 全为 null（trace 实测），窗口仍会每行被清零。也就是说 `_lane_completion_oracle` 在当前 trace 契约下**不可能 PASS**，而它直接决定 `scenario_ok`（1007-1008）与最终 `status`（1025）。

### 3.4 每行“若修 (a) / 若修 (b)”

- 第 3365/3366 行：**(a)** 让桥把拒绝原因传给 planner（或在 trace 里并列记录 `gate_denial_reason`），`lane_change_hold_reason` 会变成 `observation_lateral_sign_invalid`，analyzer 可新增“hold_reason 必须与 final_gate_reason 相容”的强校验；**(b)** 若只改 oracle 增加该一致性校验，这两行今天会立刻变成 violation——所以 (b) 先行只会把问题换个地方爆，不能替代 (a)。两者都不改变控制行为（这两行本来就 fail-closed）。
- 第 3367 行：**(a)** 在完成周期记录 `completed_lane_change_identity`（`basic_planner.py:463` 已赋值且 `_clear_lane_change` 不清它，931-955）后，analyzer 可在同一行看到“完成发生在这里”，误报消除；但 `_feedback_matches`/集合填充逻辑仍需 (b) 配合，否则新字段无人读取。**(b)** 只改 oracle（从 `completion_feedback` 自带的 epoch/edge 补 `completed_identities`）也能消除误报，但必须做**前置扫描**：单遍走到第 3367 行时，证据还在第 3368 行（未来）。而且 (b) 单独做会让“完成声明”变成唯一依据，削弱 `was_authorized` 的约束，因此只允许与 (a) 一起落地。
- 第 3368 行：**(a)** 让记录器在该行保留路线身份（例如从 `instruction.route_epoch` 取，或在 `completion_feedback` 旁再写 `completion_route_epoch/edge_key`），analyzer 的 `completed` 事件与 verifier 的 `feedback_rows` 同时恢复；这也让 474-479 的 mismatch 检查不再空转。**(b)** 只放宽 verifier 的 `route_epoch` 比较会丢掉“跨 epoch 拼证据”的防护（见 §5 负对照 N5），不能作为默认答案。
- 第 3369 行：**(a)** 若每行都带导航 epoch（哪怕没有 lane-change 边），verifier 的稳定窗（663）与 analyzer 的 epoch 连续性（350-357）都能工作；**(b)** 允许“已证实完成之后 `route_epoch` 可为 None”也能过，但必须补一条“feedback 之后出现不同 epoch 必须判失败”的负对照，否则路线被替换时会静默放行。

### 3.5 顺带发现的三处 oracle 盲点（(b) 类，独立于本例）

- **越线检查在完成后静默停止**：`_boundary_clearance` 需要 `from_lane_id`/`to_lane_id`（`analyze_lane_change_trace.py:290-295`），而这两个字段只来自 lane-change 观测诊断（`group2_demo.py:258-259`）。第 3368 行起 1133 行两者全为 null，于是车身净距采样在“车最深地待在目标道”的时刻之后完全停止。全程最小值 -2.8398 m（`summary.json:14126`）比第 3367 行的 -2.7449 m 更负，而第 3367 行是最后一个可算净距的行，故该最小值必然出现在第 3367 行**之前**的某行，且未触发 invariant——只可能是 `planner_state == "EXECUTING"` 且此前已被接受授权（`was_authorized` 为真）的行，因为任何其他状态都会让 370-374 的合取为假。也就是说：全程“最深的越线”发生在被放行的 EXECUTING 周期，唯一被报的反而是更浅的完成周期。
- **`completion_feedback_identity_mismatch` 空转**（474-479）：条件要求 `identity` 非空，而唯一携带反馈的第 3368 行 `identity` 恰为 None，所以这条检查在本例中一次也没有真正比较过。
- **事件表的 `recovered` 重复**：`prior_hold` 在 512-527 从未复位，任何 hold 之后的每个 `maintained` 行都会再追加一次 `recovered`；`summary.json:14092-14096` 可见连续多行 `recovered`。它不影响 `status`（`lifecycle_recovery_count` 由 568-571 的另一套计数得出，本例为 0），但会污染事件审计。

## 4. 建议的最小修复面

| # | 文件:行号 | 改动 | 理由 |
| --- | --- | --- | --- |
| A1 | `examples/webots_demo/controllers/group2_demo/group2_demo.py:298-301, 1511-1521` | 在 trace 行里新增 `completed_lane_change_identity`（取 `planner.completed_lane_change_identity`） | 完成证据必须落在**发生完成的那一行**，而不是下一行；该属性在 `basic_planner.py:382` 复位、`463` 赋值、`931-955` 不清除，可直接读 |
| A2 | `group2_demo.py:223-235, 290` | 身份字段回退：gate 是 dict 但没有 edge 字段时，回退到 `instruction.route_epoch`（现在 `isinstance(gate, dict)` 恒真，`observation_diagnostics` 回退分支是死代码） | 让第 3368 行及完成后的行带路线 epoch，解除 verifier 的结构性不可满足 |
| A3 | `examples/webots_demo/controllers/group2_demo/navigation_planner_bridge.py:437-445` + `src/group2_autonomy/planning/basic_planner.py:741-745` | 桥把 `last_lane_change_gate_reason` 作为显式参数传下去（或在 planner 上暂存），`_lane_change_hold_denial` 优先采用它而不是直接返回 `observation_missing` | 消除 `lane_change_hold_reason` 与 `final_gate_reason` 的语义分裂；两行 trace 现在互相矛盾 |
| A4 | `basic_planner.py:741-763`（仅 EXECUTING/HOLD 路径） | 对 `observation_lateral_sign_invalid`：当车身已越过分界线（复用 `_lane_change_abortable` 的物理判据，814-820）时，用 `replace(observation, lateral_offset_m=带符号绝对值)` 重跑 `denial_reason`，其余检查（时间戳/车道对/几何/边界/间距，`lane_change.py:154-198`）一律保留 | 收尾死区的直接修复；不清空、不弱化这条门在**请求发起**时的作用（发起路径在 `basic_planner.py:514-524`，不经此分支），也不放松任何 clearance 判据 |
| A5（可选） | `navigation_planner_bridge.py:348` | 完成周期改为返回 planner 路径并把 `target_speed_mps` 置 0（保留“不同周期释放下一条边”的性质），而不是 `_empty_path` | 消除一次无谓的 `emergency_stop` 满刹车；但若 A4 生效，完成会在符号翻转前发生，本条优先级下降 |
| B1 | `examples/webots_demo/tools/analyze_lane_change_trace.py:190-194, 358-359, 489-490` | `_feedback_matches` 允许从 `completion_feedback` 自身或 `completed_lane_change_identity` 取身份；`completed_identities` 用**前置扫描**填充，并把“该身份此前出现过 accepted 行”作为加入条件 | 让完成证据可以跨相邻行，但不放弃授权前置条件 |
| B2 | `analyze_lane_change_trace.py:370-374` | `phase_allows_crossing` 增加“`final_gate_result != 'denied'`”条件 | 这是**收紧**：现在任何 EXECUTING 行都算放行，包括第 3365/3366 行这种 gate 已拒、仅靠冻结路径继续跨越的行 |
| B3 | `analyze_lane_change_trace.py:474-479` | `completion_feedback_identity_mismatch` 在 `identity is None` 时改为“无法核对”并显式记录，而不是静默跳过 | 当前该检查在唯一带反馈的行上完全空转 |
| B4 | `examples/webots_demo/tools/verify_issue22_scenario.py:619-629` | `feedback_rows` 接受 A1 的新字段，或接受 `completion_feedback.route_epoch` 与 `config` 要求一致的任何行（保留 `edge_key in (None, required_key)`） | 解除 0 行的死结，且仍要求接受行存在（614-618 不动） |
| B5 | `verify_issue22_scenario.py:662-665` | 稳定窗的 epoch 判据改为：`route_epoch in (None, required)`，且 feedback 之后一旦出现**不同**的非空 epoch 立即清零 | 兼容“完成后不再带路线身份”的现实，同时保留跨 epoch 防护 |

落地顺序建议（每一步都能单独验证，避免“先放宽再补证据”）：

1. 先做 A1/A2（纯记录面）：新字段进 trace，重跑同一条 trace 的回放分析即可看到第 3367 行不再误报、第 3368 行开始具备身份；此步不改控制行为。
2. 再做 A3（记录面语义）：`lane_change_hold_reason` 与 `final_gate_reason` 对齐；此步只影响 trace 文本，可用同一份 trace 做字段级 diff。
3. 然后做 A4（控制面）：收尾死区消失后，第 3365/3366 行的 HOLD 应不再出现，完成应在符号翻转前发生；需要新跑一次 Webots 才能验证，且必须同时检查 N1–N6。
4. 最后做 B1–B5（oracle 侧）：必须与 A 系列同一提交落地，且 B2 是收紧项，不能单独回退。
5. A5 属于可选项，只有在 A4 生效后仍观察到多余满刹车时才做。

## 5. 负对照（必须保留，否则修复等于放水）

- **N1 真未授权越线仍要被抓**：构造一行“车身越线 + IDLE + 无 `completion_feedback` + 无 `completed_lane_change_identity` + 此前无 accepted 行”，必须仍报 `unauthorized_body_crossing`（保证 B1 没有把 `was_authorized` 变成可选项）。
- **N2 假完成声明**：`completion_feedback` 指向从未 accepted / 从未 EXECUTING 的身份，不得进入 `completed_identities`（B1 的前置条件）。
- **N3 epoch 不匹配**：feedback 的 `route_epoch` 与要求值不同（例如 2），verifier `feedback_rows` 必须拒绝（B4 不得退化为“任何 feedback 都收”）。
- **N4 发起期的符号门**：`change_side=left`、`lateral_offset_m=-1e-3` 且不在已授权执行中的请求，必须仍返回 `observation_lateral_sign_invalid`（`lane_change.py:179-181` 不改）。
- **N5 中途换线**：feedback 之后出现 `route_epoch=2` 的任意行，稳定窗必须清零、`complete=false`（B5 的边界）。
- **N6 满刹车不变量**：任何 `emergency_stop` 行仍须 `target_speed_mps == 0`、`throttle == 0`、`brake >= 0.99`（`analyze_lane_change_trace.py:388-400`）。
- **禁止**：把 `phase_allows_crossing` 放宽成 `planner_state != "EXECUTING"`；删除 `was_authorized`/`epoch_is_current` 合取（374）；把 `unauthorized_body_crossing` 降级为 warning；verifier 去掉 `accepted_rows` 或 `acceptance_precedes_completion_feedback`（683, 694-696）；整段删掉 `feedback_rows` 的 epoch 比较。以上任一都会让“真未授权越线”漏检，等同于放宽 oracle，不能作为默认答案。

## 6. 未确认项

- `summary.json:14126` 的全程最小车身净距 -2.8398 m 的具体行号：analyzer 不记录该行，**行号未确认**；但其归属类别可确定（必为第 3367 行之前的 EXECUTING 行，理由见 §3.5），触发 invariant 的行则是第 3367 行、-2.7449 m。
- 第 3368 行之后 `target_speed_mps = 1.0` 的规则来源（trace `speed_limit_sources.curvature_mps` 为 1.0）未逐条追溯；本文只按 trace 字段陈述现象，**未确认**其上游常量。
- 本轮为只读分析，未运行 pytest / ruff / Webots，未修改任何源码、测试或 git 状态；本目录只新增 `a2_progress.py` 与本文件。
