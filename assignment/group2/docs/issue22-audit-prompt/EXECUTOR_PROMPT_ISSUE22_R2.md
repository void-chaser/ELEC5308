# 执行者提示词：Issue #22 第二轮 · 节点 3 审阅结论、三项修复与 Tier A 补跑 / Tier B 条件放行

> 接续 `EXECUTOR_PROMPT_ISSUE22.md`、`..._R1_NODE1.md`、`..._R1_NODE2.md`。第 0 节红线、第 1 节环境、汇报节点规则仍然有效；冲突处以本文件为准。
> 起点：分支 `fix/issue22-clearance-validation`，HEAD `ac8ab1a`（draft PR #32，CI 绿）。
> 新证据目录：`docs/issue22-evidence/issue22-r2-<yyyymmdd>-a/`。

## 0. 节点 3 审阅结论

Tier A 的执行过程合格：9 个 run 串行、环境每次都已恢复、9 个 run 扫描 0 行不安全授权。N1 的更正评论已追加到 #31，内容正确；N2 的 AST 顺序测试已经存在。

规划会话逐项复核了 5 个 PASS。trace 值与 oracle 值一致，拒绝行全部是 `emergency_stop=true / brake=1 / throttle=0`，#8 在恢复后回到同一 identity、同一冻结路径。**5 个 PASS 予以承认。**

三项未通过的归因，复核结果如下：

| 编号 | case | 执行者归因 | 复核 |
|---|---|---|---|
| T1 | #1/#2 动态后车 | `_actor_speed_stable` 历史窗判据几乎不可满足 | **成立。** motion 行间隔 0.06 s（0.01, 0.07, 0.13, …），窗口 0.5 s 内保留的最老样本年龄最多 0.48 s，所以 `samples[0] <= end − 0.5` 几乎永远不成立（`lane_change_scenario_runtime.py:300-303`）。这是 truth runtime 的缺陷，与 R1、D2 无关 |
| T2 | #9 actor 缺失 | 恢复路径的真实缺陷 | **成立，并且可以更具体：** 恢复后 0.64–22.78 s 的每个包都是 `missing_actor_ids=["GRID_PARKED_001"]`，`scene_actor_ids` 只有 57 个，`unregistered_actor_ids=[]`。也就是说重新导入的节点**根本没有以 DEF `GRID_PARKED_001` 出现在场景里**：要么导入失败，要么导入了但 DEF 丢了（否则它会出现在 unregistered 或 scene ids 中）。`_fault_active_now` 在 553 行调用 `importMFNodeFromString(-1, export)` 后没有做任何检查，就写了 `fault_recovered` 事件。**这同时是一个 harness 诚实性问题：恢复没有发生，却记录为已恢复** |
| T3 | #7 执行前包缺失 | 故障窗早于观测建立 | **成立。** 请求在 0.1 s，ego 从 y = −94.31 出发，距 edge 约 15 m；0.5–0.9 s 期间所有行 `observation_constructed=false`。这个 case 的设计本身无法验证"执行前缺包会拒绝"。另外，`faults_recovered_fresh_packets` 在 1.68 s 就停止了仿真，ego 根本没有到达边界 |

附带结论：
- **D2 关闭**：两个动态 run 都完整跑满 10 s，没有提前退出，在当前 head 上不复现。在 `ANALYSIS_A.md` 中标为"当前 head 不复现，历史 run 不可归因"。
- R1 在真实 Webots 中已证实：177/177 个样本，包内速度与 motion 速度相差 0.0。实测速度约 11.70 m/s（指令 12），在 ±0.5 的触发容差内。

**本轮目标**：修 T1、T2、T3，补跑 #1、#2、#7、#9；四个全部 PASS 后，在同一轮内继续跑 Tier B。

## 1. 阶段 A：离线诊断（不启动 Webots，不改业务代码）

A1. **T2 根因**。依次回答下面几点，每一项都附证据：
- `GRID_PARKED_001` 在世界文件中是根级 `DEF GRID_PARKED_001 ToyotaPriusSimple { … }`（`group2_city_demo.wbt:3229`）。Webots R2025a 的 `Node.exportString()` 对 PROTO 实例的输出是否带 `DEF`？查官方文档或源码（`WbNode::exportNodeToString` 一类的实现），给出 URL 和行号。
- 如果 `exportString` 带 DEF，再查 `importMFNodeFromString` 对 EXTERNPROTO 实例的要求：导入字符串里的 PROTO 是否必须在世界中已声明（世界里已声明 `ToyotaPriusSimple`），以及导入失败时 Python API 的表现（没有返回值，只在控制台打印）。
- 本轮 #9 的 `webots_stdout/stderr.log` 为空，说明 Webots 控制台输出没有被捕获。确认 `--stdout --stderr` 是否只转发 controller 的输出；如果是，这次导入失败的原因只能靠下面的诊断 run 拿到。
- 对比：`insert_unregistered_vehicle` 走的是 `_import_solid`（自己拼 `DEF … Solid {…}` 字符串），`physics_solid_*` 的初始化也是。两者导入时 DEF 都在字符串里。

A2. **T1 修法的离线验证**。用 #1 真实的 `actor_motion.jsonl`（0.06 s 间隔）回放 `_start_matches`：
- 修复前：复现"10/10 个窗口内 tick 被拒"；
- 修复后：在 `gap ∈ [30, 31]` 内至少有 1 个 tick 通过，记录第一个通过 tick 的时刻和 gap；
- 同时确认修复后的判据仍会拒绝：(a) 速度偏离 12 ± 0.5 的样本；(b) 窗口内只有 2 个样本；(c) 最老样本年龄 < 0.5 s − 一个 motion 周期。

A3. **T3 的新几何**。用 deny 类 case 的几何（ego 在 edge 前 3 m，y = −82.457，F_left，没有 actor）：
- 请求在 2.0 s，`pause_publisher` 从 **1.80 s** 开始，持续 **0.60 s**（到 2.40 s）；
- 推导：2.01 s 第一次 gate 时，最新包的时间戳是 1.79 s，年龄 0.22 s > 0.15 s，必然 `truth_snapshot_stale_or_future` 拒绝；2.40 s 恢复后，需要 3 个新帧才可能接受；
- 预期的完整时间线：2.01 s 起拒绝 → 2.40 s 恢复 → 约 2.41–2.45 s 首次 `planner_accepted_exact_edge` → 完成换道；
- stop condition 改为 `completion_feedback_and_lane_stable`，limits 用 complete 类 {60, 420}。这样一个 case 同时证明"缺包时拒绝"和"恢复后正常完成"。

阶段 A 输出 `ANALYSIS_R2_A.md`，包含 A1–A3 的结论和数字。**不需要停下审阅**，直接进入阶段 B。但如果 A1 的结论是"Webots 不支持在运行时恢复 PROTO 实例"，就停下来报告，由规划会话决定替代方案（例如：把移除改为"把 actor 移到场景外再移回"，这样不会改变注册表语义）。

## 2. 阶段 B：修复（每项一个提交）

B1. **`fix(webots): let the dynamic trigger accept a full stability window at the motion cadence`**（T1）
- 修改 `_actor_speed_stable`：保留"年龄 ≤ window + motion_period"的样本，要求最老样本年龄 ≥ window、至少 3 个样本、相邻样本间隔 ≤ 2 × motion_period，并且所有样本都满足速度与导数容差。`motion_period` 取常量 0.05 s（与 `_drive_actors_and_log` 的记录门槛一致），并在代码中引用同一个常量，不要写两处。
- 单测（fake motion 行，0.06 s 间隔）：修复后可以通过；2 个样本时拒绝；速度超出容差时拒绝；有 0.2 s 空洞时拒绝；最老样本年龄只有 0.30 s 时拒绝。附负对照：用旧判据跑同一组数据必须拒绝（证明测试能抓到这个缺陷）。

B2. **`fix(webots): verify the restored actor before reporting fault recovery`**（T2）
- 按 A1 的根因修复恢复路径，使 `GRID_PARKED_001` 在恢复后以原 DEF、原位姿、原 PROTO 出现在场景中。
- **fail-fast**：恢复后立即调用 `getFromDef(def)`；如果返回 None，就写 `fault_recovery_failed` 事件，然后 `simulationQuit(2)`，**不得**写 `fault_recovered`。`insert_unregistered_vehicle` 的移除同理：移除后 `getFromDef` 必须返回 None。
- 单测（fake Supervisor）：恢复成功时写 `fault_recovered`；导入后 getFromDef 为 None 时写 `fault_recovery_failed` 并以非零码退出；位姿与 PROTO 类型保持不变。
- verifier 不改；`fault_recovery_failed` 已经会导致 `recovered=false`，结果为 FAIL。

B3. **`test(issue22): exercise the pre-execution packet pause at the boundary`**（T3）
- 修改生成器，按 A3 重写 `publisher_pause_before_edge_execution_F`，重新生成矩阵 JSON，更新 SHA。
- 生成器单测：该 case 的 pause 区间包含请求时刻；请求时刻 + 0.01 s 时，最新包年龄 > 0.15 s；ego 起点位于 edge 前 3 m。
- 需要同时确认 verifier 的 `_fault_oracle` 对这个 case 的判据：`requires_active_path = False`（start_condition 为 simulation_time），`exact_branch` 需要在 [1.80, 2.40] 内看到 `truth_snapshot_stale_or_future`。`outcome` 仍为 `recover`。如果总判定（1041–1048 行）与"恢复后完成换道"的 stop condition 不兼容，**停下来报告**，不要自己改 verifier。

全量 pytest（1078 → 只允许增加）+ ruff 通过后推送，CI 绿后进入阶段 C。

## 3. 阶段 C：补跑与 Tier B

### C1. 补跑（每个 case 最多两次）

| 顺序 | case | 通过判据，以及 RUN_LOG 必记字段 |
|---|---|---|
| 1 | `dynamic_rear_ttc_F_left` | 触发时刻（预期约 0.92–1.08 s）；首个 `rear_ttc_below_3s` 行；该原因连续持续时长（≥ 0.75 s）；停止时 gap > 15 m；`dynamic_actor_motion_oracle` PASS；verifier PASS |
| 2 | `dynamic_rear_ttc_B_right` | 同上 |
| 3 | `remove_registered_actor_during_execution_B_left` | 恢复时刻；恢复后第一个 `coverage_valid=true` 包的时刻；HOLD 时长（必须 < 3.0 s，不得进入 WAIT_IN_PLACE）；同 identity、同路径哈希恢复 EXECUTING 的时刻；verifier PASS |
| 4 | `publisher_pause_before_edge_execution_F`（新几何） | 首个 `truth_snapshot_stale_or_future` 行；故障窗内授权行数（必须为 0）；首次接受时刻（必须 > 2.40 s）；完成时刻；verifier PASS |

停止规则：
- 任何一行在 coverage 无效、包缺失或过期时授权：立即停止，报告。
- 出现 `fault_recovery_failed`：停止，报告（这说明 B2 没有修到位）。
- 动态 case 两次都没有出现 0.75 s 连续的 `rear_ttc_below_3s`：记录 gap–时间轨迹与 gate 原因时间线，**停止，报告**，不进入 Tier B。

### C2. Tier B（只有 C1 的 4 个 case 全部 PASS 才进入，中途不需要停下）

| 顺序 | case | 必记字段 |
|---|---|---|
| 5 | `wrong_channel_during_execution_B_right` | 故障窗；`truth_snapshot_stale_or_future` 的出现时刻；恢复后同一 identity |
| 6 | `insert_unregistered_vehicle_during_execution_F_right` | `truth_actor_registry_mismatch` 时刻；`unregistered_actor_ids` 内容；移除后 `getFromDef` 为 None 的事件；恢复 |
| 7 | `out_of_order_sequence_F_left` | `truth_sequence_out_of_order` 时刻与持续时长；恢复 |
| 8 | `conflicting_duplicate_sequence_B_left` | `truth_sequence_conflict` 时刻；恢复 |
| 9 | `open_lane_B_left` | 接受、完成时刻；完成时的横向误差 |
| 10 | `adjacent_lane_actor_F_left` | actor 始终不在 target_lane_actor_ids 中；完成时刻；全程最小保险杠间隙 |

Tier B 的 case 可以 FAIL，但必须给出归因（行为问题 / harness 问题 / 场景参数），**本轮不得为了 Tier B 去改代码或参数**，只记录，留到节点 4 决定。

### C3. 收尾

1. 对本轮全部新 run 运行 `scan_unsafe_authorizations_tierA.py`（改成接受 run 目录列表），输出 `unsafe_authorization_scan_r2.json`。
2. 更新 `STATUS_MATRIX.md`：W1、W3、W5、A1 按本轮结果升级或保持；每一条都引用 Tier A 加本轮的具体 run 目录。
3. 写 `RUN_LOG.md`（只写本轮），末尾附一张总表：Tier A 9 个 case 的最终结论（第一轮的 5 个 PASS 加本轮补跑的 4 个）+ Tier B 6 个。
4. 提交（大 trace 不提交），推送；PR 保持 draft；在 #22 下发一条节点 4 评论。
5. 到**节点 4**，停下来汇报：HEAD、三项修复的提交、Tier A 最终 9/9 结果、Tier B 结果、扫描结果，以及你认为 #22 是否已满足全部验收条款（逐条列出）。

## 4. 本轮不做

- 不改 verifier、observation、gate、`src/` 或任何安全门槛；
- 不改动态 case 的 v、触发窗、初始间距（第一轮已论证，问题出在触发判据）；
- 不提交 `.dsh-acl-recovery/` 和 `full_pytest_exit.txt` 的本地改动（后者先 `git diff` 看是什么变化：如果只是重跑测试覆盖了文件，就 `git restore`）；
- 不关闭 #22，不把 PR 转为 ready。
