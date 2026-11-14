# 执行者提示词：Issue #22 第一轮 · 节点 2 审阅结论与阶段 C（Tier A）放行指令

> 接续 `EXECUTOR_PROMPT_ISSUE22.md` 与 `EXECUTOR_PROMPT_ISSUE22_R1_NODE1.md`。原提示词第 0 节红线、第 1 节环境、第 5 节 Tier A 清单与第 6–8 节仍然有效；冲突处以本文件为准。
> 起点：分支 `fix/issue22-clearance-validation`，HEAD `dd30bb6`（draft PR #32，CI 绿）。

## 0. 审阅结论

阶段 B **通过**。规划会话已逐项复核：
- R1：`after_publish` 位于发包循环之后、`coverage` 打印之前（`lane_change_truth.py` 新增 5 行）；`_drive_actors_and_log` 不再下指令；stationary/parked 不受影响；
- 生成器：37 个 case（4 open、24 traffic、2 dynamic、7 fault），三类 limits 分别为 20×{60,420}、10×{10,120}、7×{30,240}；本地重新生成后 JSON 无 diff；
- 几何：dynamic F/B 的 actor 距车道端 2.5429 m，最坏持续 1.25 s ≥ 1.10 s；adjacent 保险杠间隙 15.6225 m；
- 两个新测试文件 39 passed；PR #32 为 draft，`closingIssuesReferences = []`。

进入 Tier A 之前，先处理下面两项（N1 必做，N2 必做但改动很小）。**本轮仍不进入 Tier B。**

### N1【更正】1284 与 1616 不是同一个 run，你的"更正"本身有误

| run | 墙钟 | timed_out | 相关成功 | not_applicable | 包行数 |
|---|---|---|---|---|---|
| `issue29-round3-20261023-c1/phase4-issue21-deny` | 180.487 s | true | 2817 | **1284** | 4101 |
| `issue29-round4-20261023-d1/phase4-issue21-deny` | 180.451 s | true | 2817 | **1616** | 4432 |

#31 (C) 写的是**第四轮**的 run（"trace_index 4333–4432"、"t ≈ 44.32 s"，对应 d1）。节点 1 引用的 1616 正确；你读的是第三轮 c1。两个 run 的根因相同（都是墙钟超时），所以**结论不变**，错的只是"节点 1 引用有误、以本地为准"这句话，以及 180.487 s / 4101 这组数字的出处。

要做：
1. `ANALYSIS_A.md`（第 33 行证据表、第 321–325 行）与 `STATUS_MATRIX.md` 第 144 行：改为同时列出两个 run，#31 (C) 对应 d1（180.451 s、2817 + 1616、4432 包、4433 行 trace）；删除"节点 1 评审引用有误"的表述。
2. `issue22-r1-20261023-b/COMMENT_31.md`、`NODE2_COMMENT_22.md`：同步修改。
3. GitHub：在 #31 和 #22 下各**追加**一条简短更正评论（不要编辑或删除旧评论），写明：#31 (C) 对应 d1；c1 是同类的第三轮 run；两者都是墙钟超时；节点 1 的 1616 无误。
4. 以后凡是引用 run 数字，都必须写出完整 run 目录路径。

### N2【补测】主循环顺序没有测试保护

`test_lane_change_truth_publish_order.py` 用 `_read_packet_actor` 模拟 `make_snapshot`，测试中手动调用 `after_publish`。如果有人把 `lane_change_truth.py::main` 中的 `runtime.after_publish` 移回 `make_snapshot` 之前，三个测试仍然全部通过。

补一个静态顺序测试：用 `ast` 解析 `lane_change_truth.py`，在 `main()` 的主循环体内断言 `runtime.tick(` < `make_snapshot(` < `emitter.send(` < `runtime.after_publish(`（按源码行号比较），每个调用恰好出现一次。再加负对照：把源码文本中 after_publish 调用挪到 make_snapshot 之前，喂给同一检查函数，必须失败。不得为此改业务代码。

N1 + N2 作为一个提交：`test(issue22): pin the truth publish order; correct the #31 (C) run attribution`。全量 pytest（1076 → 只允许增加）+ ruff 通过后推送，CI 绿再开始阶段 C。

## 1. 阶段 C：Tier A（放行）

### 1.1 通用规则

- 串行，单实例；每个 case 先 `--check-only`，再正式跑；每个 case 最多两次。
- 证据目录：`docs/issue22-evidence/issue22-r1-20261023-c/<case>/`（check-only 放 `<case>-check/`）。
- 每次运行后：确认三个 `runtime.ini` 已恢复、没有 `webots*` 进程残留、`.webots_workstation.lock` 已释放；把命令、HEAD、world/policy/graph/matrix SHA-256（matrix 应为 `ee2f149c…` 或 N2 之后的新值，二者必须一致）、墙钟、仿真时长、退出码、各 oracle 的 status 写进 `RUN_LOG.md`。
- **行为问题优先**：任何一行在 coverage 无效、包缺失或过期、actor 集合不一致时 `final_gate_result ∈ {accepted, maintained}`，立即停止，保存证据，报告。
- 历史 run 一律不计入 Tier A。

### 1.2 运行顺序与每个 case 的必记字段

| 顺序 | case | 通过判据（verifier 之外，你必须在 RUN_LOG 中列出的数字） |
|---|---|---|
| 1 | `dynamic_rear_ttc_F_left` | 触发时刻（预期约 0.92 s）；首个 `rear_ttc_below_3s` 行；该原因连续持续时长（≥ 0.75 s）；停止时 gap（预期 > 15 m）；包内速度与 `actor_motion` 的最大差（≤ 1e-4，验证 R1）；位移差分与 getVelocity 的最大差；`dynamic_actor_motion_oracle` 的相关样本比例 |
| 2 | `dynamic_rear_ttc_B_right` | 同上 |
| 3 | `front_and_rear_far_F_left` | 前车、后车各自的角色与 gap（trace 值 vs oracle 值）；接受时刻；完成时刻；`expected_front_and_rear_ids_observed` |
| 4 | `front_and_rear_far_B_right` | 同上 |
| 5 | `front_gap_below_15_B_right` | 首个拒绝行的 `simulation_time_s / packet_timestamp_s / observation_timestamp_s`；front gap 的 trace 值与 oracle 值 |
| 6 | `rear_gap_below_15_F_right` | 同上（rear） |
| 7 | `publisher_pause_before_edge_execution_F` | fault_started / recovered 时刻；故障期间的授权行数（必须为 0）；恢复后第一行新鲜包的时刻 |
| 8 | `publisher_pause_during_execution_B_left` | EXECUTING 开始时刻；fault 时间窗；HOLD 持续时长；恢复后回到同一 identity、同一冻结路径哈希的时刻 |
| 9 | `remove_registered_actor_during_execution_B_left` | 同 8，另记 `coverage_valid=false` 的行数和 `truth_actor_registry_mismatch` 的出现时刻 |

### 1.3 动态 case 的特殊停点（第 1 个 run）

- 如果在触发前被 Webots 结束（`step() == -1`，没有 stop/limit 事件），**不要重跑，也不要继续跑后面的 case**。保存 `webots_stdout/stderr`、heartbeat、`supervisor_runtime.jsonl`、`controller_startup/*`，停下来报告。这一次的 head 可以归因，D2 要在这一次定论。
- 如果 `dynamic_actor_motion_oracle` 仍为 FAIL，先离线判断是 R1 没修到位（包内速度与 motion 不一致）还是物理问题（速度不在 12 ± 0.75 以内）。属于前者，停下来报告；属于后者，记录数字后继续跑第 2 个 case，不改参数。
- 两次都没有出现 `rear_ttc_below_3s` 连续 0.75 s：记录 gap 随时间的轨迹和 gate 原因的时间线，然后继续跑后面的 case，不在本轮调参数。

### 1.4 收尾

1. 只对本轮 9 个 run 运行 `scan_unsafe_authorizations.py`（加参数或复制一份，不要扫描历史 run），输出 `issue22-r1-20261023-c/unsafe_authorization_scan_tierA.json`。
2. 更新 `STATUS_MATRIX.md`：只有当对应的 Tier A run 全部 PASS 时，才把 W1/W2/W3/W5/A1/A3 升级为"已满足"；没有 PASS 的条款写明卡在哪条判据。
3. `RUN_LOG.md` 末尾附一张 9 行的汇总表：case | verifier status | 关键数字 | run 目录。
4. 提交（大 trace 不提交，只提交摘要与小 JSON），推送；PR 继续保持 draft。
5. 到**节点 3**，停下来汇报：HEAD、9 个 case 的结果表、扫描结果、仍然失败或不确定的项及你的归因、你建议的下一步（是否进入 Tier B）。

## 2. 本轮不做

- Tier B 的 6 个 case；
- 修改 verifier、observation、gate、`src/`，或任何安全门槛；
- 因为结果不理想而调整矩阵参数；如果确有必要，在节点 3 提出，由规划会话决定；
- 关闭 #22，或把 PR 转为 ready。
