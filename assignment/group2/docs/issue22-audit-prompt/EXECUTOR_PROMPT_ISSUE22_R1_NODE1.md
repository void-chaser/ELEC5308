# 执行者提示词：Issue #22 第一轮 · 节点 1 审阅结论与阶段 B/C 放行指令

> 接续 `EXECUTOR_PROMPT_ISSUE22.md`，第 0 节红线、第 1 节环境、第 6–8 节交付与汇报节点仍然有效；本文件与原提示词冲突时以本文件为准。
> 起点：分支 `fix/issue22-clearance-validation`，HEAD `c0277ca`（只含阶段 A 证据）。

## 0. 审阅结论

阶段 A 整体合格。A2（F/B 符号）、A3（D1 推导）、D3 的方向、D6 的结论都已复核，结论成立。下面 R1–R7 是阶段 B 动手前必须吸收的修正，其中 **R1 是新发现的代码缺陷，优先级最高**。

### R1【新缺陷，必须修】动态 actor 的 truth 包速度是"指令值"，不是"实测值"

规划会话用你的 C2-b 证据（`docs/issue22-evidence/runs/c2-dynamic-rear-ttc-stage-commit-20261022-b/`）复算：

| t (s) | 包内 `vy_mps` | 包内位置差分 | `actor_motion` 的 getVelocity |
|---|---|---|---|
| 0.07 | 15.000 | 15.000 | 15.000 |
| 0.17 / 0.22 / 0.32 / 0.52 | **15.000** | **14.753 / 14.720 / 14.700 / 14.708** | 14.70–14.71 |

机制（当前代码与 C2-b 一致，请复核）：
- `lane_change_truth.py:454` 先调 `runtime.tick()`。tick 在 `lane_change_scenario_runtime.py:451-478` 里先用 getVelocity 记录实测值，再在 **474 行 `setVelocity(15)`**；
- 然后 `lane_change_truth.py:459` 的 `make_snapshot` 在 342 行**再次** `getVelocity`，读回的是刚设置的指令值 15.000。而物理实际只有约 14.70 m/s（Solid 盒与地面接触约损失 2%）；
- 后果 1：`_actor_motion_oracle` 要求 motion 行与包内速度差 ≤ 1e-4（`verify_issue22_scenario.py:553-554`）。所以从 t ≥ 0.17 s 起，每个样本都判 "no unique time-aligned packet actor"，C2-b 只有 2/10 个样本相关成功。**无论 D2 的退出问题是否存在，这个 oracle 在当前代码上都过不了。**你在 A4 中漏掉了这一项；
- 后果 2（语义）：truth 包应该发布测量值。现在 observation 和 verifier 用的 closing speed 都是指令值。方向上偏保守，但不符合"truth = 世界实测"的契约。

修法要求（B3，取代原来的"runtime 不动"）：
- 拆成"测量 → 发布 → 下指令"三步：tick 里只测量并记录，`setVelocity` 挪到 snapshot 发出**之后**（例如新增 `runtime.after_publish(sim_time)`，由 `lane_change_truth.py` 在发包循环结束后调用）。这样同一步内，motion 行与包内 actor 读到的是同一个物理测量值；
- fake Supervisor 单测，至少两个：
  1. fake node 的 `setVelocity` 会改变随后的 `getVelocity`，物理衰减模拟为 0.98×。断言修复后包内速度等于 motion 行速度（≤ 1e-6），并且不等于指令值；
  2. 负对照：如果把 setVelocity 放回测量之前，同一测试必须失败。
- `parked_proto` / `physics_solid_stationary` 的行为不得改变（加一个回归断言）。
- 不得为了让 oracle 通过而放宽 1e-4 容差。

### R2 动态 case 的初始间距 45 m 越出了车道图

`G_V_B_2_3:F1` 的 polyline 从 y = −127.0 开始（`group2_city_navigation_waypoints.json`）。ego 在 y = −82.457，后方 45 m 对应 y = −127.457，比车道起点还靠后 0.46 m（落在路口里）。`_project_polyline` 会把 t 夹到 0，站位和 gap 都会失真。B 方向同理：B 车道从 y = −23.0 开始，ego 在 −67.543，45 m 对应 −22.543。

改为 **初始间距 42 m**：F 方向 actor 在 y = −124.457，B 方向在 −25.543，都在车道起点内 2.46 m。触发窗 [30, 31] 不变，触发时刻 (42−31)/12 = 0.917 s。C2-b 显示速度在 t ≈ 0.19 s 后稳定，所以 0.5 s 的稳定历史有约 0.2 s 余量。生成器单测增加断言：每个 actor 的初始投影 t ∈ (0, 1)，且距 polyline 两端 ≥ 2 m。

### R3 D5：结论正确，但 #31 (C) 的归因要更正，verifier 不改

`phase4-issue21-deny` 被 verifier 判 FAIL 的真正原因是 `process.json` 里的 `timed_out: true`、`exit_code: 1`（墙钟 180.45 s，上限 180 s），走到 `verify_issue22_scenario.py:1021-1022` 的分支，**与** `packet_correlation_failures` **无关**；同一个 run 的 `receiver_publisher_correlation.status = PASS`（2817 行相关成功，另有 1616 行 not_applicable），`lane_change_completion_oracle.complete = true`。所以 #31 (C) 实际上是 D4 预算问题。
- 阶段 B **不改 verifier**（取消原计划的 ②），避免改动没有收益的判定代码；
- 在本轮 #22 评论中附一段更正，同步追加到 #31：(C) 的根因是墙钟预算，`sample_count = 0` 只是现象。

### R4 D4 预算：fault 类 15 s 不够

`normal_F_left` 实测：ego 从 y = −94.31 开到首次接受（y = −87.43）用了 4.88 s（21.00 → 25.88 s），EXECUTING 持续 7.8 s；曲率限速使车速只有 1–2.5 m/s（#31）。fault case 从 y = −94.31 / −55.69 出发，大约第 7 s 才进入 EXECUTING。之后还要注入故障（0.2–0.6 s），恢复需要 3 个新帧，再加 0.75 s 稳定窗。15 s 的余量不到 1.5×。
- fault 类改为 **{simulation_time_s: 30, wall_time_s: 240}**，按 `(22 + 30/0.2) × 1.3 = 224` 取整；
- deny 类 {10, 120}、complete 类 {60, 420} 同意。

### R5 D3：方向同意，但间隙必须用真实车体尺寸重算

你用的是"2.2 m 半长 × 2"，但 BmwX5 与 ToyotaPriusSimple 的节点原点都在**后轴**，不在车体中心（#31 第 1 项：ego 前悬 3.6775 m、Prius 车尾 0.70 m）。actor 放在后方时，保险杠间隙 = 中心距 − ego 后悬 − Prius 前悬。请从 PROTO 静态读出这两个值（不要为此启动 Webots），代入重算，并写进生成器单测。只要结果 ≥ 9.4 m，就保留后方 20 m；否则加大到满足为止。`compute_corridor_exit.py` 的 21.84 m 推导也按同样的几何更正一次（只写文档，不改结论）。

### R6 状态矩阵措辞

W5 和 Acceptance A3 目前标为"已满足"，但证据只覆盖健康路径和 F 方向的 deny，故障路径还没有在城市场景跑过。请改成"机制已满足；城市场景故障路径证据待 Tier A"，Tier A 通过后再升级。W1 维持原状。

### R7 证据卫生

- `baseline_pytest.log` 是 UTF-16 LE（文件头 `FF FE`），git 把它当二进制。请转为 UTF-8 无 BOM 后重新提交；之后用 `Out-File -Encoding utf8NoBOM`，或 Python 写文件。
- 十几个一次性 `probe_*.py` / `inspect_*.py` 可以保留，但 `ANALYSIS_A.md` 里每个数字都要能对应到一个脚本 + 一个输出文件。没有被引用的脚本删除。

### 已确认、无需再查

- 动态 case 的 ego 速度窗口 [0, 1] 不构成风险：`front_gap_below_15_F_left` 在请求之后 ego 最大速度为 0.0013 m/s（ego 停在边界前，换道 edge 在前方 3 m）；
- D6 判据与 HOLD/恢复的设计一致，`fault_recovery_oracle` 不改。

## 1. 阶段 B（放行，按此执行）

每个提交只解决一件事，顺序如下：

1. **`fix(webots): publish measured actor velocity in the truth packet`**：按 R1 修改 runtime + truth 主循环，附单测。
2. **`test(issue22): make the dynamic-rear and adjacent cases physically reachable`**：修改 `generate_issue22_city_matrix.py` 后重新生成 JSON：
   - `dynamic_rear_ttc_F_left`：v = 12，`gap_window_m = [30, 31]`，初始间距 42 m（R2），停止条件仍为 `rear_ttc_below_3s` 持续 0.75 s；
   - 新增 `dynamic_rear_ttc_B_right`：参数相同，用 B/right 模板；
   - `adjacent_lane_actor_*`：源车道后方，距离按 R5 计算；
   - limits：deny {10, 120}、complete {60, 420}、fault {30, 240}；
   - 生成器单测：每个 dynamic case 满足 `(gap_window[0] − 15)/v ≥ 0.75 + 2×0.05 + 0.25`；actor 投影在 polyline 内部且距两端 ≥ 2 m；adjacent 的 t=0 保险杠间隙（真实尺寸）> `stop_distance_m` + 1.0；生成的 JSON 与提交的 JSON 字节一致（防止有人手改）。
3. **`docs(issue22): node-1 review corrections`**：按 R3/R5/R6/R7 修正 `STATUS_MATRIX.md`、`ANALYSIS_A.md`，修复编码问题。
4. verifier、observation、gate、`src/`：**都不改**。如果你发现必须改，先停下来报告。

全量 pytest（基线 1069 passed，只允许增加）+ ruff 通过后，推送到 upstream，开 **draft PR**。正文不得出现关闭关键词，用 `gh pr view --json closingIssuesReferences` 确认结果为 `[]`。CI 绿之后到**节点 2**，停下来汇报。节点 2 的汇报还要附：R1 修复前后同一 fake 场景的包内速度与 motion 速度对照表。

## 2. 阶段 C（节点 2 审阅通过后才开始）

Tier A 清单不变（原提示词第 5 节），只改顺序：**先跑 #5 `dynamic_rear_ttc_F_left`**。它同时验证 R1、R2、D2，是本轮风险最大的一项。
- 如果它仍在触发前被 Webots 结束（`step() == −1`、没有 stop/limit 事件），**不要重跑**。保存 `webots_stdout/stderr`、heartbeat 和 `supervisor_runtime.jsonl`，然后停下来报告。这时的 head 已经可以归因；
- 如果 PASS，或者是可解释的 FAIL，就按顺序跑完其余 8 个，每个最多两次。

每个 run 在 `RUN_LOG.md` 增加两项：
- 动态 case：触发时刻、首个 `rear_ttc_below_3s` 行时刻、`rear_ttc_below_3s` 连续持续时长、停止时的 gap；包内速度与位移差分的最大偏差（验证 R1）；
- fault case：EXECUTING 开始时刻、fault_started / fault_recovered 时刻、HOLD 持续时长、恢复后同一 identity 回到 EXECUTING 的时刻。

Tier A 全部跑完后，用 `scan_unsafe_authorizations.py` 只扫描本轮新 run，生成 `unsafe_authorization_scan_tierA.json`，然后到**节点 3**，停下来汇报。

## 3. 本轮不做

- 不跑 Tier B，留到下一轮；
- 不碰曲率限速、相机测距、雷达（#31）；
- 不处理 #23 / #24 的条款；
- 不关闭 #22，也不把 PR 转为 ready。
