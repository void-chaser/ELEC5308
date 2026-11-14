# 执行者提示词：Issue #22 目标车道前后净空在 Webots 城市场景中的验证（第一轮：复核 + 修复 + 验收）

> 交给执行者 AI 的完整任务说明。父 issue：#20；相关：#21（已关闭）、#29（已关闭）、#31（follow-up）、#23、#24。
> Issue：https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/issues/22
> 本文件由规划会话编写，执行由你完成。规划会话只做审阅，不替你执行。

## 0. 角色、目标与红线

你是 ELEC5308 Group 2 自动驾驶项目的执行工程师。#22 的描述写于 2026-10-21，当时 Supervisor truth 链路还没合并，城市场景也启动不了。之后 PR #27（#21）、#28、#30（#29）已经合并，现状与 issue 的描述差别很大。本轮目标有三项：

1. **复核**：在当前 `upstream/main` 上逐条确认 #22 的工作项和验收条款哪些已满足、哪些仍未满足、哪些因 harness 或场景缺陷而无法判定。
2. **修复**：只修复复核中确认仍存在的问题，并且在正确的层次修。
3. **验收**：用真实 Webots 运行覆盖 #22 的五类行为：开放车道、前方阻塞、后方接近（TTC）、actor 缺失、包过期或缺失。F、B 两个方向都要覆盖。

红线（违反任一条即视为失败）：
1. **不得放宽安全门槛**：15 m 前/后净空、3 s TTC、`MAX_TRUTH_AGE_S = 0.15`、12° 航向门槛、coverage/clear 语义都不能改；不得把"没有检测"当作"净空"。
2. **真值与感知分开**：`src/group2_autonomy` 不得导入 Webots 或 Supervisor。真值只出现在 `examples/webots_demo` 的 truth 通道和 oracle 中，trace 里的 source 标签必须保持 `webots_supervisor_world_truth`。
3. **不得让 verifier 迁就结果。** 可以修正几何上不可达的判据或预算，但每处修改都要附上推导（数字 + 文件行号），同时补一个负对照单测，证明修改后的判据仍会拒绝错误行为。
4. 不改 main，不 force push。git push 前设置 `GIT_TERMINAL_PROMPT=0`。提交和 PR 中**不要**写 `Fixes #22` / `Closes #22`，只写 `Refs #22 #20 #31`。是否关闭 #22 由维护者决定。
5. 每个结论都要给出**本轮证据**（命令、退出码、文件行号、run 目录）。历史报告（`docs/issue22-evidence/*.md`、round2–5 handoff）**只能当线索**，它们基于旧 head `565e16c`，大部分已经失效。
6. 同一时间只运行一个受管 Webots 实例（runner 自带 `.webots_workstation.lock`）。每次运行后确认三个 `controllers/*/runtime.ini` 已恢复，并且没有残留的 `webots*` 进程。
7. **每个 case 最多跑两次。** 失败后先离线分析再决定是否重跑，不得反复重试来碰运气。

## 1. 环境与基线

| 项 | 值 |
|---|---|
| 仓库 | `D:\Projects\26-S2-Assignment2-Group2`（upstream = USYD-ELEC5308/26-S2-Assignment2-Group2，origin = void-chaser fork） |
| 基线 | `upstream/main` = `e3225bc`（#30 squash 合并于 `2997a18`）。当前本地分支 `fix/issue29-lane-change-obstacle-stop` 的 src/examples/tests 与 main 完全一致，**不要**在它上面工作 |
| Python | `C:\Users\ziyan\miniconda3\envs\elec5308\python.exe`（3.12）；editable 安装指向主工作区 `src/`，**不要**用 git worktree 跑测试或 Webots（会测错代码） |
| Webots | R2025a，`C:\Users\ziyan\AppData\Local\Programs\Webots\` |
| 测试 | `python .pytest-workaround/run_pytest.py -q -p no:cacheprovider`；Lint：`python -m ruff check --no-cache .` |
| 速度 | fast + batch + rendering 约 0.2–0.3× 实时（`normal_F_left` 45 s 仿真用了 192 s 墙钟） |

第一步：
```powershell
$py='C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
git status --short | Measure-Object   # 主工作区有大量未跟踪证据目录，保持不动
git fetch upstream                    # 若报 .git/FETCH_HEAD Permission denied，先排查文件占用/ACL，不要绕过
git switch -c fix/issue22-clearance-validation upstream/main
git rev-parse HEAD                    # 应为 e3225bc 或更新；如果更新，先读新增提交再继续
& $py .pytest-workaround/run_pytest.py -q -p no:cacheprovider   # 记录基线 passed 数
```
新建证据目录 `docs/issue22-evidence/issue22-r1-<yyyymmdd>-<tag>/`，本轮的全部脚本、日志和度量都放在这里。**不要 `git add .`**，只 add 你改动的文件和本轮证据中的小文件（不含 jsonl trace、preflight/manifest 这类 >1 MB 的文件）。

## 2. 规划会话已核实的事实（你必须复核，不得直接引用）

**已合并、已有实现：**
- truth 通道：`controllers/lane_change_truth/lane_change_truth.py`、`lane_change_scenario_runtime.py`（actor 放置、恒速 Solid、故障注入：`pause_publisher`、`change_emitter_channel`、`remove_registered_actor`、`insert_unregistered_vehicle`、`out_of_order_sequence`、`conflicting_duplicate_sequence`，见 510–560 行）。
- 接收端与 observation：`controllers/group2_demo/lane_change_observation.py`（`MAX_TRUTH_AGE_S = 0.15`，第 36 行；时效检查在第 163 行）。
- gate：`src/group2_autonomy/planning/lane_change.py::_clearance_reason`（71–85 行），顺序为 coverage → gap None → gap 无效 → **gap < 15** → closing 无效 → **TTC < 3**。
- harness：`tools/run_issue22_scenario.py`（CLI 1339–1350 行）、`tools/verify_issue22_scenario.py`（oracle 129/274/502/620/719/835 行，总判定 1021–1049 行）、矩阵 `scenarios/issue22_city_matrix.json`（36 个 case，由 `tools/generate_issue22_city_matrix.py` 生成）。

**已有的真实 Webots 证据（当前或接近当前 head）：**

| case | 结果 | 证据 |
|---|---|---|
| `front_gap_below_15_F_left` | PASS（77 行连续 `front_gap_below_minimum`，0 accepted） | `docs/issue29-evidence/issue29-round2-20261022-b1/neg-front-gap-below-15-F-left/`、`issue29-round3-20261023-c1/phase4-neg-front-gap-below-15-F-left/` |
| `normal_F_left`（#21 adapter，内部用 #22 launcher） | FINAL_PASS，verifier `lane_change_completion_oracle.complete=true` | `docs/issue29-evidence/issue29-postmerge-20261023-e1/postmerge-normal-F-left-run/` |
| `adjacent_lane_actor_F_left` | FAIL（几何不可达 + 墙钟超时） | 见 #31 第 1 项 |
| `no_permission_runtime_deny` | #21 断言 PASS，但 #22 verifier 判 FAIL | 见 #31 (C) |

**从未在当前代码上真实跑过：** 所有 B 方向 case、`open_lane_*`（矩阵自身的版本）、所有 `rear_gap_below_15_*`、`front_and_rear_far_*`、`dynamic_rear_ttc_F_left`，以及全部 7 个故障/恢复 case。

**已知或疑似的 harness/场景缺陷（需复核）：**
- **D1 `dynamic_rear_ttc_F_left` 判据在物理上不可达（规划会话推导，需复核）**：后车 15 m/s，触发窗 `gap_window_m = [19.5, 21]`，停止条件要求 `rear_ttc_below_3s` 持续 0.75 s。按 `_clearance_reason` 的顺序，只有 gap > 15 m 时 gate 原因才可能是 `rear_ttc_below_3s`；gap 从 21 m 降到 15 m 只需 (21−15)/15 = **0.40 s < 0.75 s**，之后原因变为 `rear_gap_below_minimum`。再算上导航请求到第一次 gate 的延迟，这个窗口更短。
- **D2 上一次 C2 尝试**（`docs/issue22-evidence/runs/c2-dynamic-rear-ttc-stage-commit-20261022-b/`，旧 head）在仿真 0.59 s 时 `scenario_controller_exit`，Webots 退出码 0，墙钟 34.5 s，触发条件从未满足；actor 速度在 0.37 s 内从 15.0 掉到 14.70 m/s。退出原因没有查明。
- **D3 `adjacent_lane_actor_*`**（8 个方向变体全部受影响）：actor 位于**源车道**前方 8.000 m，t=0 时保险杠间隙只有 3.6225 m，已经在 5 m 停车带内，而期望是 `lane_change_complete`。详见 #31 第 1 项。
- **D4 预算**：所有 case 都是 `limits = {simulation_time_s: 120, wall_time_s: 180}`，在 0.2–0.3× 下 180 s 墙钟只能跑 36–54 s 仿真。
- **D5 trace 尾部**（#31 (C)）：truth 包流结束后，controller 又写了约 100 行没有 packet identity 的 trace，`_traffic_oracle` 把它们记为 `packet_correlation_failures`（verify_issue22_scenario.py 298–304 行）。
- **D6 故障恢复判据**：`fault_recovery_oracle` 要求 `same_execution_resumed_after_recovery`（1041–1048 行）。但 #22 的 checkpoint 说执行中失证时会"保持冻结路径并刹车"。需要确认当前代码在恢复后是否真的会恢复同一次执行；如果不会，判据就和设计相矛盾。

## 3. 阶段 A：复核（只读 + 离线，不改业务代码，不启动 Webots）

A1. **条款对照表**（必交付 `STATUS_MATRIX.md`）。把 #22 的 5 个 Work 项和 3 条验收逐条列出，每条标记为以下之一：`已满足（附证据）`、`实现已有但缺真实运行证据`、`仍有缺陷（附文件:行号）`、`超出范围，归入 #23/#24/#31`。

A2. **F/B 符号与归属**。阅读 `lane_change_observation.py` 中 actor → 目标车道归属、纵向 gap 正负号、closing speed 正负号的计算，以及 verifier `_traffic_oracle` 的独立重算。用矩阵中 F/B 各一个 `front_and_rear_far_*` 的初始位姿离线算出：每个 actor 的角色（front/rear）、center gap、closing speed、TTC，与两处代码的公式对比。产出 `offline_gap_sign_check.json`，并补单测（如已有，指出测试名）：B 方向下，ego 前方的 actor 必须是 front，gap 必须为正。

A3. **D1 可达性**。在后车速度 v ∈ {6, 8, 10, 12, 15} m/s 下，计算 `rear_ttc_below_3s` 可连续出现的 gap 区间 (15, 3v) 与持续时间 (3v − 15)/v，再扣除"请求触发 → 路线计算 → 首次 gate"的延迟。延迟取 `normal_F_left` trace 中从请求到第一行 gate 的实测值。选出能让持续时间 ≥ 0.75 s + 2×延迟 + 0.25 s 余量的 (v, gap_window)。同时确认 actor 在目标车道，与 ego（源车道、静止）没有碰撞路径；停止条件满足之前，actor 不会越过 ego。产出 `dynamic_rear_feasibility.json`。

A4. **D2 退出原因**。只读分析 C2-b 的 `supervisor_runtime.jsonl`、`controller_startup/*.jsonl`、`ego_trace.jsonl` 尾部，以及 `lane_change_scenario_runtime.py` 中 `close()` 的调用点（697 行）和 stop condition 逻辑（582–600 行），推断 0.59 s 退出的原因。如果它依赖已被后续提交修掉的代码（例如启动修复），写明是哪个提交。

A5. **D3/D4/D5/D6**。分别给出：
- D3：可达的 actor 位置（保险杠间隙 ≥ 9.4 m，并且不影响换道路径；或者改成目标车道之外的相邻车道），或者把期望改为"停住且间隙 ≥ 2 m"。二选一，并说明理由。
- D4：每类 case 需要的仿真时长（开放车道参考 `normal_F_left` 在 33.67 s 完成；deny 类在 2 s 请求后约 3 s 内满足），以及对应的墙钟预算（取 0.2× 实时的最坏值再加 30%）。
- D5：推荐修法。规划会话倾向于：verifier 把"包流结束后、且该行没有任何授权（gate 不是 accepted/maintained，planner 不是 EXECUTING 推进）"的尾部行归为 `post_stream_fail_closed`，不计入相关性失败；如果尾部出现任何授权或执行推进，仍然判 FAIL。你也可以论证改 controller 更好。
- D6：读 `navigation_planner_bridge.py`、`basic_planner.py` 中执行期失证到恢复的路径，确认恢复后是否会恢复同一 `edge_key/route_epoch` 的执行，并用单测或已有测试证明。如果设计就是"失证后终止、需要重新请求"，那么 `same_execution_resumed_after_recovery` 应改为与设计一致的判据（例如：失证期间 0 次授权、0 次越界；恢复后在新鲜包上重新接受或保持停车），并说明。

阶段 A 结束时提交 `STATUS_MATRIX.md` + `ANALYSIS_A.md`（含 A2–A5 的数字），**然后停下来，把这两份文件的路径和结论摘要报告给规划会话审阅。审阅通过后再进入阶段 B。**

## 4. 阶段 B：修复（只修阶段 A 确认的问题）

B1. **矩阵/生成器**：修改 `tools/generate_issue22_city_matrix.py`，不要手改 JSON，改完重新生成 `issue22_city_matrix.json`。需要修：
- `dynamic_rear_ttc_F_left` 的速度、触发窗和容差，取 A3 的结论；
- 新增 `dynamic_rear_ttc_B_right`（或 B_left）：B 方向缺少后方接近的证据，这是 #22 "F 和 B 两个方向" 的要求；
- `adjacent_lane_actor_*` 的几何，取 D3 的结论；
- 按 case 类别设置 `limits`，取 D4 的结论。
生成器的单测要断言：每个 dynamic case 的 TTC 窗持续时间 ≥ 0.75 s + 余量；每个 adjacent case 在 t=0 时保险杠间隙 > `stop_distance_m`。

B2. **verifier**：按 D5、D6 的结论修改。每处修改配 ≥ 1 个负对照单测：
- 尾部行中只要出现授权，仍 FAIL；
- 故障期间只要出现授权或越界，仍 FAIL；
- 时间戳超过 0.15 s 的包不得被当作有效测量。

B3. **runtime**：如果 A4 证明 C2 退出是当前代码的缺陷，就在 `lane_change_scenario_runtime.py` 中修复，并用 fake Supervisor 单测复现。

B4. **observation/gate**：只有 A2 发现符号或归属错误时才改。改的话，要同时补 F 和 B 两个方向的单测。

全量 pytest 和 ruff 通过后提交。提交按问题拆分，每个提交只解决一件事。

## 5. 阶段 C：真实 Webots 验收（串行，单实例）

每个 case 先跑 check-only，再正式跑：
```powershell
$py='C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
$ev='docs/issue22-evidence/issue22-r1-<yyyymmdd>-<tag>'
& $py examples/webots_demo/tools/run_issue22_scenario.py --scenario examples/webots_demo/scenarios/issue22_city_matrix.json `
    --case <case> --output "$ev/<case>-check" --check-only --controller-python $py
& $py examples/webots_demo/tools/run_issue22_scenario.py --scenario examples/webots_demo/scenarios/issue22_city_matrix.json `
    --case <case> --output "$ev/<case>" --mode fast --batch --rendering --controller-python $py
```

**Tier A（必跑，覆盖 #22 验收的每一类，F 和 B 都有）：**

| # | case | 证明的条款 |
|---|---|---|
| 1 | `front_and_rear_far_F_left` | 开放车道 + F 方向前后归属与 gap 符号 + 独立 gap 测量 |
| 2 | `front_and_rear_far_B_right` | 同上，B 方向 |
| 3 | `front_gap_below_15_B_right` | 前方阻塞，B 方向（F_left 已有证据，需在新 head 复跑一次） |
| 4 | `rear_gap_below_15_F_right` | 后方 gap 不足 |
| 5 | `dynamic_rear_ttc_F_left`（修后） | 后车接近：速度/位移导数一致、gap > 15、closing > 0、TTC < 3、拒绝 |
| 6 | `dynamic_rear_ttc_B_*`（新增） | 同上，B 方向 |
| 7 | `remove_registered_actor_during_execution_B_left` | actor 缺失 |
| 8 | `publisher_pause_before_edge_execution_F` | 包缺失/过期（执行前） |
| 9 | `publisher_pause_during_execution_B_left` | 包缺失/过期（执行中） |

**Tier B（Tier A 全部 PASS 后再跑，可以留到下一轮）：** `wrong_channel_during_execution_B_right`、`insert_unregistered_vehicle_during_execution_F_right`、`out_of_order_sequence_F_left`、`conflicting_duplicate_sequence_B_left`、`open_lane_B_left`、`adjacent_lane_actor_F_left`（修后）。

每次运行后记录到 `RUN_LOG.md`：命令；HEAD SHA；world/policy/graph SHA-256；墙钟；仿真时长；退出码（`0xC0000022` 是访问被拒，`0xC0000005` 是崩溃，都要原样记录）；verifier 中各 oracle 的 status；对拒绝类 case，记录第一行拒绝的 `simulation_time_s`、`packet_timestamp_s`、`observation_timestamp_s`、gap/closing/TTC 的 trace 值与 oracle 值，这一条对应 #22 "带原始观测时间" 的验收要求。

**失败处理**：verifier 判 FAIL/BLOCKED 时，先确认是行为问题（gate 授权了不该授权的换道）还是 harness 问题，写进 `RUN_LOG.md` 再决定。**行为问题一律优先**：发现任何"无覆盖、过期或合成 gap 仍授权了换道"的行，立即停止后续运行，单独报告给规划会话。

## 6. 交付

1. 分支 `fix/issue22-clearance-validation`，推送到 upstream（你有写权限，从 fork 发起的 PR 不会自动跑 CI），开 PR，正文包括：`STATUS_MATRIX.md` 摘要、改动列表、测试数、Tier A 结果表、证据路径。**PR 正文不得出现关闭关键词**；开完后用 `gh pr view --json closingIssuesReferences` 确认结果为 `[]`。
2. 证据目录 `docs/issue22-evidence/issue22-r1-*/`：`STATUS_MATRIX.md`、`ANALYSIS_A.md`、`RUN_LOG.md`、`commands.log`、离线脚本和 JSON。大 trace 不提交，只提交摘要。所有文本统一为 UTF-8 无 BOM。
3. 在 #22 下评论：复核结论（哪些问题已不存在、哪些仍存在）、本轮修复、Tier A 结果。没有全部通过的，写明卡在哪条判据上。
4. 超出 #22 范围的发现（相机测距、单层雷达、曲率限速等）只追加到 #31，或建议新开 issue，不在本轮修。
5. 本提示词已归档在 `docs/issue22-audit-prompt/EXECUTOR_PROMPT_ISSUE22.md`，随 PR 一起提交，不要修改它。

## 7. 完成判据

- `STATUS_MATRIX.md` 覆盖 #22 全部条款，每条都有本轮证据。
- 每处判据/预算修改都有推导和负对照单测；安全门槛零改动；`src/` 没有引入 Webots 依赖。
- Tier A 9 个 case 全部 PASS；或者 PASS 之外的每一个都有明确的阻塞原因和下一步。
- 全量 pytest + ruff 通过，CI 绿。
- 没有任何一行 trace 在 coverage 无效、包过期或缺失、actor 集合不一致时授权或维持换道。用一个跨全部 Tier A run 的扫描脚本证明，输出 `unsafe_authorization_scan.json`。

## 8. 汇报节点（必须停下来等审阅）

- **节点 1**：阶段 A 完成（`STATUS_MATRIX.md` + `ANALYSIS_A.md`）。
- **节点 2**：阶段 B 提交完成、CI 绿，进入 Webots 之前。
- **节点 3**：Tier A 跑完。
每个节点报告：HEAD SHA、改动文件、测试数、关键数字、你认为仍有风险的地方。
