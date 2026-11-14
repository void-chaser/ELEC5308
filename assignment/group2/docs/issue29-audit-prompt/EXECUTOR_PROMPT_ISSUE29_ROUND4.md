# 执行者提示词：Issue #29 第四轮（收口）——接近前车闭环证据 + 融合/时效加固 + #21 标签修复 + 合并准备

> PR #30（head `5eaf69e`，分支 `fix/issue29-lane-change-obstacle-stop`，CI 绿）；#29 OPEN；#21 CLOSED；follow-up #31
> 前三轮证据：`docs/issue29-evidence/{issue29-rootcause-20261022-a1,issue29-round2-20261022-b1,issue29-round3-20261023-c1}/`
> 本轮 run-id：`issue29-round4-<yyyymmdd>-d1`

## 0. 目标与红线

本轮是收口轮，只做下面 5 件事，不扩大范围：
(1) 补上"真实前车从远处开过来能被停住"的 Webots 闭环证据；
(2) 收紧融合中丢弃相机检测的条件，补上雷达扫描的时效检查；
(3) 修复完成握手行被标成 denied 的 trace 标签问题，让 #21 的 `wait_before_boundary` 恢复 PASS；
(4) 如果第 3 阶段触发预先约定的规则，就加运动学速度包络（一种收紧）；
(5) 整理成可以合并的状态。

红线（沿用前几轮，并补充两条）：
1. 任何阈值都不调低：`stop_distance_m=5.0`、`slow_distance_m=10.0`、`stop_hysteresis_m=1.0`、`obstacle_lane_margin_m=0.35`、`max_obstacle_missed_frames=1`、12°、0.15 s、15 m、3 s TTC、`max_perception_age_s`。只允许往更保守的方向改。
2. Supervisor 真值只能用作 oracle 或离线夹具，不能进入运行时决策。`src/group2_autonomy` 不得导入 Webots。
3. 融合必须 fail-closed：拿不准的时候保留相机检测。
4. 新增参数的默认值必须保持现有行为逐位不变，由 demo 显式传值启用。
5. 只在本分支追加提交，不 force push；git 需要完全访问权限，并设置 `GIT_TERMINAL_PROMPT=0`。同一时间只运行一个受管 Webots。证据文件用 Python 写，或用 `Out-File -Encoding utf8`，禁止 `>`。trace 不提交（`.gitignore` 已覆盖）。
6. 汇报时照抄 runner、analyzer、verifier 的总判定原文。
7. **（新增）判据只能在开跑前写死。跑完后发现某条判据在几何上不可达，要如实上报，不能事后改判据。**本轮所有判据见第 3、5 阶段。
8. **（新增）断言和 oracle 不能为了让结果变绿而放宽。**修 trace 契约时，必须同时补一条测试，证明真正越界的 denied 行仍然会让断言 FAIL。

环境：Python `C:\Users\ziyan\miniconda3\envs\elec5308\python.exe`。测试 `python .pytest-workaround/run_pytest.py -q -p no:cacheprovider`（当前 1043 passed）。lint `python -m ruff check --no-cache .`。

## 1. 已证实的事实（开工前用脚本复核，结果写进 `commands.log`）

- E1 第三轮的 N1 中，ego 全程停在起点 (-151.750, -82.458)，v=0：t<2 s 是因为 `navigation_not_active`，t≥2.01 s 是因为雷达给出 0 m/s。所以 N1 只证明了"间隙 3.62 m 时不起步"，**没有证明从行驶中接近前车能停住**。P2 的"不释放""不接触"也是在 ego 静止时成立的。
- E2 减速区间的实际效果：`_speed_from_obstacles` 在 stop 与 slow 之间按 `cruise_speed_mps × ratio` 线性取值（demo 中 cruise=25）。导航限速 8 m/s 时，间隙小于 6.6 m 限速才开始起作用；目标速度 5 m/s 时是小于 6.0 m。第三轮 S2 trace 实测满刹约 4 m/s²（3.36 → 0.02 m/s，用时 0.8 s）。按此粗估，5 m/s 接近时最终间隙约 1.9 m，8 m/s 时 ≤0.5 m。**这只是估算，要用第 3 阶段的数据证实或推翻。**
- E3 `range_obstacles._column_overlap_ratio` 用 `min(簇宽, bbox 宽)` 作分母。很窄的走廊外簇只要整个落在 bbox 列范围内，比例就是 1.0；`fuse_range_scan` 只取比例最高的簇，没有"只要有走廊内簇就按威胁处理"的兜底。
- E4 `read_range_scan` 读出的扫描直接参与融合，没有和 `max_perception_age_s` 比较。
- E5 `group2_demo._lane_change_trace_record`（第 237–245 行）：gate 只要带有 `edge_key` 就会标成 `denied`，所以 `change_completed_progress_feedback_pending` 行也是 denied。#21 的 `wait_before_boundary`（`analyze_lane_change_trace.py:1503-1521`）要求所有 denied 行的车身余量 ≥ 0，于是完成后越界的那一行让断言 FAIL。

## 2. 第 1 阶段：trace 契约修复（#21）

1.1 在 `_lane_change_trace_record` 中，gate 原因为 `change_completed_progress_feedback_pending`，并且同一行带有 `completed_lane_change_identity`，且它与该行的 epoch 和 edge 一致时，把 `final_gate_result` 标为新值 `"completed"`。其余标签逻辑不变。
1.2 analyzer 和 verifier 中所有按 `final_gate_result` 分类的地方（用 grep 找全，包括 `"denied"`、`"accepted"`、`"maintained"`、`"not_requested"` 的每一处用法）都要能识别 `"completed"`。逐处说明它应该怎样被计入，例如在 `_completed_here` 中当作完成证据，在 denied 统计中不计入。
1.3 测试（全部用真实 trace 行做夹具）：
  - 第三轮 `phase4-issue21-deny` 中 t=33.67 那一行，修复后标为 completed，`wait_before_boundary` 为 PASS；
  - **负对照**：把这一行的 `completed_lane_change_identity` 删掉，或改成别的 edge，它就必须仍是 denied，断言仍然 FAIL；
  - 越界且标签为 `"completed"`、但 identity 不匹配的行，analyzer 不能当作完成证据。

## 3. 第 2 阶段：融合与时效加固（只改 src；默认值下行为不变）

2.1 丢弃条件（`fuse_range_scan`）改为满足以下**全部**条件才把相机检测判为非威胁并丢弃：
  (a) 与 bbox 列区间的重叠（按 **bbox 宽度**归一，即重叠宽度 ÷ bbox 宽度）≥ 0.5 的簇里，**没有任何一个在走廊内**；
  (b) 至少有一个走廊外的簇，其按 bbox 宽度归一的覆盖率 ≥ 0.5；
  (c) 该簇的最近前向距离 ≤ 相机 `distance_m` + 2.0 m（沿用原有容差）。
  只要有走廊内簇满足重叠条件，就用最近的走廊内簇的几何（威胁优先）。其余情况保留相机检测。常量和理由写进 docstring。
2.2 扫描时效：如果 `perception.timestamp − scan.timestamp > max_perception_age_s`（或者扫描时间戳晚于当前时间），本周期**不做融合**。相机检测原样保留（fail-closed）；不生成纯雷达障碍，也不丢弃任何相机检测。trace 中记录 `range_fusion.skipped_reason`。
2.3 测试：
  - 窄的走廊外簇落在一个宽 bbox 内（例如杆子位于车辆 bbox 的列范围内）时，相机检测**保留**；
  - 同一个 bbox 同时重叠走廊内和走廊外两个簇时，按走廊内处理；
  - 真实的 GRID_PARKED_006 夹具（`tests/unit/fixtures/issue29_round3_scans.json` 中 S1 的周期）仍然被丢弃；
  - 扫描过期时：相机检测保留，不生成纯雷达障碍，`skipped_reason` 有值；
  - `lidar_name=None` 或没有扫描时，行为逐位不变。
2.4 离线重放：用新规则重跑第三轮的 P1（S1 全程）和 P3（22 行）。P1 要求仍为 0 个 `obstacles_mps==0` 周期，并报告 `dropped_detections` 相对 410 的变化。P3 要求仍为 22/22。**任何一项不通过，先停下来分析，再进入第 3 阶段。**

## 4. 第 3 阶段：接近前车场景（本轮核心）

3.1 场景构造（不改 #22 和 #21 的矩阵，只复制到证据目录）。以 `examples/webots_demo/scenarios/issue22_city_matrix.json` 中的 `far_slow_vehicle_F_left` 为模板（它的 actor 位于目标车道 x≈-155.25），写入 `docs/issue29-evidence/<run-id>/approach_matrix.json`，生成两个 case：
  - `approach_static_F_left_5mps`：actor 的 `control_mode` 改为 `physics_solid_stationary`，去掉 velocity。y 的取值要同时满足两点：(i) 换道请求时目标车道前车间隙 > 15 m，gate 会接受；(ii) 换道完成时，预计保险杠间隙 ≥ 8 m，确保停车发生在换道完成之后、ego 处于正常跟车状态。y 怎么推导，用 route 和换道路径写成脚本算出来，并说明依据。ego 的 `target_speed_mps` 为 5.0。
  - `approach_static_F_left_8mps`：与上一个相同，但 ego 速度取导航上限 8.0（检查 schema 和 runner 是否支持；不支持就记录下来，只跑 5 m/s 版本）。
  - 两个 case 都设 `limits={simulation_time_s: 30, wall_time_s: 500}`、`stop_condition={type: simulation_time, at_s: 30}`；`expected` 取 schema 合法值即可，不用于判定。
3.2 离线预测（先于 Webots）：写一个纵向模型 `approach_model.py`，用当前 head 的 `_speed_from_obstacles`，输入雷达走廊内的最近间隙（真值几何加上雷达只能看到座舱盒的截面），配合 `basic_controller` 的速度控制律，制动减速度按第三轮 S2 实测值标定（写明标定方法），周期 10 ms，扫描周期 50 ms。分别预测 5 m/s 和 8 m/s 下：第一次 0 m/s 时的间隙、最终静止间隙、最小间隙。
3.3 **预先约定的规则（开跑前写进 `ROUND4_ANALYSIS.md`，跑完不得修改）**：
  - 判据 A1 最小保险杠间隙 > 0（不接触）；
  - 判据 A2 最终静止间隙 ≥ 2.0 m；
  - 判据 A3 静止后直到场景结束不释放（actor 静止不动）；
  - 判据 A4 停车之前，ego 是否已经完成换道（`completion_feedback` 是否出现）照实记录，不作为判据。
  - 如果离线预测在任一速度下不满足 A1 或 A2，就实现 3.4 的包络，然后重新预测，直到两个速度都满足，再进入 Webots。
3.4 运动学包络（只在 3.3 触发时实现）：`BasicPlanner` 新增 `obstacle_envelope_decel_mps2: float | None = None`，默认 None，行为不变。设置后，`_speed_from_obstacles` 在原结果基础上再取
  `min(原结果, sqrt(2 · a · max(0, clearance − stop_distance_m)))`。
  这里只能收紧。`minimum_speed_mps` 下限的作用不变，要在 docstring 中写清两者之间的关系。demo 传入 `traffic_comfort_deceleration_mps2` 的同值（2.5），并说明来源。测试：默认值下逐位不变；包络只会让速度更低，不会更高；在 stop 阈值处速度为 0；释放仍然遵守 hysteresis。启用后要重做 2.4 的 P1 和 P3，并确认 `normal_F_left` 的离线回放不受影响（第三轮全程没有走廊内障碍）。
3.5 Webots：依次跑 5 m/s 和 8 m/s 两个 case，各跑一次。判定使用第三轮的 `near_field_oracle.py`，按需扩展：加入 actor 的真实 x/y、ego 的逐行航向，以及 Prius 和 Tesla 的碰撞盒。逐条给出 A1–A4，并画出间隙和速度的时间曲线（PNG）。模型预测和实测间隙之间的差异要解释清楚。

## 5. 第 4 阶段：最终 head 回归（每个只跑一次）

4.1 `normal_F_left`：runner FINAL_PASS 且退出码 0；analyzer `PASS/PASS/0`；verifier `complete=true`；完成前后 ±1 s 内 0 次急停、0 次 HOLD；**0 个 `obstacles_mps==0` 周期**；记录 `dropped_detections` 和 `range_fusion.skipped_reason` 的统计；仿真速度与 0.2296× 比较。
4.2 `no_permission_runtime_deny`（`issue21_runtime_adapter.py --case no_permission_runtime_deny`，仿真时长与第三轮相同）：analyzer 中 `wait_before_boundary` 为 **PASS**；`minimum_waiting_body_clearance_to_permission_boundary_m` ≈ 0.885 m；runner 退出码为 0。如果 runner 因为其他断言仍然不是 0，原样列出，不要改断言。
4.3 N2 `front_gap_below_15_F_left`：只有在本轮改动了 gate 或桥接代码时才跑；如果没有改，就在报告中注明"gate 与桥接代码无改动，引用第三轮结果"。

每次运行都记录：命令、HEAD SHA、world/policy/graph 的 sha256、墙钟和仿真时间、退出码、清理确认。

## 6. 第 5 阶段：收口

5.1 更新 PR #30 正文：四轮摘要；第四轮的接近场景结果（曲线图放进证据目录，正文中给链接）；预先约定的规则和是否触发了包络；4.1 和 4.2 的总判定原文；已知限制（链接 #31）；写死的 squash 信息（只写 `Refs #29 #21 #20`，并提醒删掉 `e382fe4` 中的 `Fixes #29`）。
5.2 更新 #31：把 E2（减速区间按 cruise 缩放）、包络是否启用、融合加固和扫描时效、P2 窗口判据作废这几项写进去。
5.3 在 #29 下按 issue 原文的验收条款逐条评论，每条附证据链接，建议在合并后到 main 上复验，复验通过再关闭。**不要自己关闭 issue，也不要自己合并 PR。**
5.4 在 #21 下补充评论：`wait_before_boundary` 已经恢复 PASS，附上 run 链接。
5.5 给维护者一份合并后复验清单，写进 `docs/issue29-evidence/<run-id>/POST_MERGE_CHECKLIST.md`：用 squash 合并；在 main 上新建 worktree，并复制 `checkpoints/` 和 `yolo26n.pt`（这两个都不在 git 中）；跑 `normal_F_left`，判据同 4.1；结果追加到 #29 的评论中；然后关闭 #29。

## 7. 完成判据与停止点

完成判据：
- 第 1 阶段：#21 标签修复完成，负对照测试通过；
- 第 2 阶段：融合加固和时效检查有测试覆盖，P1 和 P3 离线仍然通过；
- 第 3 阶段：两个接近场景（不支持 8 m/s 时只跑 5 m/s）在 Webots 中满足 A1–A3；
- 第 4 阶段：4.1 全部满足，4.2 中 `wait_before_boundary` 为 PASS；
- 阈值未调低，默认参数下行为逐位不变，`src/` 没有 Webots 依赖，CI 绿，1043 条以上测试全部通过。

停止点（触发任一项就如实上报 BLOCKED，附上数据，不要绕过）：
- 加上包络后，离线预测仍然不满足 A1 或 A2；
- 收紧后的融合使 P1 出现 `obstacles_mps==0`，也就是路边车误停又回来了；
- Webots 中的接近场景发生接触。
