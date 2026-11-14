# 执行者提示词：Issue #29 第二轮——恢复真实障碍停车、统一坐标系、让闭环验收真实通过

> Issue：https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/issues/29 　PR：#30（分支 `fix/issue29-lane-change-obstacle-stop`，HEAD `b4068d6`）
> 上一轮证据：`docs/issue29-evidence/issue29-rootcause-20261022-a1/`（ROOT_CAUSE.md、ACCEPTANCE.md、normal-F-left-run/）
> 本轮 run-id 建议：`issue29-round2-<yyyymmdd>-b1`，所有新证据放到 `docs/issue29-evidence/<run-id>/`

## 0. 角色、目标、红线

你是 ELEC5308 Group 2 的执行工程师。上一轮已经查明根因：相机离地高度 1.40→1.7178 m，相机到车辆原点前向偏移 1.72 m。这个结论**不要重做**。
本轮唯一目标：**修掉上一轮修复带来的安全回退和不一致，让 normal_F_left 的 bounded runner 判定真实为 PASS（退出码 0），并证明真实前车仍会让车停下。**

红线（违反任何一条即判失败）：
1. 不改任何安全阈值的数值：`stop_distance_m=5.0`、`slow_distance_m=10.0`、`obstacle_lane_margin_m=0.35`、12°、0.15 s、15 m、3 s TTC、`max_perception_age_s`。不在 `EXECUTING` 时关闭障碍判定。不为了让场景通过而放宽 oracle 或安全不变量（尤其是 `unauthorized_body_crossing`）。
2. 不用 Supervisor 真值否决感知障碍。`src/group2_autonomy` 不得导入 Webots/Supervisor。真值只能用作诊断或验收 oracle。
3. "看不见"不等于"不存在"：距离只能是上界的检测，必须保守处理（fail-closed）。
4. 每处改动都要有**用真实投影几何生成的负对照**。不得手写估计器产生不了的 `distance_m` 来充当负对照。
5. 只在本分支上追加提交，不 force push，不改 main。git 需要完全访问权限；push 前设置 `GIT_TERMINAL_PROMPT=0`。
6. 同一时间只运行一个受管 Webots 实例。结束后确认三个 `controllers/*/runtime.ini` 已还原、未提交，且没有残留 `webots*` 进程。
7. 汇报以 runner 和 analyzer 的**总判定**为准。不得只摘录其中 PASS 的子项。任何 FAIL 都要原样列出。

环境：Python `C:\Users\ziyan\miniconda3\envs\elec5308\python.exe`。测试用 `python .pytest-workaround/run_pytest.py -q -p no:cacheprovider`（当前 964 passed）。lint 用 `python -m ruff check --no-cache .`。Webots R2025a。

## 1. 上一轮遗留的已证实问题（本轮起点，开工前先复核）

F1【安全回退】修正后，相机近场盲区 h/tan(vfov/2)=5.59 m。bbox 底边出画后，`distance_m` 饱和在 5.59+1.72=7.31 m，大于 stop 5.0。限速 25×(7.31−5)/5=11.55 m/s，高于导航上限 8 m/s，也高于测试速度 5 m/s。上一轮 trace 中障碍限速起作用（obstacles_mps ≤ target_speed_mps）的周期数为 0/4500，最小 obstacles_mps=11.89。结论：**Webots demo 中，7.3 m 以内的前车不会让车停，也不会让车减速。**
F2【阈值语义漂移】`distance_m` 改成从后轴算后，stop 5.0 m 对应的前保险杠间隙为 5.0−3.6775=1.32 m（BmwX5 前悬，见 summary.json 的 vehicle_footprint_model_m）。原先按相机系算约为 3.04 m。
F3【方向不安全的偏差】r3c 的那辆车估计为 7.644 m，而 GRID_PARKED_006 最近的车身点为 6.492 m（左侧截断导致）。
F4【坐标系只改了一半】只有 `GroundPlaneDistanceEstimator` 加了 offset。`LaneDetector._pixel_to_local_ground`（lane.py:64-136，LaneResult 中心线/边界）、`hazard.py`、`stop_line.py`、`multitask_road.py`、`deep_lane.py`、`group2_demo.project_ground_point_to_pixel` 仍以相机为原点，但 `core/types.py` 的 Detection docstring 声称与 LaneResult 共用约定。`BasicPlanner._obstacle_overlaps_lane`，以及 `_select_base_path` 退回用 `lane.centreline` 作路径时，会把车体系距离和相机系车道混在一起比较。
F5【收尾瞬态】trace 第 3365–3367 行（t=33.65–33.67）：横向偏移越过 0（−0.001），`lane_change.py:179-181` 判 `observation_lateral_sign_invalid`。结果进入 HOLD，`lane_change_hold_reason` 却写成 `observation_missing`，`emergency_stop=true`、brake=1.0 持续 3 个周期，之后才 IDLE 并发出完成反馈。
F6【oracle 不一致，runner 总判定 FAIL】
  - `issue21_analysis/summary.json`：status FAIL，safety_status FAIL，invariant_violations=[第 3367 行 unauthorized_body_crossing，margin −2.74 m]。这一行 planner 已回到 IDLE、active identity=None，但完成反馈要到第 3368 行才出现（`navigation_planner_bridge.py:336-348`）。
  - `webots/acceptance_summary.json`：lane_change_completion_oracle.complete=false，identity_completion_feedback_rows=0。原因是第 3368 行行级 `route_epoch=None`，而 `verify_issue22_scenario.py:617-626` 要求它等于当前 epoch。
  - console：status RUNNER_FAILED，bounded_runner_exit_code=2。
F7【记录问题】PR #30 正文和 commit e382fe4 都含 `Fixes #29`，合并会自动关闭 issue。ACCEPTANCE.md 和 #29 评论都写了"全部 PASS"。

## 2. 阶段 0：更正记录（先做，不改代码）

0.1 把 PR #30 正文里的 `Fixes #29` 改成 `Refs #29`，并加一段说明：合并时必须 squash，并在合并信息中删掉 Fixes 关键词。不重写已推送的历史。
0.2 在 #29 下发一条更正评论，原样写出 F1、F5、F6 的数字和文件路径，说明 issue 尚未达到验收。
0.3 在上一轮 ACCEPTANCE.md 末尾追加"更正"一节，保留原文，不删改。

## 3. 阶段 A：离线分析（不启动 Webots）

A1【停车规则可达性表】复用 `a3_a4_analysis.py` 的投影代码（相机 1.7178 m / pitch 0 / 前向 1.72 m / 320×180 / hfov 1 rad，TeslaModel3Simple 碰撞盒 4.5×1.8 m）。在 r3c 停车位姿下，把一辆车放在**当前车道中心**和**目标车道中心**，车尾到 ego 原点的距离取 2、3、4、5、6、7、8、10、12 m。对每个点输出：投影 bbox、是否底边截断 / 左右截断、旧标定 (1.40/0) 和新标定下的 `distance_m`、`lateral_bounds_m`、`_obstacle_overlaps_path`、`_speed_from_obstacles`、在 5 m/s 和 8 m/s 上限下是否真正起作用、前保险杠间隙。这张表就是本轮修复的验收基线。
A2【F5 根因】读 `basic_planner.py` 中 EXECUTING 阶段的执行顺序：gate 复核、`_lane_change_is_complete`、evidence-loss 生命周期，三者谁先谁后。说明为什么第 3365 行没有先判完成，以及为什么 hold_reason 和实际拒绝原因不一致。给出文件和行号。
A3【F6 归属】对第 3365–3369 行逐行说明：两个 oracle 各自期望什么证据，trace 实际给了什么。判定每个分歧属于哪一类：(a) trace 契约缺口（应由 controller/bridge 补字段，例如记录 `completed_lane_change_identity`，或让反馈行带上 epoch 和 edge）；(b) oracle 实现缺陷；(c) 真实安全问题。**禁止**以"放宽 oracle"作为默认答案。
A4【坐标系审计表】列出所有地面度量坐标的生产方和消费方（文件:行号、坐标原点、是否已含 offset），包括 #21 视觉车道带契约（`lane_change_observation.py`：视觉中心线与地图车道在"同一前向站点"的比较）。

阶段 A 交付 `docs/issue29-evidence/<run-id>/ROUND2_ANALYSIS.md`。**先写结论，再进入阶段 B。**

## 4. 阶段 B：修复（按顺序；每项都要有测试）

B1【坐标系只改一处】二选一，并在报告中说明理由：
  - 方案 1（推荐）：在共享的地面投影函数（`LaneDetector._pixel_to_local_ground` / `_project_points_to_local` 及其调用方）中统一加上 `camera_info["camera_forward_offset_m"]`（默认 0）。`GroundPlaneDistanceEstimator` 复用同一个转换。overlay 反投影 `project_ground_point_to_pixel` 同步减去 offset。这样 LaneResult、hazard、stop line、Detection 全部是车体系，与 types.py 的 docstring 一致。
  - 方案 2：LaneResult 保持相机系，但在 types.py 明确写出两套约定，并在 planner 消费处做唯一一次显式转换。
  测试：对每个生产方断言 offset 是纯平移（前向 +offset，横向不变，默认 0 时与旧行为逐位相同）；`_obstacle_overlaps_lane` 在两者都是车体系时给出正确的站点；overlay 投影往返误差小于 1 px。
  对 #21 视觉车道带契约做回归：至少要有单测说明换成新坐标后判定结果的变化。如果某个判定翻转，停下来说明，不要顺手调参。

B2【近场语义，P0】
  - perception（可复用）：`GroundPlaneDistanceEstimator` 判断接地点是否可见（`y_max >= image_height_px - tol`，tol 写成常量并附理由）。在 `Detection` 上新增可选字段（例如 `ground_contact_visible: bool | None` 或 `distance_kind`），并在 types.py 写清语义：不可见时，`distance_m` 是上界，真实距离位于 [自车前保险杠, distance_m]。左右截断也记录下来（例如 `truncated_left/right`），本轮只用于诊断。不可见时，`lateral_bounds_m` 取深度区间两端投影的并集，保证内边界保守。
  - planner：对与路径走廊重叠、且距离只是上界的检测，按"可能在停车距离内"处理，即 fail-closed 停车。走廊判定要覆盖整个站点区间 [前保险杠, distance_m]，不能只看单个站点。释放条件：重新看到接地点，且距离 ≥ stop+hysteresis，或者按既有 missed-frame 规则判定检测消失。前保险杠前悬作为 planner 构造参数显式传入，并注明来源。不要硬编码在 src 里引用 Webots。
  - 测试（全部用 A1 的真实投影 bbox 生成）：
    * 当前车道车尾 4 m、6 m（底边截断）→ `_speed_from_obstacles == 0`；
    * 目标车道车尾 6 m，在换道路径走廊内 → 0；
    * r3c 的框 `(0.32,101.09,115.45,174.93)` 底边未截断 → 不为 0（保留上一轮的回归测试）；
    * 底边截断但侧向区间完全在走廊外的车 → 不停；
    * 旧标定仍能复现 r3c 的误停（保留）。
  - 【GRID_PARKED_006 离线预演】用上一轮 run（`normal-F-left-run/webots/ego_trace.jsonl`）t=28–36 s 每个周期的 ego 位姿，加上 GRID_PARKED_006 的真实碰撞盒，生成投影 bbox，逐周期计算新规则是否会触发停车。
    **如果会触发**：说明仅靠 bbox 无法区分这辆停在路边的车（这是 ROOT_CAUSE §4 的侧向偏差问题）。此时停止 B2 的后续工作，在报告中给出触发周期和几何数据，并提出基于跟踪（DeepSORT 跟踪 + ego 里程计外推上一次可见接地点）的方案，等待指示。**不得**通过收窄走廊或忽略截断检测来绕过。

B3【收尾瞬态，F5】按 A2 的结论在负责的那一层修复。期望行为：已经到达目标车道（`_lane_change_is_complete` 为真）时先判完成，不进入 HOLD，也不触发紧急制动。`lane_change_hold_reason` 必须如实反映实际拒绝原因。
  负对照：换道刚开始、横向符号确实错误（尚无前向进度）时，仍然拒绝；真正缺失观测时，仍然进入 HOLD。用 trace 第 3360–3368 行的数值构造测试。

B4【oracle 一致性，F6】按 A3 的归属修复。优先补 trace 契约：例如在 planner 完成的同一周期记录 `completed_lane_change_identity`，或让带 completion_feedback 的行带上 epoch 和 edge。修改后，两个 oracle 必须对同一 trace 给出一致结论。用第 3365–3369 行做 fixture，为 analyzer 和 verifier 各加一条测试。确实属于 oracle 缺陷的，修复时要附测试证明：真正未授权的越线仍会被抓到。

B5【只记录，留待维护者决定】在 PR 中列出：
  - `stop_distance_m` 现在按后轴计算，对应保险杠间隙 1.32 m。是否改为按保险杠间隙定义？
  - 由于近场盲区和导航限速，5–10 m 的减速区间在 Webots 中基本无效。
  - 截断导致的侧向偏差（ROOT_CAUSE §4，约 1.1 m），建议另开 issue。
  本轮不改这些数字。

全量 pytest 和 ruff 必须通过。新增测试数量和总数都要报告。

## 5. 阶段 C：Webots 闭环验收（离线全部通过后才开始；每个 case 最多跑一次，失败先分析）

```powershell
$py='C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left `
    --output docs/issue29-evidence/<run-id>/normal-F-left-check --check-only
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left `
    --output docs/issue29-evidence/<run-id>/normal-F-left-run `
    --mode fast --batch --rendering --simulation-time-s 45 --wall-time-s 300
```
normal_F_left 必须同时满足：
  1. console 中 `status` 不是 RUNNER_FAILED，`bounded_runner_exit_code == 0`；
  2. `issue21_analysis/summary.json`：status=PASS，safety_status=PASS，invariant_violation_count=0；
  3. `acceptance_summary.json`：lane_change_completion_oracle.complete=true，identity_completion_feedback_rows ≥ 1；
  4. 完成前后 ±1 s 内没有 `emergency_stop=true`，也没有 HOLD；
  5. 不存在归因于 GRID_PARKED_006 的 `obstacles_mps==0`；trace 记录 `obstacle_nearest` 以及新的接地点可见性字段；
  6. `test_fault_injected` 全程为 null。

负对照（真实前车必须停）：用 `examples/webots_demo/tools/run_issue22_scenario.py --scenario examples/webots_demo/scenarios/issue22_city_matrix.json` 跑：
  - `adjacent_lane_actor_F_left`（源车道前方约 8 m 有一辆停着的车）：记录近场规则何时触发；车在换道前或换道中不得撞上它，也不得在不安全的距离上不减速；
  - `front_gap_below_15_F_left`：期望 gate 拒绝（deny），确认 B2/B3 没有改变 gate 的行为。
  issue22 runner 以前出现过 `0xC0000005` 启动崩溃（docs/issue22-evidence/round5_handoff_20261022.txt）。如果再次在 controller 握手前崩溃，只记录退出码和日志，不排查、不重试，并在报告中说明负对照只有离线部分。

每次运行都要记录：命令、HEAD SHA、world/policy/graph 的 SHA-256、墙钟时间、仿真时间、退出码、gate/phase 时间线、清理确认。

## 6. 交付

1. 在本分支上追加提交（不重写历史）。提交信息使用 `Refs #29`、`Refs #20 #21`，**不要**写 Fixes。
2. 更新 PR #30 正文：本轮改动、A1 表、离线预演结果、Webots 总判定（照抄 runner、analyzer、verifier 三者原文）、B5 待决事项。
3. `docs/issue29-evidence/<run-id>/`：ROUND2_ANALYSIS.md、ACCEPTANCE.md、commands.log、离线脚本、运行目录。不提交 GB 级产物，不提交 runtime.ini。
4. 在 #29 下评论：结论、仍未满足的条款、PR 链接。

## 7. 完成判据（全部满足，#29 才可以建议关闭）

- A1 表显示：新标定下当前车道和走廊内 2–6 m 的车都会让 `obstacles_mps == 0`，r3c 的框不会。
- 坐标约定在代码中只有一种（或显式的两种），与 types.py 的 docstring 一致，并有测试固定。
- normal_F_left 满足第 5 节的 1–6 条，bounded runner 退出码为 0。
- 负对照（Webots 或离线）证明真实前车会让车停下。
- CI 绿；阈值数字未变；`src/` 无 Webots 依赖。
- 如果 B2 的离线预演显示无法同时满足"停在路边的车不误停"和"真实前车会停"：如实标为 BLOCKED，给出几何证据和跟踪方案，**不要为了让验收通过而削弱任何一边**。
