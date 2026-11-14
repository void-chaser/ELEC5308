# Issue #29 第二轮：阶段 A 离线分析

Run id: **issue29-round2-20261022-b1**
分支 `fix/issue29-lane-change-obstacle-stop`，改动提交 `d3f60c7`（基于 `b4068d6`）。
上一轮根因（相机高 1.7178 m、前向偏移 1.72 m）不在本轮重做，见
`../issue29-rootcause-20261022-a1/ROOT_CAUSE.md`。

本文件按提示词的阶段 A 结构组织：A1 停车规则可达性表、A2 收尾瞬态根因、
A3 oracle 归属、A4 坐标系审计；第 5 节是进入阶段 B 前的结论与执行决定。

---

## 0. 结论先行

1. **A1：停车规则在 Webots demo 里不可达。** 用真实投影几何（相机 1.7178 m、
   pitch 0、前向 1.72 m、320×180、hfov 1 rad）在 r3c 停车位姿下把一辆
   TeslaModel3Simple 放在自车道与相邻车道、车尾距 ego 原点 2–12 m：
   `distance_m` 在 2–6 m 全部**底边截断并饱和于 7.373 m**，大于
   `stop_distance_m = 5.0`，于是 `obstacles_mps` 最小为 11.865 m/s；
   在导航 8 m/s 上限下**任何距离的前车都不会让车减速**，更不会停。
2. **A2：收尾瞬态是 40–70 mm 的判据死区**，不是“没先判完成”。完成判定确实
   先执行（`basic_planner.py:462`），但第 3365/3366 行 progress 为
   23.460921 / 23.495420，阈值 23.5，差 39.1 mm / 4.6 mm；同一时刻观测的
   `lateral_offset_m` 由 +0.000313 翻到 −0.000996，触发
   `observation_lateral_sign_invalid`（`lane_change.py:179-181`）。
   `lane_change_hold_reason` 写 `observation_missing` 是因为桥把被拒观测
   **丢成 None 且不传原因**（`navigation_planner_bridge.py:437-445`，
   `basic_planner.py:744-745`）。
3. **A3：两个 oracle 的分歧主要是 trace 契约缺口 (a)**，其次是 oracle 同构
   缺陷 (b)；没有任何一条是真实未授权越线 (c)。第 3367 行车身越线 margin
   −2.7449 m，但该边的跨越发生在 EXECUTING 阶段，analyzer 因
   `completed_identities` 恒空而误判；verifier 的稳定窗要求
   `route_epoch == 1`，而完成后 1133 行 `route_epoch` 全为 null，导致该
   oracle 在当前契约下**结构性不可满足**。
4. **A4：坐标系只改了一半**（见第 4 节）。除 `GroundPlaneDistanceEstimator`
   外的所有像素→地面投影仍以相机地面点为原点，而
   `types.py` 的 `Detection` docstring 声称与 `LaneResult` 共用约定。
5. **B2（近场 fail-closed 停车）判定为 BLOCKED**，依据是第 3 节的离线预演：
   按提示词要求的“深度区间两端投影并集 + 全站点走廊”规则，
   GRID_PARKED_006 在上一轮 run 的 t = 31.79–36.49 s（471 个底边截断周期）
   **全部触发停车**；而放弃并集（只在上界站点取横向区间）会漏掉近处侧向
   偏置的真实前车。两种都不满足“路边车不误停 + 真实前车会停”，因此本轮
   只实现 perception 侧的诊断字段，不实现 planner 侧的 fail-closed 停车，并把
   几何证据与跟踪方案交维护者决定。**没有为了让验收通过而削弱任何一边。**

---

## 1. A1 停车规则可达性表

脚本：`a1_reachability.py`（复用上一轮 `analysis_a3.py` 的投影代码与
`probe/probe_record.json` 的实测外参；离线，无 Webots、无检测器）。
输出：`a1_reachability_before.json` / `a1_reachability_after.json`、
`a1_before_stdout.txt` / `a1_after_stdout.txt`。

位姿：r3c 停车点（probe ego 位置 `(-154.857390, -67.987574)`，冻结路径
终点 5.009 m）。车辆模型：TeslaModel3Simple 碰撞盒 4.5 × 1.8 m，含 z = 0.021
轮胎接地点。列含义：`clip(b/l/r)` = 底/左/右截断；`old_m` = 旧标定
（1.40 m / offset 0）；`new_m` = 新标定（1.7178 m / +1.72 m）；`v25/v8/v5`
= `_speed_from_obstacles` 在巡航 25/8/5 m/s 下的输出；`ovl_ext` = 把路径沿
末段切线延长到 14 m 后的 `_obstacle_overlaps_path`（记录路径止于 5.009 m，
直接判定必然 fail-closed，故补这一列）；`gt_vis` = 新的
`ground_contact_visible`。

| lane | d_m | bbox_px | clip | old_m | new_m | new_lat | ovl_ext | v25 | v8 | v5 | gt_vis |
|---|---|---|---|---|---|---|---|---|---|---|---|
| ego | 2 | [0, 131.6, 319, 179] | 111 | 4.607 | **7.373** | [-3.069, 3.088] | 1 | 11.865 | 3.797 | 2.373 | False |
| ego | 3 | [0, 124.41, 319, 179] | 111 | 4.607 | **7.373** | [-3.069, 3.088] | 1 | 11.865 | 3.797 | 2.373 | False |
| ego | 4 | [44.39, 119.33, 275.61, 179] | 100 | 4.607 | **7.373** | [-2.231, 2.231] | 1 | 11.865 | 3.797 | 2.373 | False |
| ego | 5 | [79.64, 115.56, 240.36, 179] | 100 | 4.607 | **7.373** | [-1.551, 1.551] | 1 | 11.865 | 3.797 | 2.373 | False |
| ego | 6 | [98.41, 112.65, 221.59, 179] | 100 | 4.607 | **7.373** | [-1.189, 1.189] | 1 | 11.865 | 3.797 | 2.373 | False |
| ego | 7 | [110.08, 110.33, 209.92, 166.49] | 000 | 5.361 | 8.298 | [-1.121, 1.121] | 1 | 16.488 | 5.276 | 3.298 | True |
| ego | 8 | [118.03, 108.45, 201.97, 154.31] | 000 | 6.376 | 9.543 | [-1.121, 1.121] | 1 | 22.716 | 7.269 | 4.543 | True |
| ego | 10 | [128.17, 105.56, 191.83, 138.78] | 000 | 8.406 | 12.034 | [-1.121, 1.121] | 1 | 25.0 | 8.0 | 5.0 | True |
| ego | 12 | [134.36, 103.45, 185.64, 129.29] | 000 | 10.436 | 14.525 | [-1.121, 1.121] | 1 | 25.0 | 8.0 | 5.0 | True |
| adj | 2 | [0, 131.6, 0.69, 179] | 110 | 4.607 | **7.373** | [3.075, 3.088] | 0 | 11.865 | 3.797 | 2.373 | False |
| adj | 3 | [0, 124.41, 28.26, 179] | 110 | 4.607 | **7.373** | [2.543, 3.088] | 0 | 11.865 | 3.797 | 2.373 | False |
| adj | 4 | [0, 119.33, 47.69, 179] | 110 | 4.607 | **7.373** | [2.168, 3.088] | 0 | 11.865 | 3.797 | 2.373 | False |
| adj | 5 | [0, 115.56, 62.12, 179] | 110 | 4.607 | **7.373** | [1.889, 3.088] | 0 | 11.865 | 3.797 | 2.373 | False |
| adj | 6 | [0, 112.65, 73.27, 179] | 110 | 4.607 | **7.373** | [1.674, 3.088] | 0 | 11.865 | 3.797 | 2.373 | False |
| adj | 7 | [0, 110.33, 82.14, 166.49] | 010 | 5.361 | 8.298 | [1.749, 3.593] | 0 | 16.488 | 5.276 | 3.298 | True |
| adj | 8 | [0, 108.45, 89.36, 154.31] | 010 | 6.376 | 9.543 | [1.887, 4.274] | 0 | 22.716 | 7.269 | 4.543 | True |
| adj | 10 | [4.36, 105.56, 100.42, 138.78] | 000 | 8.406 | 12.034 | [2.098, 5.481] | 0 | 25.0 | 8.0 | 5.0 | True |
| adj | 12 | [34.64, 103.45, 108.48, 129.29] | 000 | 10.436 | 14.525 | [2.253, 5.481] | 1 | 25.0 | 8.0 | 5.0 | True |

与前保险杠（3.6775 m 前悬）的关系：车尾 2 m ⇒ 间隙 −1.68 m（已进入车身），
4 m ⇒ 0.32 m，6 m ⇒ 2.32 m。也就是说**保险杠间隙 0.32 m 的车在 demo 里也只
换来 11.865 m/s 的限速**。

三条结论：

* 近场盲区 `h / tan(vfov/2) = 5.593 m`，加 1.72 m 偏移后距离饱和在
  **7.373 m**（不是上一轮报告的 7.31 m：那是 y_max = 179 与 180 的差别）。
* 饱和距离 7.373 m > `stop_distance_m = 5.0` ⇒ 2–6 m 的前车**永不触发停车**；
  `_speed_from_obstacles` 的下限 11.865 m/s 高于导航上限 8 m/s ⇒
  **连减速都不可见**。这与上一轮 trace 中 0/4500 个周期 `obstacles_mps ≤
  target_speed_mps`、最小 11.89 m/s 完全一致。
* 底边截断时横向区间在饱和站点求得：车越近，真实横向区间越窄、越靠轴线，
  但报告的区间按 7.373 m 缩放，因此**内边界偏外**（对侧向偏置的近处目标不安全），
  这正是 B2 要解决的问题。

## 2. A2 收尾瞬态根因

详细推导、逐行数据与行号见 `A2_A3_TRACE_CONTRACT.md`（同目录）与复算脚本
`a2_progress.py`。要点：

1. **执行顺序不是问题。** 一个周期内：控制器先 `pop_completed_change_edge()`
   （`group2_demo.py:1443-1448`）→ 桥复核观测与边身份
   （`navigation_planner_bridge.py:408-436`）→ `planner.plan()`；planner 的
   EXECUTING 分支**先判完成**（`basic_planner.py:462`）**再判 hold**
   （`basic_planner.py:475-479`）。
2. **完成判定返回 False，差 39.1 mm / 4.6 mm。** progress 23.460921 /
   23.495420 vs 阈值 `length − 1.5 = 23.5`（`basic_planner.py:929`）。
   横向误差 0.000884 / 0.002159 m，远在 1.5 m 容差内，说明收尾段完全由纵向
   progress 决定。
3. **死区。** 观测 `lateral_offset_m` 在 progress 23.425593 → 23.460921 之间
   由 +0.000313 翻到 −0.000996，触发 `observation_lateral_sign_invalid`
   （`lane_change.py:179-181`）；而完成还差 0.039–0.074 m，按 3.5 m/s ≈
   0.011–0.021 s，即 1–2 个周期，与实测 2 个 HOLD 周期吻合。
4. **hold_reason 误标。** 桥把被拒观测置 None（`navigation_planner_bridge.py:437-438`）
   并以无观测形式调用 planner（439-440），planner 对 None 直接返回
   `observation_missing`（`basic_planner.py:744-745`），且该值被
   `_update_lane_change_hold` 锁存（787-789）。真实原因只留在桥的 gate 字段。
5. **完成周期满刹车来自桥。** `_finish_active_change` 在
   `navigation_planner_bridge.py:348` 返回 `_empty_path`（259-264）；
   该行 `speed_limit_sources.lane_change_hold = false`、`planned_local_path_m = []`
   可证不是 planner 发的。
6. **完成证据被拆两行**：完成周期有身份无反馈，下一行有反馈无身份，这是
   第 3 节全部误判的根。

## 3. A3 oracle 归属

| 行（1-based） | analyzer 期望 / 结果 | verifier 期望 / 结果 | 归属 |
|---|---|---|---|
| 3365 / 3366 | EXECUTING 且身份一致 ⇒ 无 invariant；计入 held | 既非 accepted 行也非 feedback 行 ⇒ 不参与 | (a) hold_reason 误标 |
| 3367 | 有身份 + 越线 + 无完成证据 ⇒ `unauthorized_body_crossing`（margin −2.7449 m） | 不参与 | (a)+(b)：完成证据缺字段，analyzer 无法把“越线”与“刚完成”关联；**不是 (c)** |
| 3368 | 身份 None ⇒ 不进 by_identity；`completion_feedback_identity_mismatch` 被空转 | `route_epoch == 1` 不满足 ⇒ feedback_rows = 0 | (a) 完成后不再带路线身份 |
| 3369 | 无身份无反馈 ⇒ 全部跳过 | 稳定窗要求 `route_epoch == 1` ⇒ 每行清零 | (a) 同上 |

判定：**不允许以“放宽 oracle”作为答案**。本轮的修法是补 trace 契约，并让两个
oracle 接受同一条证据（见第 5 节 B4），而 `unauthorized_body_crossing` 的
判据本身**未改动**：没有完成证据的越线仍然会被抓（
`tests/unit/test_issue29_completion_endgame.py::test_analyzer_still_catches_an_unauthorized_crossing`）。

## 4. A4 坐标系审计（摘要）

完整表格（10 张、含每个生产方/消费方的 文件:行号、原点、是否含 offset）见
`A4_FRAME_AUDIT.md`。摘要：

| 生产方 | 位置 | 原点（改动前） | 改动后 |
|---|---|---|---|
| `LaneResult` 中心线/边界 | `lane.py:64-136`（`_pixel_to_local_ground`） | 相机地面点 | **车体原点**（`camera_forward_offset_m`，默认 0） |
| `LaneResult`（多任务/深度车道） | `multitask_road.py:459-469`、`deep_lane.py:139-147` | 相机 | 车体（继承上者） |
| `HazardFilter` 走廊站点 | `hazard.py:62-70` | 相机 | 车体 |
| `StopLineDetector.distance` | `stop_line.py:49-58` | 相机 | 车体 |
| `Detection.distance_m` | `distance.py:134` | 车体（上一轮已改） | 车体（不变） |
| overlay 反投影 | `group2_demo.py:458-565` | 车体输入当相机用 | 先减 offset |
| 适配器发布 | `adapters/webots/adapter.py:342-344` | 已发布 1.72 m | 不变 |

消费方（`basic_planner.py`）：`_obstacle_overlaps_path`（1473-1512）、
`_obstacle_overlaps_lane`（1514-1561）、`_boundary_lateral_at_forward`
（1563-1598）都把 `distance_m` 当车体站点用；`_select_base_path` 退回
`lane.centreline` 时同理。改动前这是**混帧比较**：站点相差 1.72 m，横向偏差
≈ 1.72 × |dy/dx|（直道 0，R = 25 m 弯道在 10 m 站点约 0.69 m）。

#21 视觉车道带契约（`lane_change_observation.py:781-888`）：
`VISUAL_BAND_STATIONS_M = (5, 10, 15)`，视觉中心线（原相机系）与地图车道
（车体系）在“同一前向站点”比较。改动后视觉侧 +1.72 m，站点语义与地图一致；
直道影响 ≈ 0，弯道横向取值减少 ≈ 1.72 × |dy/dx|。**判定是否翻转**：
换道段道路切线恒为 π/2、ego 航向误差 ~0.02–0.14 rad，故 5/10/15 m 站点的
横向变化在 0–0.24 m 量级，而 `VISUAL_BAND_LIMIT_M = 1.0`；另因最小可投影
前向由 5.65 m 抬到 7.37 m，5.0 m 站点在改动前后**都不能**被插值包住（有效
站点恒为 10/15 两点，等于 `VISUAL_BAND_MIN_SAMPLES = 2`），因此本轮不改变
样本集合、也不调任何参数；该“零余量”问题作为待决事项记录（第 6 节）。实测
确认见阶段 C 的 `visual_band_*` 字段。

## 5. 进入阶段 B 的决定

* **B1 采用方案 1**（共享投影函数加 offset，所有生产方与消费方统一到车体系）。
  理由：与 `types.py` 的既有 docstring 一致，改动集中在一个函数 + 一个元数据
  字段，且默认 0.0 让 CARLA/highway-env 逐位不变；方案 2 需要在每个消费点
  再做转换，正是本轮要消除的“两套约定”。
* **B2 只做 perception 诊断**（`ground_contact_visible` / `truncated_left/right`
  + planner 的 `last_obstacle_nearest` 诊断字段），**planner 的 fail-closed
  停车判定为 BLOCKED**。离线预演（`b2_preview.py`，结果 `b2_preview.json`）：
  上一轮 run 的 t = 27–37 s 中，GRID_PARKED_006 有 471 个周期底边截断
  （t = 31.79–36.49 s），按“深度区间两端并集 + 全站点走廊”规则**471/471
  全部触发停车**；触发几何见 `b2_preview.json` 的 `wedge_k` 与
  `rule_wedge_lane_corridor.hits`（例：t = 31.79 s，bbox
  `[0, 111.53, 127.25, 179]`，k ∈ [0.112, 0.546]，在站点 3.678 m 处映射到
  横向 [0.219, 1.069] m，而走廊为 [−2.268, 1.932] m）。同一份数据里
  “只在上界站点取横向区间”（不加并集）虽不误停（`ovl_ext = 0`），却会漏掉
  4 m 前、侧向偏置 1.5 m 的真实前车（其上界站点区间为 [1.94, 4.02]，
  走廊 [−2.7, 1.5]）。
* **B3/B4** 按 A2/A3 的结论实现（见第 6 节与 `ACCEPTANCE.md`）。

## 6. 待决事项（只记录，本轮不改）

1. `stop_distance_m = 5.0` 现在按后轴计算，对应**前保险杠间隙
   5.0 − 3.6775 = 1.32 m**（上一轮按相机系约 3.04 m）。是否改为按保险杠间隙定义？
2. 近场盲区 5.593 m + 导航限速 8 m/s ⇒ 5–10 m 的减速区间在 Webots 中基本无效
   （A1 表：任何距离的 `obstacles_mps` ≥ 11.865，除非另有规则）。
3. 截断导致的侧向偏差（ROOT_CAUSE §4，约 1.1 m）与近场 fail-closed 的不可判定性：
   建议另开 issue，方案是 DeepSORT 跟踪 + ego 里程计外推“上一次可见接地点”，
   用跟踪到的地点而不是当帧 bbox 决定近场是否存在障碍。
4. `VISUAL_BAND_STATIONS_M` 的 5.0 m 站点在两种坐标下都不可插值，有效样本恒为
   2 个、无余量（`VISUAL_BAND_MIN_SAMPLES = 2`）。
