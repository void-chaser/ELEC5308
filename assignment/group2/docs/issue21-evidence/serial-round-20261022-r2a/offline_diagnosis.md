# Issue #21 离线诊断：12° 航向拒绝（长运行 city-lane-completion-long-20261022-a）

- 轮次：serial-round-20261022-r2a
- 数据源（只读）：`docs/issue22-evidence/runs/city-lane-completion-long-20261022-a/`，场景 `open_lane_F_left`（**不得**改名为 Issue #21 的运行）。
- 复算依据：`ego_trace.jsonl`（2,573 行，t=0.01 到 25.73 s）、`navigation/current_route.json`、`scenario.json`、`scenario_manifest.json`、`publisher_packets.jsonl`、`supervisor_runtime.jsonl`、当前 world/policy/waypoint graph。
- 本轮未启动 Webots；下文所有数字都来自离线复算或旧记录直接字段。
- 场景指纹与当前工作区一致（`scenario.json.scene` 与实测 SHA-256 逐字相同）：world `a9de04d7...`、policy `753648b7...`、导航图 `e0165de2...`。

## 0. 结论（TL;DR）

**判定 (a)：车辆在正确跟踪冻结轨迹，旧门槛把合理的执行姿态误判为"方向不兼容"。** 候选修复方向正确，**保留**，并补一条用旧长运行真实数值构造的回归测试（§11）。

- 13.20 s 的 ego 距冻结 quintic 轨迹只有 **0.10 m** 横向误差；整段执行（10.03 到 25.73 s）最大 0.12 m。
- 13.20 s 的 ego 航向 102.0276°，比目标车道切线（90.0000°）多 **12.0276°**，恰好越过 `MAX_EGO_HEADING_ERROR_RAD = 12°`（前一周期 13.19 s 为 11.9913°）；但同一进度处冻结轨迹本身要求 **13.7468°**，即车辆只落后期望航向 **1.719°**。
- 旧门槛的参考量是"裸车道切线"，与执行相的期望姿态相差 13.75°；所以只要车辆按计划横越，**必然**在进度约 9.2-10.2 m 之间被旧门槛拒绝（航向误差以 3.63°/s 增长）。
- 拒绝后无法恢复：航向门每步用同一姿态重算，停住的车不能自转，误差永久 >=12.03°；冻结轨迹进度停在 44%，完成条件要求约 23.5 m。因此永久停车是状态机死锁，不是危险工况。
- 12.97 s 的 `visual_map_conflict` 是**旧的"仅比对源车道"规则在执行相被套用**（已由运行期字节码证明，§5），20 ms 内自愈，不是本次停车的原因。
- `observation_timestamp_invalid` 是**派生字段**：拒绝后 builder 返回空观测（`observation_timestamp_s=None`），planner 的 `denial_reason()` 就报它；当时 `packet_age_s=0.01`、`coverage_valid=True`，不存在过期。该字段确实会误导，见 §6（本轮不改代码，列后续项）。

## 1. 方法与可复算边界

复算脚本（本轮，位于工作区未跟踪目录 `.issue21-diag-r2a/`，非交付物）：

- 用**当前** waypoint graph 对每个周期重算：源/目标车道最近线段投影站位 `s`、切线航向、指向车道中心的横向偏移。
- 期望航向偏移用 `lane_change_observation._expected_active_heading_offset_rad()` 的解析式，进度原点取 trace 的 `execution_start_source_road_s_m = 42.549471 m`。
- 冻结轨迹几何用 trace 的 `frozen_world_path_m`（26 点）数值求导，与解析式逐段比较。
- 旧 trace **没有** `ego_heading_error_rad`、`source/target_lane_tangent_rad`、`expected_heading_offset_rad`、`perception_age_s`、`visual_lane_result_age_s`、`observation_constructed`、`visual_source_max_delta_m` 等字段（这些是候选修复之后才加进 trace 的）。因此：

| 量 | 来源 | 标注 |
|---|---|---|
| ego 位姿/速度/航向、`execution_start_source_road_s_m`、`packet_age_s`、`coverage_valid`、`builder_denial_reason`、`final_gate_*`、`planner_state`、控制输出 | trace 直接字段 | 原始 |
| 源/目标投影站位、两条切线、横向偏移、进度、期望航向偏移、航向误差（两种参考） | 用 graph + 位姿 + 冻结轨迹复算 | 复算 |
| 视觉检测中心线、视觉置信度、视觉年龄 | 旧 trace 未记录 | **不可从旧记录复算** |
| 感知频率在运行当时是否 100 Hz、是否有年龄门控 | 旧 trace 无感知字段；由运行期字节码反推 | 已证明（§5） |

## 2. 关键周期表

角度单位为度，正=左。`progress` 是源车道站位相对执行起点的有向进度（F 为正），`u`=progress/25。两条车道切线在本路段**恒为 90.0000°**（36 个 waypoint 全部 90.0000°），车道中心间距 3.5 m（36 组全部 3.500 m），因此不存在源/目标选错车道或 F/B 号志翻转造成的切线差。

| t (s) | planner | builder reason | gate (result / reason) | x, y (m) | heading (deg) | speed (m/s) | src_s / tgt_s (m) | progress u | tangent src/tgt (deg) | expected offset (deg) | heading - tangent (deg) | heading - tangent - expected (deg) | lateral offset (m) | frozen s / cross-track (m) | obs ts / age (s) | packet age (s) | coverage | target speed / steer / throttle / brake | completion |
|---:|---|---|---|---:|---:|---:|---|---:|---|---:|---:|---:|---:|---|---|---|---|---|---|
| 10.03 | EXECUTING | - | accepted / planner_accepted_exact_edge | -151.750, -84.451 | 89.991 | 0.942 | 42.549 / 42.549 | 0.000 | 90.000 / 90.000 | 0.000 | -0.009 | -0.009 | 3.500 | 0.00 / 0.00 | 10.02 / 0.01 | 0.01 | True | 5.00 / +0.0995 / 0.800 / 0.000 | None |
| 12.97 | EXECUTING | visual_map_conflict | denied / observation_timestamp_invalid | -152.612, -75.182 | 101.080 | 4.383 | 51.818 / 51.818 | 0.371 | 90.000 / 90.000 | 12.876 | +11.080 | -1.795 | 2.638 | 9.27 / 0.08 | - / - | 0.01 | True | 0.00 / +0.1098 / 0.000 / 1.000 | None |
| 12.99 | EXECUTING | - | maintained / - | -152.628, -75.099 | 101.174 | 4.209 | 51.901 / 51.901 | 0.374 | 90.000 / 90.000 | 12.967 | +11.174 | -1.793 | 2.622 | 9.35 / 0.08 | 12.98 / 0.01 | 0.01 | True | 5.00 / +0.1099 / 0.395 / 0.000 | None |
| 13.02 | EXECUTING | visual_map_conflict | denied / observation_timestamp_invalid | -152.653, -74.974 | 101.308 | 4.239 | 52.026 / 52.026 | 0.379 | 90.000 / 90.000 | 13.098 | +11.308 | -1.790 | 2.597 | 9.48 / 0.08 | - / - | 0.01 | True | 0.00 / +0.1070 / 0.000 / 1.000 | None |
| 13.05 | EXECUTING | - | maintained / - | -152.677, -74.855 | 101.439 | 3.977 | 52.145 / 52.145 | 0.384 | 90.000 / 90.000 | 13.221 | +11.439 | -1.782 | 2.573 | 9.60 / 0.09 | 13.04 / 0.01 | 0.01 | True | 5.00 / +0.1073 / 0.512 / 0.000 | None |
| **13.20** | EXECUTING | **vehicle_or_lane_direction_incompatible** | denied / observation_timestamp_invalid | -152.798, -74.276 | **102.028** | 3.849 | 52.724 / 52.724 | 0.407 | 90.000 / 90.000 | **13.747** | **+12.028** | **-1.719** | 2.452 | 10.17 / **0.10** | - / - | 0.01 | True | 0.00 / +0.0960 / 0.000 / 1.000 | None |
| 25.73（最终停车） | EXECUTING | vehicle_or_lane_direction_incompatible | denied / observation_timestamp_invalid | -152.980, -73.450 | 102.817 | 0.000 | 53.550 / 53.550 | 0.440 | 90.000 / 90.000 | 14.306 | +12.817 | -1.489 | 2.270 | 11.00 / 0.12 | - / - | 0.01 | True | 0.00 / +0.1145 / 0.000 / 1.000 | None |

补充周期（相邻判定边界）：

- 13.19 s：`heading - tangent = 11.9913°`，仍被接受（`maintained`）；13.18 s 到 13.20 s 的变化率 3.631°/s。12° 的越界量为 **+0.0276°**。
- 拒绝后执行段最大修正误差 |heading - tangent - expected| = **1.7952°**（12.97 s），整条尾部（含停车）最大 1.7952°，从未接近 12°。

![轨迹与航向误差](trajectory.svg)

图：Panel A 为路径坐标系（纵=冻结路径进度，横=相对源车道中心的横向偏移），实际轨迹与冻结 quintic 最大偏差 0.10 m；Panel B 为世界坐标放大（ego 轮廓 + 航向）；Panel C 为两种参考下的航向误差时间序列，只有旧参考越过 12°。

## 3. Q1 航向：三者取一，判定 (a)

**已证明（数值 + 几何）。**

1. 参考量错位：13.20 s `heading - target_tangent = +12.0276°`，而同一 `progress = 10.174 m`（u=0.407）处冻结轨迹的切线相对车道切线为 13.7468°，两者差 1.719°。
2. 车辆确实在轨迹上：把 ego 位姿投到 `frozen_world_path_m` 上，横向偏差 0.10 m；沿轨迹进度 10.17 m，与源车道投影进度 10.174 m 相差 0.004 m。也就是说路径坐标 (s, 横向) 两轴都对得上。
3. 横越方向正确：左换道应使航向从 90° 向 103.7° 增加；观测从 89.991°（起点）单调增到 102.028°（13.20 s）、102.817°（停住），**符号与幅度都朝目标车道**，且比期望略小（欠转 1.7°），属跟踪滞后而非过偏。
4. 排除 (b) 投影/坐标系错误：源、目标两条车道切线全段都是 90.0000°，两条车道的投影站位在每个周期完全相等（差值 <1e-4 m），横向偏移符号与场景 `lane_tangent_xy`（约 pi/2）一致；F 方向、left 侧、目标车道在 -x 侧（x 从 -151.75 到 -155.25），与 heading 增大方向一致。**没有**符号翻转或选错车道的空间。
5. 排除 (c) 跟踪偏离：若控制/增益有问题，横向误差应随进度放大；实测 0.00 到 0.08 到 0.10 到 0.12 m（25.7 s 内单调但极小），并且 13.20 s 之后仍沿轨迹延伸 0.83 m 才停。**拒绝时车辆并未偏离轨迹。**

结论比例：**100% (a)**。(b) 的反证是"两条切线完全相同、两投影站位相同"：如果这里是投影或符号错误，两条切线与站位不可能同时自洽到 1e-4。

## 4. Q2 候选修复公式与真实冻结轨迹是否一致

**已证明：一致，最大偏差 0.0247°。**

- 冻结轨迹由 `LaneChangePlanner.plan()` 生成：`y(x) = offset * (10u^3 - 15u^4 + 6u^5)`，`u = x/L`，`L = lane_change_length_m = 25.0`（`src/group2_autonomy/planning/lane_change.py:171-184`），`offset = observation.lateral_offset_m`（实测 3.4999 m）。
- `_expected_active_heading_offset_rad()` 用 `atan(3.5/25 * (30u^2 - 60u^3 + 30u^4))`，峰值 `atan(1.875*3.5/25) = 14.7083°`。
- 对 `frozen_world_path_m` 的 25 段做数值求导，在**路径 x 进度**（不是弧长）处与解析式比较：最大偏差 **0.0247°**，平均 0.0151°（逐点：x=0.5 为 +0.019°，x=10.5 为 -0.024°，x=20.5 为 -0.006°）。远小于 1°，无需解释项。
- 路径尺度自洽：冻结路径横向跨度 3.4958 m（= 3.4999 的旋转投影 - 起点航向 1.62e-4 rad 的 x 分量），与 `LANE_CENTER_SPACING_M = 3.5` 一致；`LANE_CHANGE_TRAJECTORY_M = 25.0` 与 planner 的 `lane_change_length_m = 25.0` 一致；车道中心间距实测 36 组全部 3.500 m（builder 的 `adjacent_lane_center_spacing_invalid` 门槛 ±0.3 m 有 3.2 m 余量）。
- **进度原点必须用 `execution_start_source_road_s_m`（42.549471），不能用 `request_source_s`（47.5429）**：两者差 4.994 m（ego 在换道边标称起点前 4.99 m 被授权，正好落在 `MAX_NEW_CHANGE_EDGE_DISTANCE_M = 5.0` 窗口内）。若误用 `request_source_s`，13.20 s 的期望偏移会算成 6.47°，修正误差变成 +5.56°：虽然仍在 12° 内，但会把"实际欠转 1.7°"夸大成 5.6°，并在轨迹后半段（真实 u 约 0.6-0.9）严重低估所需偏航。当前代码优先取 `execution_start_source_road_s_m`（`lane_change_observation.py:786-795`），**与 BasicPlanner 冻结时的真实起点一致**（冻结路径第 0 点 = 10.03 s 的 ego 位置 (-151.7501, -84.4505)，误差 1e-4 m）。
- 残余边界（**假设，需记录**）：解析式的 x 轴是执行起点车头方向，比较基准是目标车道切线。本次两者差 **-0.0093°**（起点航向 89.9907°），可忽略；但入口门允许执行前偏差到 12°，届时解析式会低估期望偏移约 delta。以实测跟踪滞后 1.7-2.0° 计，当 delta 大于约 10° 时可能出现"正确跟踪却被拒"的边界情形。当前场景不触发，本轮不改；若后续出现，正解是把冻结起点航向写进请求，而不是放宽 12°。

## 5. Q3 12.97 s / 13.02 s 的 visual_map_conflict 为何早于航向拒绝

**机制已证明（运行期字节码）；视觉侧数值不可从旧记录复算；结论：旧规则在执行相套用了执行前不变量，属误报，20 ms 自愈。**

证据 1（运行期代码，决定性）：`examples/webots_demo/controllers/group2_demo/__pycache__/lane_change_observation.cpython-314.pyc` 的头部记录源文件 mtime `2026-10-21 12:53:26Z`、源文件大小 **47,988 B**；当前源文件 52,406 B、mtime `2026-10-22 01:21:25Z`。长运行的 trace 写于 `2026-10-22 00:15:08Z`（创建）到 `00:21:55Z`（最后一次写）。即**运行期源码早于候选修复约 1 小时**。反汇编该 pyc 的 `TargetLaneObservationBuilder.build`：

    825  LOAD_GLOBAL  _sample_visual_conflict
    826  LOAD_FAST    lane_result
         LOAD_FAST    source_nodes           <-- 只与源车道比较
         LOAD_FAST    state
         LOAD_ATTR    self.minimum_lane_confidence
    825  CALL 4
         TO_BOOL
         POP_JUMP_IF_FALSE -> L159          <-- 没有 active_change 例外
    828  LOAD_CONST   'visual_map_conflict'

运行期**没有** `not active_change or ...` 的目标车道例外，也没有 `_expected_active_heading_offset_rad`（同一 pyc 里 `'quintic'`、`'expected_heading_offset_rad'` 均不存在）。所以 12.97 s 的视觉判定是"视觉中心线必须与源车道一致"。

证据 2（几何量级）：把两条车道的 map 中心线投影到 ego 坐标系（`to_vehicle_frame`），在 5/10/15 m 前向处：

| t (s) | ego heading | 源车道中心线（左正）@5/10/15 m | 目标车道中心线 @5/10/15 m | 两条车道间距 |
|---:|---:|---|---|---:|
| 12.90 | 100.74° | -1.71 / -2.82 / -3.93 m | +1.73 / +0.62 / +0.07 m | 3.44-3.99 m |
| 12.97 | 101.08° | -1.74 / -2.88 / -4.02 m | +1.70 / +0.56 / -0.02 m | 3.43-4.01 m |
| 13.02 | 101.31° | -1.75 / -2.92 / -4.09 m | +1.68 / +0.51 / -0.07 m | 3.43-4.01 m |
| 13.20 | 102.03° | -2.42 / -3.04 / -4.28 m | +1.62 / +0.38 / -0.86 m | 3.42-4.04 m |
| 25.73 | 102.82° | -2.50 / -3.82 / -4.48 m | +0.91 / +0.25 / -1.07 m | 3.41-4.07 m |

ego 已横移 0.86 m、偏航 11° 时，源车道中心线在 10-15 m 处落在 ego 轴右侧 2.9-4.0 m，而目标车道中心线落在轴附近（+0.6 到 -0.1 m）。任何沿车轴方向拟合的视觉中心线，只要锁定目标车道，与源车道的差就会 >=1 m（`VISUAL_CONFLICT_LIMIT_M`），于是必然报冲突。这正是旧规则在执行相的相位错误。

证据 3（时序，支持视觉结果逐帧抖动）：冲突只出现在 12.97 与 13.02 两个周期（间隔 50 ms），12.90-12.96、12.99、13.05-13.17 都正常；13.20 s 起 `builder_denial_reason` 固定为航向原因，因为**航向门在视觉门之前**（`lane_change_observation.py:805` 早于 `:902`），一旦航向先失败，视觉门不再被评估。这解释了视觉冲突在 13.20 之后消失，也说明它只是 2 个周期的瞬态。

**不可从旧记录复算**：视觉中心线、置信度、锁定了哪条车道、以及当时是否 100 Hz 无年龄门控（旧 trace 无 `perception_*`、`visual_*` 字段）。因此"那两帧视觉锁在目标车道"是**假设**（由证据 2 的几何与证据 1 的规则共同支持），"旧规则在执行相不合法"是**已证明**。

与当前契约对照：`test_active_change_vision_may_lock_onto_target_lane_but_not_neither` 要求执行相源或目标任一匹配即通过、两者都不匹配才拒绝，与上述机制一致，方向正确。

## 6. Q4 observation_timestamp_invalid 是过期还是派生

**已证明为派生，且已排除积压伪影。**

- 代码路径：`build()` 在航向门 `return result()`（`lane_change_observation.py:805-808`），返回的 `TargetLaneObservation` 里 `observation_timestamp_s = None`（第 604 行）；bridge 把它当普通观测交给 `LaneChangePlanner.denial_reason()`，后者在 `lane_change.py:100-102` 看到 stamp 非有限数就返回 `"observation_timestamp_invalid"`。也就是说：**不是观测过期，而是没有构造出观测**。
- 数据佐证：13.20 s 与最终停车周期 `packet_timestamp_s = 13.19 / 25.72`、`packet_age_s = 0.01`、`coverage_valid = True`、`packet_rejection_reason = None`；`observation_age_s = None`（因为 observed_at 为 None）。真值链路是新鲜的。
- 积压伪影排除：本长运行全程只有 **1** 个周期的 `packet_age_s > 0.05`：t=2.01 s、age=2.0 s、`sequence=0`，即第一包在 2 s 后才首次被读走（启动瞬态，`truth_snapshot_stale_or_future`）。t=5.40-5.60 的每一行都是 `packet_age_s=0.01`、`coverage_valid=True`，**没有** 5.5 s 积压行；`coverage_valid=False` 只出现在 t<=2.01 s（201 行）。12-14 s 窗口与 13.20 s 的判定与包年龄无关。
- 结论：字段**确实误导**（读者会以为是新鲜度问题）。信息没有丢失，因为 trace 同时写了 `builder_denial_reason`。**本轮不改代码**（属诊断可读性，不是安全缺陷；改动会牵动 gate 原因契约与既有断言），列为后续项：在 bridge 里当观测未构造时用 builder 的 denial 覆盖 `last_lane_change_gate_reason`，或在 trace 里对 `final_gate_reason` 加 `derived_from_empty_observation` 标记。

## 7. Q5 失证后为什么一直停车

**已证明：门控相位错误 + 状态机不可自恢复 = 死锁；不是真实危险。**

链路（每步重算，无记忆）：

1. 航向门失败，`build()` 返回空观测 + `vehicle_or_lane_direction_incompatible`。
2. `group2_demo` 只在 denial 为空时把观测交给 planner，于是 `lane_change_observation is None`。
3. `BasicPlanner`（`basic_planner.py:399-408`）令 `lane_change_hold = observation is None or not is_safe(...)`；第 499-506 行把 `target_speed` 置 0 并 `emergency_stop=True`。
4. 车辆以约 3.8 m/s 减速停住（13.20 到约 14.6 s），停在轨迹进度 **11.00 m / 25 m**、距源车道中心 1.23 m、距目标车道中心 2.27 m。
5. 恢复条件 = 重新构造出观测，即旧门要求 `|heading - 90°| <= 12°`，也就是航向回到 (78°, 102°) 区间内。但车已停：速度为 0 时转向不产生偏航，航向固定在 102.82°（误差 12.82°），**条件永远不可满足**。完成条件要求进度 >= 23.5 m，也不可能推进。
6. 于是 `target_speed=0`、`emergency_stop=True`、`completion_feedback=None` 一直保持到 25.73 s（运行被 wall-clock 截断）。

危险工况判定：13.20 s 时 ego 距目标车道中心 2.45 m、在虚线可穿区间 [20,84] m（progress 10.17 m 对应 source_s 52.72，远在区间内）、coverage 完整、前后 15 m 内无目标车道 actor（`front/rear_clear=True`）、横向偏差 0.10 m。**没有需要保留拒绝的危险证据**；拒绝来自参考量选错。

## 8. Q6 速度 1 与 5 m/s 摆动

**部分已证明，具体分支不可从旧记录复算；与换道失败无因果关系，本轮不处理。**

- 取值全谱：`0.0`（1,461 步，含请求前与拒绝后）、`1.0`（545 步）、`5.0`（301 步），以及三段连续斜坡（4.87 到 4.40、3.93 到 3.39、2.69 到 1.88）。
- `5.0` = bridge 的 `navigation_max_speed_mps`，由 `LANE_CHANGE_TEST_MODE=1` 时的 `LANE_CHANGE_TEST_SPEED_MPS=5` 注入（`group2_demo.py:1184-1197`），不是 `CRUISE_SPEED_MPS=25`。
- 斜坡 = `NavigationPlannerBridge._admissible_speed(distance_to_edge)`（`navigation_planner_bridge.py:266-277`，`v = sqrt(2*1.5*(d-4.4975)) - 0.30`）**已证明**：把观测到的 target 反解成到换道边距离，两段纯斜坡的隐含接近速度 1.76 m/s 与 1.55 m/s，与同期 ego 平均速度 1.71 m/s 与 1.41 m/s 一致（误差 <10%），且与 `change_edge_not_imminent`（边距 >5 m）状态同时出现。
- 恰为 `1.0` 的长段 = planner 下限钳制 `MINIMUM_SPEED_MPS = 1.0`（`group2_demo.py:87`），可能来自 `_speed_from_path_curvature`（`basic_planner.py:1011-1017` 的 `max(minimum_speed_mps, ...)`）或 `_speed_from_obstacles`（1131-1134）或 STOP 接近段下限。旧 trace 没有曲率/检测/交通标志字段，因此**具体分支不可从旧记录复算（假设）**。
- 影响：接管发生在 10.03 s、速度 0.942 m/s（比 5 m/s 慢，导致整个换道用 3.2 s 走 10.2 m）；接管后升到 4.4 m/s 并在 12.97 s 达到峰值。它对**航向跟踪没有可见影响**（横向误差 <=0.12 m），只影响时间尺度。因此与本轮失败无关，记录不处理。

## 9. 原因链（逐环节标注）

| # | 环节 | 结论 | 标注 |
|---|---|---|---|
| 1 | 12.97 / 13.02 s 视觉门拒绝 2 个周期 | 执行相套用了仅比对源车道的执行前规则；ego 已横移 0.86 m、偏航 11°，源车道在 10-15 m 处偏 2.9-4.0 m | **已证明**（运行期字节码 + 几何）；具体视觉帧内容**不可复算** |
| 2 | 20 ms 后恢复（12.99 / 13.05 maintained） | 视觉结果逐帧抖动；门是无记忆重算，不是锁存 | **已证明**（trace 时序） |
| 3 | 13.20 s 航向拒绝 | 旧参考=裸切线（90.0000°），实测 102.0276°，越界 +0.0276° | **已证明** |
| 4 | 同一周期其实在轨迹上 | 距冻结轨迹 0.10 m；相对冻结期望只差 -1.719° | **已证明** |
| 5 | 拒绝，空观测，observation_timestamp_invalid | 派生原因，非过期 | **已证明**（代码路径 + packet_age 0.01） |
| 6 | 失证，持续停车 | lane_change_hold 使 target 为 0 而停；恢复条件不可满足 | **已证明**（代码 + 位姿演化） |
| 7 | 速度 1 与 5 摆动 | planner 速度钳制 + 接近边限速 | 值域**已证明**，分支**假设**，影响**已排除** |

## 10. 候选修复结论：保留

**保留**，理由全部来自上面的数字：

1. 相位正确的参考量把 13.20 s 的修正误差从 12.028° 降到 **-1.719°**，整段执行最大 1.795°；而真实错误姿态仍被拒绝（镜像 -25.77°、反向 +166.25°、错侧 -23.75°、过偏 +13°，见 §11 的新测试）。**不是扩大门槛**：`MAX_EGO_HEADING_ERROR_RAD` 仍为 12°，改动只是把参考量从裸车道切线换成冻结轨迹在该进度的切线。
2. 该参考量与真实冻结轨迹的偏差 <=0.025°，与 planner 的 25 m / 3.5 m 参数一致，进度原点选择经数值验证。
3. 视觉门的执行相允许目标车道补丁对应 §5 已证明的相位错误，且保留了"两边都不匹配则拒绝"的契约。
4. 已脱离"仅靠合成测试"的旧状态：本轮补了用旧长运行真实数值的回归测试（§11）。

**保留的边界（写入后续项，不在本轮改代码）**：

- §4 的 delta_start 边界：入口门允许 12°，解析式忽略起点航向偏差；建议后续把冻结起点航向纳入请求，而不是放宽容差。
- §6 的 `observation_timestamp_invalid` 派生原因误导。
- 旧门在执行相一旦失败就不可恢复（§7）；即使参考量修正后不会再触发，仍建议把执行相失败与执行前失败在状态机层区分（执行相失败应允许保持/回退到安全停车并给出可恢复路径，而不是永久 latch 在同一几何条件的重算上）。

## 11. 回归测试（用旧长运行真实数值）

新增于 `examples/webots_demo/tests/test_lane_change_observation.py`：

- `test_real_long_run_1320_heading_refusal_is_a_false_positive`
  - 输入全部取自旧记录：位姿 `(-152.79774057774803, -74.27567241337815)`、航向 `1.780717818 rad`、速度 3.8487、`execution_start_source_road_s_m = 42.549471061478165`、`route_epoch = 1`、`edge_key = 1:5:G_V_B_2_3:F0:00016->G_V_B_2_3:F1:00018:change_left`、`boundary_permission_key = 729306dd...`、`permission_range_m = [20,59]`、`crossing_range_m = [20,84]`；graph 用运行时的 `group2_city_navigation_waypoints.json`。
  - 断言：旧门必失败（`heading - pi/2 = 12.0276° > 12°`）；候选门接受，且 `expected_heading_offset = 13.75° ± 0.05`、`ego_heading_error = -1.72° ± 0.05`、`lateral_offset = 2.452 ± 0.01 m`、观测时间戳 = 13.20；镜像/过偏 +14°/错侧 -10°/反向 +180° 四种仍被拒且 `observation_timestamp_s is None`。
- 既有合成测试保留：`test_active_change_heading_is_checked_against_frozen_trajectory`（F/B × 左右 × 3 个进度）、`test_pre_execution_heading_still_requires_lane_alignment`、`test_active_change_vision_may_lock_onto_target_lane_but_not_neither`。

本轮测试结果：`examples/webots_demo/tests/test_lane_change_observation.py` **48 passed**；全量 `tests` + `examples/webots_demo/tests` **889 passed in 35.24s**（基线 888 + 本测试 1）。Ruff：该文件 10 条既存告警（行 47/133/158/183/220/349 等，全部在本轮插入点之前），**新增行 0 条**。

## 12. 复算产物与复现

- 复算脚本：`.issue21-diag-r2a/analyze.py`、`analyze2.py`、`table.py`、`verify_fix.py`、`plot2.py`、`disassemble_old.py`（工作区未跟踪，不入库）。
- 图：`trajectory.svg`（本目录，Panel A/B/C）。
- 关键数值 JSON：本目录 `diagnosis_metrics.json`。
- 运行期字节码证据：`examples/webots_demo/controllers/group2_demo/__pycache__/lane_change_observation.cpython-314.pyc`（源 mtime 2026-10-21 12:53:26Z、大小 47,988 B）。该 pyc 是本地缓存，不作为交付提交；判据是其头部的 mtime/size 与当前 52,406 B 的差异。

## 13. 单例运行对本诊断的验证（本轮实测，2026-10-22）

离线诊断的预测被真实运行证实：

- 运行 2（`run-normal-F-left-r2/`，时间基准修复后）执行期 ego 航向误差最大 **13.40°**，其中 **3098 个周期 >12°**，全部被"冻结轨迹参考"接受；修正误差最大 **1.78°**，到冻结轨迹最大横向偏差 **0.146 m**（6000 行 trace）。
- 也就是说：**旧门会在真实城市运行中拒绝一条正确跟踪的轨迹**，而新参考把同一条轨迹全程控制在 1.78° 以内。这不是合成测试的推断，是实测。
- 同一运行同时暴露了新的失败点（`visual_map_conflict`，见 `report.md` §7.3 与 `single_run_assertions.md`），它属于同一类"执行相参考量相位错误"，但不在本次候选修复范围内，本轮不改。
