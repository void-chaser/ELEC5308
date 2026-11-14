# Issue #21 serial round 20261022-r2a 报告

- 分支 `fix/post-merge-pr18-followup`，HEAD `e9bb67de029115ac0ad4755f27488c166f9ed9ed`（工作区 147 个未提交/未跟踪条目，HEAD 不代表实现）。
- 本轮只推进 Issue #21：先离线诊断 12° 航向拒绝，再跑 `normal_F_left` 单例。未跑 #22 矩阵，未扩展负例，未提交，Issue 保持开放。
- 交付目录：`docs/issue21-evidence/serial-round-20261022-r2a/`。

## 1. 结论

| 项 | 结论 |
|---|---|
| 12° 航向拒绝根因 | **旧门槛把参考量取成"裸车道切线"**；13.20 s 车辆距冻结轨迹 0.10 m、只比冻结期望落后 1.719°，却被判"方向不兼容"（判定 (a)）。详见 [offline_diagnosis.md](offline_diagnosis.md)。 |
| 候选修复 | **保留**。参考量与真实冻结轨迹偏差 ≤0.025°；真实错误姿态（镜像/反向/错侧/过偏）仍被拒。补了一条用旧长运行真实数值的回归测试。 |
| 本轮新发现 1 | 性能修复引入的**时间基准错误**：换道门用相机时间戳判断真值新鲜度，20 Hz 相机下每 50 ms 有 1 个周期报 `observation_from_future` 并急停。**已修**（改用车辆状态时间）+ 回归测试。 |
| 本轮新发现 2 | 单例运行在**视觉一致性门**上卡住：横越虚线时视觉中心线距两条车道中心各约 2.0-2.9 m，持续报 `visual_map_conflict`（占执行周期 90%）。**未改**，见 §7 与 §8。 |
| 单例运行 | **不通过**（两轮都是 `RUNNER_FAILED / INSUFFICIENT_EVIDENCE`）：路线边与许可身份 PASS，换道完成 INSUFFICIENT_EVIDENCE。失败点明确、证据完整，未扩展矩阵。 |
| 12° 修复的真机验证 | **通过**：run 2 中 ego 航向误差达 **13.40°**（旧门在 12° 就会拒绝），共 3098 个执行周期超过 12°，全部被新参考接受，修正误差最大 1.78°、横向偏差 0.146 m。 |

## 2. 根因证据（12° 航向拒绝）

数据源是 Issue #22 的 `city-lane-completion-long-20261022-a`（**仍按 #22 记录引用**，未改名）。完整推导、逐周期表、字节码证据见 [offline_diagnosis.md](offline_diagnosis.md)，这里只列判定用的数字：

- 13.20 s：`heading - target_lane_tangent = +12.0276°`（前一周期 13.19 s 为 11.9913°，增长率 3.631°/s，越界仅 +0.0276°）；同进度 `progress = 10.174 m`（u=0.407）处冻结 quintic 的切线为 **13.7468°**，所以车辆真实误差是 **-1.719°**。
- 同一周期 ego 到 `frozen_world_path_m` 的横向距离 **0.10 m**（整段执行最大 0.12 m），沿轨迹进度 10.17 m 与车道投影进度 10.174 m 差 0.004 m。
- 源/目标车道切线在整条路上都是 90.0000°（36 个 waypoint），两车道投影站位逐周期相等（<1e-4 m），车道中心间距 36 组全为 3.500 m → **排除**投影/坐标系/选错车道（判定 (b)）。
- 航向从 89.991° 单调增到 102.028°（拒绝）与 102.817°（停住），方向朝目标车道、幅度略小于期望（欠转 1.7°）→ **排除**过偏/控制反向（判定 (c)）。

反证（若 (b) 成立会看到什么）：源/目标切线或站位应出现系统性偏差、或者左右符号与场景 `lane_tangent_xy` 矛盾。两者都没有。

公式一致性：`_expected_active_heading_offset_rad` 与冻结路径数值求导逐段相比，最大偏差 **0.0247°**、平均 0.0151°；峰值 14.7083° 对应 `1.875 × 3.5 / 25`。进度原点必须用 `execution_start_source_road_s_m`（42.549471），用 `request_source_s`（47.5429）会差 4.994 m、把期望偏移算成 6.47°（低估 7.28°）。当前代码的取法正确。

## 3. 候选修复的结论：保留

保留，理由：

1. 把 13.20 s 的修正误差从 12.028° 降到 -1.719°，整段执行最大 1.7952°；`MAX_EGO_HEADING_ERROR_RAD` 仍是 12°，**没有扩大门槛**，只换了参考量。
2. 参考量与真实冻结轨迹偏差 ≤0.025°，与 planner 的 25 m / 3.5 m 参数一致。
3. 真实错误姿态仍被拒：镜像 -25.77°、过偏 +13°、错侧 -23.75°、反向 +166.25°（见 §5 新测试）。
4. 视觉门的"执行相允许目标车道"补丁对应旧代码的相位错误（运行期字节码证明旧代码只比对源车道，见 offline_diagnosis.md §5），保留。
5. **真机验证**：run 2 执行到 13.40° 仍被接受（§7.2）。

保留的边界（后续项，本轮不改）：

- 解析式忽略"执行起点航向相对车道切线的偏差"（本次 -0.0093°）；入口门允许 12°，因此当起点偏差 ≳10° 时可能出现"正确跟踪却被拒"的边界情形。正解是把冻结起点航向写进请求，而不是放宽容差。
- 执行相失证后状态机不可自恢复（永久停车，见 offline_diagnosis.md §7）。

## 4. 本轮改动（只两处）

### 4.1 换道门的时间基准（安全相关，必须修）

- 文件：`examples/webots_demo/controllers/group2_demo/navigation_planner_bridge.py`
- 问题：`plan()` 用 `perception.timestamp`（相机采样时间）作为 `current_time_s` 传给 `_observation_matches_edge` → `LaneChangePlanner.denial_reason()`。性能修复把相机改成 50 ms 周期后，复用的帧比车辆状态旧 0-40 ms，而观测时间戳取 `min(state_time, packet_time)`，于是每 50 ms 有 1 个周期出现 `observation_stamp > camera_stamp + 0.02` → `observation_from_future` → 急停。
- 修法：新增 `gate_time_s = vehicle_state.timestamp`（非有限则回退 `timestamp`），两处 `_observation_matches_edge` 调用改用它；`PlannedPath.timestamp` 仍保持原来的感知时间，不改变其它契约。
- 为什么这不是放松：旧代码把"真值包新鲜度"和"图像采样时间"混在一起；改用规划时钟后，年龄按 `state_time - observation_time` 计算，比原来**更大**（更严），同时消除了"未来"误判。0.15 s 的最大年龄、0.05 s 的状态偏斜门槛均未改。
- 证据：run 1 执行期 1413 个周期中 287 个（20.3%）是 `observation_from_future`，平均速度 0.645 m/s；修复后 run 2 执行期 3413 个周期**0 个**该类拒绝，最大速度 4.555 m/s。

### 4.2 两条回归测试

- `examples/webots_demo/tests/test_lane_change_observation.py::test_real_long_run_1320_heading_refusal_is_a_false_positive`：用旧长运行 13.20 s 的真实位姿/请求/graph 重放，断言旧门必失败、新门接受（`expected_heading_offset = 13.75° ± 0.05`、`ego_heading_error = -1.72° ± 0.05`、`lateral_offset = 2.452 ± 0.01 m`），并断言镜像/过偏/错侧/反向仍被拒。
- `examples/webots_demo/tests/test_navigation_planner_bridge.py::test_lane_change_gate_uses_planning_time_not_camera_time`：相机帧比状态旧 30 ms 时观测仍被接受（修复前会 `observation_from_future`）；同一改动下 0.20 s 的真实过期仍被拒（`observation_stale`）。

## 5. 变更清单（区分来源）

| 来源 | 文件 | 本轮动作 |
|---|---|---|
| 本轮 | `navigation_planner_bridge.py` | 时间基准修复（§4.1） |
| 本轮 | `tests/test_lane_change_observation.py` | 新增真实数值回归测试（§4.2） |
| 本轮 | `tests/test_navigation_planner_bridge.py` | 新增时间基准回归测试（§4.2） |
| 性能修复轮（未改，保留） | `perf.py`、`perception/gating.py`、`perception/pipeline.py`、`perception/runtime.py`、`perception/unified_signs.py`、`core/types.py`、`planning/basic_planner.py`、`adapters/webots/adapter.py`、`group2_demo.py`、`demo_pipeline.py`、`lane_change_truth.py` + 其测试 | 只读；本轮不动 |
| 更早 #21（未改，保留） | `lane_change_observation.py`（候选修复，未跟踪）、`navigation_advisor.py`、`navigation_guidance.py`、`navigation_route_planner.py`、`perception_bridge.py`、`planning/lane_change.py`、`control/basic_controller.py`、`run_issue22_scenario.py`、`issue21_runtime_adapter.py`、`webots_workstation_lock.py`、world/waypoints/policy | 只读；本轮不动 |

本轮**没有**改：12° 阈值、感知周期契约、视觉阈值、任何 `runtime.ini`、world、policy、graph、真实运行日志。

## 6. 测试与静态检查（本轮实测）

```
$env:PYTHONPATH='D:\Projects\26-S2-Assignment2-Group2\src;...\.pytest-scratch-workstation-lock\plugin'
python -m pytest tests examples/webots_demo/tests -q -p no:cacheprovider -p no:tmpdir -p acl_tmp_path
    890 passed in 37.24s        # 基线 888 + 本轮 2 条

python -m pytest examples/webots_demo/tests/test_lane_change_observation.py -q ...
    48 passed
python -m pytest examples/webots_demo/tests/test_navigation_planner_bridge.py -q ...
    26 passed
```

Ruff（`--no-cache`，因为工作区 `.ruff_cache` 不可写）：

- 本轮改动文件 `navigation_planner_bridge.py`：**0 告警**。
- 本轮改动文件 `test_navigation_planner_bridge.py`：**0 告警**。
- 本轮改动文件 `test_lane_change_observation.py`：10 条**既存**告警，全部在插入点之前（行 47/133/158/183/220/349 等），**新增行 0 条**。
- 仓库级：当前树 134 条（`--no-cache` 全量统计），与提示词里"46 条既存"不是同一口径/时点，本轮不做清理，也未新增（本轮触碰的文件里只有上述 10 条既存项）。

## 7. 单例运行

### 7.1 准备

- CLI 已用 `--help` 核对：`--manifest --case --output --check-only --mode {fast,realtime} --batch/--no-batch --rendering/--no-rendering --simulation-time-s --wall-time-s`（默认 120/180）。
- check-only（全新目录 `check-only/`）：`CHECKED / PREFLIGHT_ONLY`，`bounded_runner_exit_code = 0`（CLI 汇总行另报 `EXIT=2` = 未运行），三条断言 `PENDING_RUNTIME`（正常，未启动 Webots）。该步在时间基准修复**之前**执行；它只校验 manifest 转换与静态 A* 路线（不加载控制器、不启动 Webots），因此结论不受该修复影响，未重跑。
- 场景：`normal_F_left`，ego 起点 `(-151.75, -121.0571)`、航向 1.570796、目标 5 m/s，换道边 `G_V_B_2_3:F0:00015 -> G_V_B_2_3:F1:00017`，请求 2.0 s，swap 窗口 `[20,59]/[20,84]`；world/policy/graph 哈希与场景清单一致。
- 工作站锁：启动前无锁、无 Webots 进程；两次运行都由 runner 获取并在退出时释放（`provenance.json` 中 `workstation_lock_present = false`，三份 `runtime.ini` 均恢复为 elec5308 解释器）。未手动删锁、未全局 kill。

### 7.2 运行 1（`--simulation-time-s 40 --wall-time-s 300`）

`run-normal-F-left/`，wall **158.5 s**，exit 0，sim/wall **0.252**。

- 授权：25.88 s，`planner_accepted_exact_edge`，速度 0.94 m/s（起点到换道边 33.6 m 用了 25.9 s，平均约 1.3 m/s）。
- 执行：1413 个周期，平均速度 **0.645 m/s**，最大 0.964。
- 拒绝：`observation_from_future` 287 个周期（20.3%），每个周期都伴随一次急停（target 0 / brake 1）。
- 结果：轨迹进度 9.05 m / 25 m，ego 相对源车道中心最大左移 **0.875 m**（未越 1.75 m 虚线），无完成反馈。
- 断言：`expected_edge_in_a_star_route` **PASS**、`exact_permission_identity` **PASS**、`lane_change_complete` **INSUFFICIENT_EVIDENCE**。overall `RUNNER_FAILED`。

**定位**：不是换道逻辑问题，是 §4.1 的时间基准缺陷；已修并加回归测试。

### 7.3 运行 2（`--simulation-time-s 60 --wall-time-s 420`，修复后）

`run-normal-F-left-r2/`，wall **243.3 s**，exit 0，sim/wall **0.247**（提示词 §0.3 估 0.28，实测略低但同量级；40 s 猜测被 60 s 取代，因为运行 1 显示接管要到 25.88 s）。

- 授权：25.88 s（与运行 1 同点，说明时间基准修复没有改变接管时机），速度 0.94 m/s。
- 执行：3413 个周期，最大速度 **4.555 m/s**，`observation_from_future` **0** 个。
- **12° 修复的真机验证**：执行期 ego 航向误差最大 **13.40°**（t=60.00；3098 个周期 >12°），全部被新参考接受，修正误差最大 **1.78°**，到冻结轨迹最大横向偏差 **0.146 m**。旧门会在 12° 处拒绝这条真实轨迹。
- 失效点：29.10 s 起出现 `visual_map_conflict`，此后占执行周期 **3075/3413 = 90%**；车辆从 4.3 m/s 减速到 0，最终停在轨迹进度 11.85 m / 25 m，相对源车道中心最大左移 **1.428 m**（未越 1.75 m 虚线），无完成反馈。
- 断言：`expected_edge_in_a_star_route` **PASS**、`exact_permission_identity` **PASS**、`lane_change_complete` **INSUFFICIENT_EVIDENCE**。overall `RUNNER_FAILED`。

视觉冲突的量（trace 新字段 `visual_source_max_delta_m` / `visual_target_max_delta_m`，即 5/10/15 m 处 |视觉 − 地图| 的最大值）：

| t (s) | 相对源车道横向 | 相对目标车道横向 | `visual_source_max_delta_m` | `visual_target_max_delta_m` | gate |
|---:|---:|---:|---:|---:|---|
| 29.05 | 1.07 | 2.43 | 0.73 | 3.65 | maintained |
| 29.10 | 1.11 | 2.39 | 2.02 | 2.26 | **denied (visual)** |
| 29.15 | 1.15 | 2.35 | 2.85 | 1.21 | **denied** |
| 29.19 | 1.19 | 2.31 | 2.86 | 0.83 | maintained（目标车道 <1 m） |
| 32.50 | 1.43 | 2.07 | 2.18 | 1.99 | **denied**（到 60 s 一直如此） |

解读（**假设**，旧/新 trace 都没有记录视觉中心线本身）：车辆横越虚线时（相对源车道中心 1.1-1.4 m、相对目标 2.1-2.4 m、偏航 12-13°），视觉检测器给出的中心线距两条车道中心各约 2.0-2.9 m，也就是落在**两车道走廊之外约 0.3-0.5 m**（两条车道中心相距 3.5 m，若视觉取"合并宽车道"的中心应在 1.75 m 处）。当前契约要求"源或目标任一在 1.0 m 内"，这个几何下不可满足，于是持续拒绝。

**这不是 12° 修复的回归**：旧代码对这种横越姿态同样会拒（而且更早，因为只比对源车道）。它是同类的**相位契约**问题：执行相的视觉一致性不该用"必须贴合某一条车道中心"来判定。

### 7.4 §2.5 额外核对（运行 2，执行期）

| 项 | 要求 | 实测 | 结论 |
|---|---|---|---|
| `perception_age_s` | ≤0.30 | 最大 0.040 | PASS |
| `visual_lane_result_age_s` | >0.20 不参与视觉判定 | 最大 0.040，>0.20 的周期 0 个 | PASS（该分支本轮未被触发） |
| `observation_age_s` | ≤0.15 | 最大 0.010（338 个已构造观测） | PASS |
| `packet_rejection_reason` | 无积压类拒绝 | 全部 None；`packet_age_s` 最大 0.010 | PASS |
| sim/wall | 对照 §0.3（0.28） | 0.247（243.3 s / 60 s sim，含约 35 s 启动） | 同量级，未超时 |

## 8. 失败点与下一步

**当前明确失败点**：`visual_map_conflict`——执行相视觉一致性契约（`lane_change_observation.py:899-908` 与 `_sample_visual_conflict`）要求视觉中心线在 1.0 m 内贴合源或目标车道；横越虚线时检测器输出的是"合并车道"中心，距两条车道各约 2 m，任何横越车辆都会被判冲突并急停。

本轮**不**改它，理由：

1. 它是安全相关的一致性门；放宽需要自己的反例集（第三条车道的误锁、坐标错误、真冲突），本轮只有单例轨迹，没有这些负例。
2. 直接加大 `VISUAL_CONFLICT_LIMIT_M` 或"执行相跳过视觉判定"都属提示词禁止的"关闭门控/扩大门槛"。
3. 数据不足以判定是"检测器把虚线两侧并成一条宽车道"还是"偏航 12° 下的拟合偏差"——trace 只记录了两个 max delta，没有记录视觉中心线样本。

**建议的下一步（按优先级）**：

1. **先补诊断字段**：把视觉中心线在 5/10/15 m 的 (x, y)、置信度、以及"视觉相对冻结路径期望横向"的偏差写进 trace（1 次诊断运行即可），用真实数值区分"合并车道"与"拟合偏差"。
2. 若确认是合并车道：把执行相的视觉不变量改成**相位正确**的形式——视觉中心线必须落在"源中心线到目标中心线之间、且贴合冻结路径在该进度的横向期望 ±1.0 m"，而不是"贴合某一条车道中心 ±1.0 m"；并配三条反例（第三条车道误锁、反向、坐标错误）。这与本轮航向修复是同一类"参考量选错"，不是放宽阈值。
3. 若确认是拟合偏差：修 detection/lane-fit（属感知上游），不动换道门。
4. 在 (1)(2) 完成前，`normal_F_left` 单例不可能完成；负例矩阵继续排期，不抢跑。

## 9. Provenance 与复现

- `provenance.json`：HEAD/分支、解释器（elec5308 / Python 3.12.14 / torch 2.14.0+cu126 / CUDA 12.6）、12 个源码 SHA-256、world/policy/graph SHA-256、每次运行的 argv/cwd/pid/锁记录/`runtime.ini` 恢复状态。
- OSM 场景指纹（三次运行一致）：world `a9de04d7...`、policy `753648b7...`、graph `e0165de2...`（与旧长运行 `scenario.json` 逐字相同）。
- 复现命令：

```powershell
$env:PYTHONPATH='D:\Projects\26-S2-Assignment2-Group2\src'
& C:/Users/ziyan/miniconda3/envs/elec5308/python.exe examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left --output docs/issue21-evidence/serial-round-20261022-r2a/check-only --check-only --mode fast --batch --rendering

$env:GROUP2_PROFILE_STEPS='1'
& C:/Users/ziyan/miniconda3/envs/elec5308/python.exe examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left --output <new-dir> --mode fast --batch --rendering --simulation-time-s 60 --wall-time-s 420
```

- 离线复算脚本（未跟踪，不入库）：`.issue21-diag-r2a/`（`analyze.py`、`analyze2.py`、`table.py`、`verify_fix.py`、`plot2.py`、`disassemble_old.py`、`metrics.py`、`run_check.py`）。

## 10. 边界与未做项

- 未提交任何改动（本轮结束时工作区仍是 147 个条目）。
- 未关闭 Issue #21；README 的验收门槛仍未满足（缺完整单例闭环与负例矩阵）。
- 未跑 #22 矩阵、未跑 17 场景、未跑任何负例。
- 视觉冲突的根因（合并车道 vs 拟合偏差）仍是**假设**，需要 §8 的诊断字段才能定论。
- 旧长运行 `city-lane-completion-long-20261022-a` 全程只有 1 个 `packet_age_s > 0.05` 的周期（t=2.01 s、2.0 s、sequence 0，启动瞬态），12-14 s 窗口包年龄均为 0.01 s——与提示词 §0.2 描述的 5.5 s 积压不是同一条记录，引用时需注明。