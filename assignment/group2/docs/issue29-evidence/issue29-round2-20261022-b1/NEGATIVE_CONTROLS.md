# Issue #29 第二轮 —— Webots 负对照（真实前车 vs gate 拒绝）

两次运行都用 `examples/webots_demo/tools/run_issue22_scenario.py`，矩阵
`examples/webots_demo/scenarios/issue22_city_matrix.json`，fast + batch + rendering，
单个受管 Webots 实例、串行执行。原始产物在各 run 目录，分析脚本
`negative_controls.py` / `adjacent_gap.py`，结果 `negative_controls.json` /
`adjacent_gap.json`。

## 1. `adjacent_lane_actor_F_left`（源车道前方 8 m 停着一辆车）

| 项 | 值 |
|---|---|
| runner 退出码 | **2**（verifier `status = FAIL`） |
| 墙钟 | 203.9 s（Webots 子进程 `timed_out: true`，`wall_time_limit_s = 180.0`，`exit_code: 1`） |
| 仿真覆盖 | t = 0.01 … **41.08 s**（4108 行），场景窗口未跑完即被 harness 墙钟预算终止 |
| 期望 gate 分支 | `planner_accepted_exact_edge`，**已观测到**（1 行） |
| 场景 | ego 初始 `(-151.750001, -82.457100)` 航向 1.570796；`GRID_PARKED_001` 停在 `(-151.749998, -74.457100)`，即正前方 **8.000 m**、横向 0 |

**几何结果（`adjacent_gap.json`，位姿来自本 run 自己的 `scenario.json`）**：

```
closest_approach: t = 4.04 s, along = 4.378 m, lateral = -0.129 m,
                  bumper_gap = -0.177 m, ego_speed = 0.418 m/s,
                  target_speed = 5.0, obstacles_mps = 25.0,
                  planner_state = EXECUTING, emergency_stop = false
obstacles_mps_zero_rows: 0
obstacles_mps_below_navigation_cap_rows: 0
```

其中 `bumper_gap = (along − 0.8775) − 3.6775`：ego 前保险杠在 t = 4.04 s 时
**已经进入这辆静止车的碰撞盒 0.177 m**，横向偏差只有 0.129 m，而
`_speed_from_obstacles` 全程输出 `25.0`（0 个周期低于导航上限、0 个周期为 0），
`emergency_stop` 全程 false。速度掉到 0.42 m/s 是 Webots 的物理碰撞响应，
不是障碍规则。

这正是本轮 F1 的闭环证据：**真实前车（同一车道、正前方 8 m）不会让车停下。**
因为 B2 的 fail-closed 近场停车规则被判定 BLOCKED（`ROUND2_ANALYSIS.md` §3、
§5），本项负对照**未通过**，失败原因是安全规则缺失，不是 oracle 问题。

关于 runner 的 FAIL 判定：Webots 子进程到达 180 s 墙钟上限被终止
（`timed_out: true`），因此 `independent_traffic_geometry_oracle.sample_count = 0`、
verifier 退出码 2。也就是说这个 FAIL **不是** verifier 对安全行为的判决，而是
harness 预算不足 + 上面那条几何事实。按提示词，“每个 case 最多跑一次，失败先分析”，
本轮不重试，只记录。

## 2. `front_gap_below_15_F_left`（目标车道前车距离 < 15 m，期望 gate 拒绝）

| 项 | 值 |
|---|---|
| runner 退出码 | **0**（verifier `status = PASS`） |
| 墙钟 | **40.1 s**（未到墙钟上限，`timed_out: false`，Webots `exit_code: 0`） |
| 仿真覆盖 | t = 0.01 … 2.77 s（277 行，拒绝窗口满足后即结束） |
| 期望 gate 分支 | `front_gap_below_minimum`，**已观测到** |
| gate oracle | `status = PASS`，`expected_actor_ids = ["GRID_PARKED_001"]`，连续危险窗 77 行（t = 2.010…2.770 s，0.760 s），`all_window_gates_are_expected_denials = true`，`unsafe_accepted_or_maintained_rows = []` |

trace 统计（`negative_controls.json`）：

```
trace_rows 277, accepted_rows 0, executing_rows 0,
denied_rows (front_gap_below_minimum) 77,
gate_reasons { navigation_not_active: 200, front_gap_below_minimum: 77 }
```

结论：**B2/B3 没有改变 gate 的行为**。前车距离不足 15 m 时换道边从未被接受
（0 个 accepted 行、0 个 EXECUTING 行），拒绝原因与期望一致。

## 3. 结论

| 负对照 | 期望 | 结果 |
|---|---|---|
| `adjacent_lane_actor_F_left` | 真实前车让车停下 / 不撞上 | **FAIL（安全）**：`obstacles_mps = 25`，保险杠进入前车碰撞盒 0.177 m；B2 BLOCKED 的直接后果。runner 同时因 180 s 墙钟预算未跑完场景 |
| `front_gap_below_15_F_left` | gate 拒绝，且 B2/B3 不改变 gate | **PASS**：77 行连续 `front_gap_below_minimum`，0 个 accepted / EXECUTING |

因此“负对照证明真实前车会让车停下”的完成判据**未满足**，本轮不据此建议关闭 #29。
