# 执行者提示词：Issue #29 第三轮（方案 A）——激光雷达近场通道 + 保险杠间隙语义 + 收尾

> Issue #29（OPEN）；PR #30（head `5108709`，分支 `fix/issue29-lane-change-obstacle-stop`，CI 绿）
> 前两轮证据：`docs/issue29-evidence/issue29-rootcause-20261022-a1/`、`docs/issue29-evidence/issue29-round2-20261022-b1/`
> 本轮 run-id：`issue29-round3-<yyyymmdd>-c1`；新证据统一放在 `docs/issue29-evidence/<run-id>/`

## 0. 目标与红线

以下内容前两轮已经完成，不要重做：相机标定、统一车体坐标系、收尾瞬态处理、trace 契约。`normal_F_left` 已经是 FINAL_PASS。

**本轮目标：让真实前车在 Webots 里能被停住，同时 GRID_PARKED_006 不再引起误停；然后把 PR #30 收尾到可以合并的状态。**

红线：
1. 任何安全阈值的数值都不调低：`stop_distance_m=5.0`、`slow_distance_m=10.0`、`stop_hysteresis_m=1.0`、`obstacle_lane_margin_m=0.35`、12°、0.15 s、15 m、3 s TTC、`max_perception_age_s`。只允许往更保守的方向改。
2. Supervisor 真值只能用作 oracle 或离线测试夹具，不能进入运行时决策。`src/group2_autonomy` 不得导入 Webots。激光雷达是真实传感器，可以参与决策。
3. 相机与雷达融合：**有雷达关联的相机检测，改用雷达几何；没有关联的相机检测，保持原有几何和原有停车逻辑（fail-closed）**。禁止以"雷达这里是空的"为理由忽略相机目标。
4. 每处改动都配负对照。夹具来自真实扫描或真实投影，不得手写传感器产生不了的数值。
5. 只在本分支上追加提交，不 force push，不改 main。git 操作需要完全访问权限，并设置 `GIT_TERMINAL_PROMPT=0`。
6. 同一时间只运行一个受管 Webots。运行结束后确认三个 `controllers/*/runtime.ini` 已还原且未提交，且没有残留的 `webots*` 进程。
7. 汇报时照抄 runner、analyzer、verifier 的总判定，不要只摘取其中 PASS 的子项。

环境：Python `C:\Users\ziyan\miniconda3\envs\elec5308\python.exe`。测试 `python .pytest-workaround/run_pytest.py -q -p no:cacheprovider`（当前 988 passed）。lint `python -m ruff check --no-cache .`。证据文件一律用 Python 写入，或用 `Out-File -Encoding utf8`。**禁止用 PowerShell 的 `>` 重定向**，它会生成 UTF-16 文件。

## 1. 已证实的事实（开工前用脚本复核，结果写进 `commands.log`）

- F1 负对照 `neg-adjacent-lane-actor-F-left`（GRID_PARKED_001 在源车道正前方，两车根节点相距 8.0 m）：
  - t=2.05–3.30 s：相机能看到这辆车（`ground_contact_visible=true`），但 `distance_m` 比"Tesla 车尾到 ego 后轴"的真实距离**偏远 +1.7～2.4 m**。例如 t=3.0 s 报 7.97 m，真值 6.19 m。
  - t≥3.35 s（车尾距后轴 5.45 m）：`detection_count=0`，YOLO 丢失目标。
  - t=4.04 s：保险杠嵌入前车 0.177 m，全程 `obstacles_mps=25`。
  - 复核方法：Tesla 车尾的 y = 根节点 y − 0.88 m（TeslaModel3Simple 碰撞盒 `translation 1.37`，长 4.5 m）。BmwX5 前悬 3.6775 m。
- F2 `distance_m` 现在从后轴起算，`stop_distance_m=5.0` 只相当于 1.32 m 的保险杠间隙。main 上按相机深度算，约为 3 m。
- F3 只用相机，无法同时做到"GRID_PARKED_006 不误停"和"真实前车会停"（第二轮 §3、§5：471/471 误停）。
- F4 B3 在执行阶段允许符号错误的条件是 |offset| ≤ 1.5 m，超出了车道半宽 1.75 − 车半宽 0.865 = 0.885 m。
- F5 雷达（已对照 Webots R2025a `projects/devices/sick/protos/SickLms291.proto` 核实）：world 中 `sensorsSlotFront [ SickLms291 { translation 0.06 0 0 } ]`（`group2_city_demo.wbt:7420-7424`），slot 位于 BmwX5 根节点前 3.85 m、上 0.45 m，proto 内部还有 Lidar 前移 0.0085 m。设备名 `"Sick LMS 291"`，`fieldOfView π`，`horizontalResolution 180`，`numberOfLayers 1`，`maxRange 80`，`noise 0`。按静态推算，安装位置约为前 3.9185 m、上 0.45 m（离地约 0.77 m），比前保险杠靠前 0.24 m。`src/` 和 `group2_demo` 目前都没有用到它。

## 2. 第 0 阶段：仓库卫生（不改业务代码，单独一个提交）

0.1 把分支上已提交的两个大 trace 从索引中移除（`git rm --cached`），本机文件保留：
  - `issue29-round2-20261022-b1/normal-F-left-run/webots/ego_trace.jsonl`（33 MB）
  - `issue29-round2-20261022-b1/neg-adjacent-lane-actor-F-left/ego_trace.jsonl`（35.9 MB）

  在原位置各放一个 `TRACE_POINTER.md`，写明 sha256、行数和本机路径。在 `.gitignore` 中加入 `docs/issue29-evidence/**/ego_trace.jsonl` 和 `docs/issue29-evidence/**/publisher_packets.jsonl`。
0.2 把 `git ls-files docs/issue29-evidence` 中所有以 `FF FE` 开头的文件（当前 9 个）转成不带 BOM 的 UTF-8。
0.3 在 PR 正文的合并说明里写死 squash 提交信息（标题加正文），其中只出现 `Refs #29 #21 #20`。同时提醒合并者：`e382fe4` 的提交信息里有 `Fixes #29`，GitHub 默认会把子提交信息拼进 squash 信息，合并前必须删掉。

## 3. 第 1 阶段：离线基线（不启动 Webots，回答"PR #30 相对 main 是不是安全回退"）

1.1 用负对照 trace 中每个周期记录的 `obstacle_nearest`，按旧标定反算 main 会得到的距离：`d_main = (d − 1.72) × 1.40 / 1.7178`（逐行抽查 bbox 能否复现）。然后把这些距离喂给 main 版本的 `_speed_from_obstacles`，路径用记录的 `planned_local_path_m`，并保留 `max_obstacle_missed_frames=1` 和 hysteresis 的状态机。输出两样东西：main 第一次发出 0 m/s 的时刻和当时的保险杠间隙；YOLO 丢失目标后 main 是否会放行。
1.2 结论只写成"开环推算"，不当作闭环证据。做一张 main 与 PR #30 的对比表，写进 `ROUND3_ANALYSIS.md`。

## 4. 第 2 阶段：雷达影子模式（只记录，不参与决策；单独一个提交）

2.1 adapter（`src/group2_autonomy/adapters/webots/adapter.py`）：
  - 新增可选参数 `lidar_name: str | None = None`（默认 None，表示不启用，行为与现在逐位一致）和 `lidar_period_ms`（默认取相机周期）。
  - 发布一个与 Webots 无关的扫描结构（例如在 `core/types.py` 中新增 `RangeScan` 数据类），字段包括：时间戳、`angle_min_rad`、`angle_increment_rad`、`ranges_m`、`max_range_m`，以及安装外参 `mount_forward_m`、`mount_left_m`、`mount_up_m`、`mount_yaw_rad`。注意 Webots 中 Lidar 的方位约定，要用测试固定下来。
  - 外参常量写在 `group2_demo/sensor_geometry.py`（或在 `camera_geometry.py` 中补充），注明来源：proto 槽位和 world 行号。
2.2 `group2_demo` 传入 `lidar_name="Sick LMS 291"`。trace 每到雷达采样周期增加一个字段 `lidar_scan`（保留原始 ranges，四舍五入到 mm）。**决策逻辑不变。**
2.3 单元测试：用 fake Lidar 设备测试 adapter 的启用、关闭和数据校验；默认参数下发布内容与现有行为一致。
2.4 Webots 影子运行（每个 case 跑一次）：
  - S1 `normal_F_left`（命令同第二轮，`--simulation-time-s 45 --wall-time-s 300`）。要求 runner 结果仍为 FINAL_PASS，并记录仿真速度。第二轮基线为 0.204× 实时；**如果速度下降超过 30%，停下来给出 profiler 数据，等待指示。**
  - S2 负对照 N1：把 `adjacent_lane_actor_F_left` 复制到 `docs/issue29-evidence/<run-id>/neg_matrix.json`，只改三处：`limits={simulation_time_s: 15, wall_time_s: 400}`、`stop_condition={type: simulation_time, at_s: 15}`，`expected` 保持 schema 合法即可，不用于判定。**不改 #22 的矩阵文件。** 用 `run_issue22_scenario.py --scenario <neg_matrix.json> --case adjacent_lane_actor_F_left` 运行。
2.5 影子数据离线核验（运行时不使用真值，这里只当 oracle）：
  - 外参：把 S1、S2 中 GRID_PARKED_006 / GRID_PARKED_001 的雷达最近点，与 Supervisor 真值碰撞盒最近面比较。要求中位误差 ≤ 0.10 m，否则先修外参或方位约定。
  - 杂点：统计 25 m 内、在走廊内、却对应不到任何已登记 actor 的簇的周期数，并给出位置和成因（地面、路缘、杆、树、俯仰造成的打地等）。
  - 影子数据不可用（设备不存在、方位无法确定、杂点无法解释）时：**停下，上报 BLOCKED**。

## 5. 第 3 阶段：设计 + 用真实扫描离线回放（不启动 Webots）

3.1【雷达障碍提取，可复用】新增 `src/group2_autonomy/perception/range_obstacles.py`：
  - 把扫描转到车体系（x 前、y 左，原点后轴）；剔除无效值、无穷大和超过 25 m 的点（这个常量要写明理由：减速视距加上俯仰打地的余量）；
  - 按相邻束欧氏距离聚类（阈值写成常量并说明理由）；单点簇需要连续 2 帧才确认（理由：抑制噪声）；
  - 每个簇输出逐点坐标和最近点。
3.2【走廊判定】点到局部路径折线的距离 ≤ 1.75 + `obstacle_lane_margin_m`（与 `_obstacle_overlaps_path` 的语义一致，但改为点到折线的距离，转弯时也成立）。冻结路径终点之后的部分，沿末段切线延伸到 `slow_distance_m + front_overhang_m`。必须有负对照：目标车道中、位于路径终点之后的车仍然判为相交。
3.3【保险杠间隙语义】`BasicPlanner` 新增构造参数 `front_overhang_m: float = 0.0`（默认值下所有现有行为逐位不变）。只在 `_speed_from_obstacles` 中，所有与 stop、slow、hysteresis 比较的量都改用 `clearance = forward − front_overhang_m`；停车标志和停止线不改。`group2_demo` 传入 3.6775，并注明来源（BmwX5.proto 碰撞盒，与 `vehicle_footprint_model_m` 一致）。docstring 写清楚这个语义：前保险杠到障碍物最近面的地面间隙。
3.4【融合，只在一个地方实现】
  (a) 关联：用已知外参把雷达簇的点投影到图像列。如果投影列区间与 bbox 列区间的重叠比例达到阈值，并且簇的最近距离 ≤ 相机 `distance_m` + 容差（相机距离在截断时是上界，并且已证实整体偏远），就认为两者是同一目标，这个相机检测改用雷达几何。
  (b) 没有关联的相机检测：沿用相机几何和第 3.3 条的间隙语义（fail-closed）。
  (c) 落在走廊内、但没有相机检测对应的雷达簇：**同样参与停车和减速判定**，用来兜底近场盲区和 YOLO 丢失。
  (d) 每个周期在 trace 中记录：最近的走廊内簇（间隙、点数、是否已关联）、关联上的检测数量、未关联的相机检测数量，以及最终起作用的来源（`lidar` 或 `camera`）。
3.5【B3 收紧】`LaneChangePlanner` 新增 `arrival_sign_tolerance_m: float = 0.35`。执行阶段放宽符号检查的条件改为 |offset| ≤ 这个值。完成判定仍用 `arrival_lateral_tolerance_m=1.5`，不变。测试：trace 3364–3365 行（|offset| ≤ 0.0035 m）仍然接受；|offset|=0.9 m 时拒绝；换道刚开始时符号错误仍然拒绝。
3.6【离线回放，以 S1/S2 的真实扫描和真实相机检测为输入；全部通过才进入第 4 阶段】
  - P1（S1，全程）：**没有任何周期 `obstacles_mps==0`**，并单独列出 t=28–36 s 每个周期 GRID_PARKED_006 的关联状态。如果有任何相机检测没能关联、并因此按 3.3 触发停车，列出这些周期和几何数据。
  - P2（S2）：第一次 `obstacles_mps==0` 发生时的保险杠间隙落在 [4.0, 6.0] m；之后直到场景结束不再释放。用记录的速度和 `basic_controller` 的制动输出估算停止距离，结论必须是不接触，并且停下时间隙 ≥ 2.0 m。
  - P3（真值几何表）：在 r3c 停车位姿下，按第二轮 A1 表的方式放车（ego 车道、相邻车道，2–12 m），用 2D 射线求交生成扫描，同时用真实投影生成 bbox。期望由真值决定：车辆真实占地与走廊相交、且间隙 ≤ 5 m 时应停；只相交、间隙在 5–10 m 时应减速；不相交则不受影响。逐行判定。
  - P1 和 P2 无法同时通过时：**停止，上报 BLOCKED**，附几何数据。不得调整阈值来迁就。

单测（夹具取自 S1/S2 的少量 trace 摘录，以及 P3 的几何生成器；不提交整份 trace）：坐标变换与方位、聚类、点到折线的走廊判定（直道和 90° 弯道）、融合的关联与不关联两个分支、只有雷达的分支、间隙语义下的停车 / 减速 / 释放（含 hysteresis 和 missed frames）、`front_overhang_m=0` 与 `lidar_name=None` 时行为逐位不变；P1 和 P2 各写成一条回归测试。全量 pytest 和 ruff 必须通过。

## 6. 第 4 阶段：Webots 验收（每个 case 只跑一次，失败先分析，不要盲目重跑）

4.1 `normal_F_left`：runner FINAL_PASS 且退出码 0；analyzer `PASS/PASS/0`；verifier `complete=true`；换道完成前后 ±1 s 内没有急停、没有 HOLD；没有任何 `obstacles_mps==0` 周期能归因到 GRID_PARKED_006；trace 里有 3.4(d) 要求的字段；仿真速度与 0.204× 比较。
4.2 N1（`neg_matrix.json`）：判定不使用 #22 的 verifier，而是在证据目录里写 `near_field_oracle.py`（附单测），用 scenario 位姿和 trace 计算：全程最小保险杠间隙 > 0；停车时间隙 ≥ 2.0 m；第一次 0 m/s 的时刻与当时的间隙；停车后不释放。**不要求换道完成**：8 m 前车对 25 m 的换道在物理上不可达，停在原地等待即为正确行为。
4.3 N2 `front_gap_below_15_F_left`：按第二轮的方式运行，确认 gate 拒绝的判定不变。
4.4 #21 停车点复验：在最终 head 上用 `issue21_runtime_adapter.py --case no_permission_runtime_deny` 跑一次。要求 analyzer 中 `wait_before_boundary` 为 PASS，并记录离边界的最小距离（之前的证据为 0.885 m，来自 PR #30 之前的代码）。

每次运行都要记录：命令、HEAD SHA、world / policy / graph 的 sha256、墙钟时间、仿真时间、退出码、gate 与 phase 的时间线、清理确认。

## 7. 第 5 阶段：收尾

5.1 更新 PR #30 正文：三轮改动摘要、第 1 阶段的开环对比、P1–P3 结果、第 4 阶段四次运行的总判定原文、已知限制（链接到 5.4 新开的 issue）、写死的 squash 信息。
5.2 在 #29 下逐条对照验收条款评论，并建议合并后关闭。**不要自己关闭 issue。**
5.3 在 #21 下评论（#21 保持 closed）："运行时条款已满足"，附三项证据：停车点（4.4）、换道完成（4.1）、gate 拒绝（4.3）。同时在 #20 下同步一条进展。
5.4 新开 issue，只记录不修：
  - (#22) `adjacent_lane_actor_F_left` 的期望值在物理上不可达；180 s 墙钟在 0.2× 实时下跑不完 120 s 仿真；
  - (#24) `VISUAL_BAND_STATIONS_M` 的 5 m 站点永远插值不到，`VISUAL_BAND_MIN_SAMPLES=2` 没有余量；
  - 相机 bbox 的横向压缩和截断（ROOT_CAUSE §4，约 1.1 m）、相机测距整体偏远 1.7–2.4 m、近距离下 YOLO 丢失目标；
  - 雷达是单层、离地 0.77 m：比这更低的障碍只能靠相机；急刹俯仰可能打到地面；
  - 停车标志和停止线的距离语义是否也要改成按保险杠间隙定义。
5.5 由维护者用 5.1 中写死的信息做 squash 合并。合并后在 main 上跑一次 `normal_F_left`（#29 要求在 "current main" 上验收），结果追加到 #29 的评论，之后才关闭 #29。

## 8. 完成判据

- 第 0 阶段完成：PR 中没有大于 5 MB 的 trace，也没有 UTF-16 文件。
- 影子模式核验通过：外参中位误差 ≤ 0.10 m，杂点都已解释。
- P1、P2、P3 离线通过；第 4 阶段四项全部满足。
- 阈值数字没有调低；`front_overhang_m=0` 与 `lidar_name=None` 时行为逐位不变；`src/` 中没有 Webots 依赖；CI 绿。
- 以下任一停止点被触发时，如实上报 BLOCKED 并附数据：雷达拖慢超过 30%、影子数据不可用、P1 与 P2 不能同时通过。**不要为了让验收通过而削弱任何一方。**

> 审阅备注（第三轮结束后补记）：P2 的 [4.0, 6.0] m 窗口在 8 m 场景下几何不可达（t=0 间隙即 3.62 m），属本提示词判据错误，第四轮已作废。
