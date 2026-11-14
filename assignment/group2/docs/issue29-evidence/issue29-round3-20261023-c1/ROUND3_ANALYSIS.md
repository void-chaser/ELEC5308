# Issue #29 第三轮：雷达近场通道、保险杠间隙语义与收尾

Run id: **issue29-round3-20261023-c1**
分支 `fix/issue29-lane-change-obstacle-stop`，起点 `5108709`（PR #30 head）。
前两轮证据：`../issue29-rootcause-20261022-a1/`、`../issue29-round2-20261022-b1/`；
相机标定、统一车体坐标系、收尾瞬态与 trace 契约不在本轮重做。

本文件按阶段组织：第 1 节是**不启动 Webots** 的开环基线，第 2 节是雷达影子模式
（只记录不决策），第 3 节是雷达障碍提取 / 走廊 / 保险杠间隙 / 融合的离线回放
（P1–P3），第 4 节是 Webots 验收，第 5 节是结论与已知限制。

---

## 0. 结论先行

（见第 5 节；随各阶段结果补齐）

---

## 1. 第 1 阶段：PR #30 相对 main 是不是安全回退（开环）

脚本 `phase1_baseline.py`，输出 `phase1_baseline.json`。输入是第二轮负对照
`adjacent_lane_actor_F_left` 自己的 trace（4108 个周期，t = 0.01 … 41.08 s）、
它记录的 `planned_local_path_m` 与 `obstacle_nearest`，以及它自己的
`scenario.json` 位姿（ego 起点 `(-151.750001, -82.457100)`，航向 1.570796；
`GRID_PARKED_001` 停在正前方 **8.000 m**、横向 0）。

### 1.1 方法

1. **真值距离**：用 trace 每行记录的 ego 位姿与 scenario 里的 actor 位姿算
   `along`（沿 ego 航向的投影）与 `lateral`；TeslaModel3Simple 的碰撞盒
   `translation 1.37`、长 4.5 m，车尾面在根节点后 **0.88 m**
   （`1.37 - 2.25`），ego 前悬 3.6775 m（BmwX5 碰撞盒），于是
   `bumper_gap = (along - 0.88) - 3.6775`。负值表示保险杠已进入对方碰撞盒。
2. **回算 main 的相机距离**：main 用 `camera_height_m = 1.40`、且没有前向
   偏移；本分支用实测的 `1.7178` 与 `1.72`。同一个像素行对应同一个地面斜率，
   因此 `d_main = (d - 1.72) * 1.40 / 1.7178`；横向区间按同一比例缩放
   （`lateral_main = lateral * d_main / (d - 1.72)`）。
3. **状态机用 main 自己的代码**：`main_basic_planner_snapshot.py` 是
   `git show upstream/main:src/group2_autonomy/planning/basic_planner.py` 的
   逐字快照（只把 `from .lane_change import ...` 改成绝对导入以便独立导入），
   直接实例化 `BasicPlanner` 并调用它的 `_speed_from_obstacles`。参数取 demo 的
   实际构造值（cruise 25、minimum 1.0、slow 10、margin 0.35、radius floor 15、
   `stop_distance_m = 5.0` 默认、`stop_hysteresis_m = 1.0` 默认、
   `max_obstacle_missed_frames = 1` 默认），路径用每行记录的
   `planned_local_path_m`。
4. **开环限制**：位姿轨迹是 PR #30 跑出来的，不是 main 的闭环轨迹。main 若真
   刹车，轨迹会不同。所以下面的数字只回答"在同一串观测上，main 的规则会怎么
   判"，**不当作闭环证据**。

### 1.2 复核：F1 的三条事实

120 个周期（t = 2.05 … 3.30 s）里相机都看到这辆车
（`ground_contact_visible = true`），`distance_m` 比"车尾面到后轴"的真实距离
**偏远 +1.73 … +2.98 m，中位 +1.94 m**：

| t (s) | `distance_m` | 真值车尾面 (m) | 偏差 (m) | 接地点可见 |
|---|---|---|---|---|
| 2.05 | 9.558 | 7.119 | **+2.439** | true |
| 2.49 | 8.815 | 6.899 | +1.916 | true |
| 3.00 | **7.972** | **6.189** | **+1.783** | true |
| 3.29 | 8.008 | 5.587 | +2.422 | true |

（第三列为 `distance_m - truth`。与提示词给的 +1.7～2.4 m 一致；3.29 s 的 2.42 m
略超上限，因为此时保险杠已经接近相机近场，`distance_m` 开始向饱和值收敛。）

检测时间线（`detection_count`，t ≤ 4.1 s）：

```
2.01-2.04: 3   2.05-2.09: 2   2.10-2.14: 1   ...   3.30-3.34: 1
3.35-3.59: 0   (YOLO 丢失目标)
3.60-3.64: 1   (最后一次检出)
3.65-4.59: 0   (直到碰撞后都没有再检出)
```

**最后一次检出在 t = 3.64 s，此时保险杠间隙 0.993 m。** 提示词说的
"t ≥ 3.35 s `detection_count = 0`" 成立；3.60–3.64 s 还有 5 个周期的回光返照，
本轮如实记录。

最近接近点在 **t = 4.04 s**：`along = 4.361 m`、`lateral = -0.401 m`，
保险杠进入前车碰撞盒 **0.196 m**（第二轮用初始航向 1.570796 投影得到 0.177 m，
差 0.019 m 来自本轮的逐行航向 1.586 rad；两种算法都表明已经接触），
而 `obstacles_mps = 25.0`、`emergency_stop = false`。

### 1.3 main 与 PR #30 的对比表

| 量 | main（开环回算） | PR #30（trace 记录） |
|---|---|---|
| `stop_distance_m = 5.0` 对应的真实量 | 后轴前 7.855 m / 保险杠间隙 4.18 m / 到 Tesla 车尾面 3.30 m | 后轴前 5.000 m / **保险杠间隙 1.32 m** |
| 首次 `obstacles_mps == 0` | **t = 3.05 s**（回算距离 4.997 m） | **从未发生**（0 个周期） |
| 该时刻的保险杠间隙 | **+2.418 m** | — |
| 0 m/s 持续 | **31 个周期（3.05–3.35 s，0.31 s）** | 0 |
| 减速周期（< 25 m/s） | 130 | 0（全程 25.0） |
| YOLO 丢失目标后是否放行 | **是**：3.36 s 状态机用 1 帧宽限后释放，在间隙 1.741 m 处恢复 25 m/s | 不适用（从未停过） |
| 最小保险杠间隙 | 同一轨迹 −0.196 m（main 若真的刹车，闭环会不同） | −0.196 m，全程 25 m/s |
| 结论 | 停 → 0.31 s 后放行 → 仍然撞上 | 不停 → 撞上 |

**这一节回答的问题**：PR #30 相对 main **不是**"把停车规则删掉了"的安全回退。
两个版本都不会在这条负对照里避免碰撞：main 会短暂停一次（0.31 s），
然后在 YOLO 丢失目标后立即放行；PR #30 因为近场截断（`distance_m` 饱和在
7.373 m）从头到尾不减速。真正的近场刹车能力两条版本都没有——这正是第 2、3 阶段
用激光雷达补上的东西。

### 1.4 F2：`stop_distance_m` 的语义已经变了

改动后 `distance_m` 从后轴起算，`stop_distance_m = 5.0` 只相当于
**5.0 − 3.6775 = 1.3225 m** 的保险杠间隙；main 上同一个 5.0 按相机深度算，
约等于 4.18 m 的保险杠间隙（3.30 m 到 Tesla 车尾面），也就是提示词里"约 3 m"
的那个数。**本轮不调这个阈值**（红线 1），只把语义写进 §3.3 的
`front_overhang_m`：所有与 stop / slow / hysteresis 比较的量都改成保险杠间隙。
---

## 2. 第 2 阶段：雷达影子模式（只记录，不参与决策）

代码提交 `e8d706e`（`RangeScan` + adapter + `sensor_geometry.py` + trace 字段），
证据提交 `4fb99d1`。默认参数下 `lidar_name=None`，与改动前逐位一致；单元测试
`tests/unit/test_issue29_lidar_shadow.py`（21 条）覆盖启用 / 关闭 / 数据校验 /
采样周期 / 未初始化缓冲区。

### 2.1 安装外参与方位约定

| 量 | 值 | 来源 |
|---|---|---|
| 设备名 | `Sick LMS 291` | SickLms291.proto 的 `name` 默认值 |
| 前向 | **3.91 m** | BmwX5.proto `sensorsSlotFront` 的 `Pose { translation 3.85 0 0.45 }` + world 行 7422 的 `translation 0.06 0 0` |
| 左向 / 偏航 | 0 / 0 | world 未旋转 |
| 高度 | 0.45 m（相对车体原点）；离地 **0.7888 m** | 槽位 + 车体原点离地 0.3388 m（第一轮相机探针实测） |
| 视场 / 分辨率 | `fieldOfView 3.14159`、`horizontalResolution IS resolution`（world 取默认 180）、`numberOfLayers 1`、`projection "cylindrical"`、`maxRange 80`、`noise 0` | SickLms291.proto 尾部 |
| 光束方位 | 第 i 束 θ = fov/2 − (i + 0.5)·fov/N，**+y 为左**，即第 0 束在视场最左 | `WbLidar::updatePointCloud`（R2025a，WbLidar.cpp:427-431） |
| 采样周期 | 与相机一致（50 ms） | `lidar_period_ms` 默认取相机周期 |

proto 里 `Transform { translation 0.0085 0 0 }` 只移动外壳网格，不移动 Lidar
节点，所以**没有**把它加进安装位置（提示词给的 3.9185 m 是含该网格的静态推算）。
下面的真值比对正是用来验证这一点的。

### 2.2 S1 影子运行（normal_F_left）

命令见 `commands.log`。产物 `normal-F-left-run/`。

| 项 | 值 |
|---|---|
| runner | **FINAL_PASS**，退出码 **0** |
| Webots 子进程墙钟 | **194.1 s** / 45 s 仿真 = **0.232×** 实时 |
| 整次调用墙钟 | 220 s → 0.205×（第二轮基线 221 s / 0.204×，**没有变慢**） |
| 带 `lidar_scan` 的周期 | **4496 / 4500**（前 4 个周期设备还没有第一帧） |
| 每帧光束 | 180，`angle_min` = 1.5621 rad（+89.5°），`increment` = −0.017453 rad（−1°） |
| `obstacles_mps == 0` 周期 | **0**（决策未变） |

### 2.3 S2 影子运行（adjacent_lane_actor_F_left，15 s 预算）

矩阵 `neg_matrix.json` 是 #22 矩阵中该 case 的副本，只改 `limits` 与
`stop_condition`；**#22 的矩阵文件未改**。

| 项 | 值 |
|---|---|
| runner 退出码 | **2**（#22 verifier 期望换道完成，本项不用它判定） |
| Webots 子进程墙钟 | 74.7 s / 15 s 仿真 = 0.20× |
| 带 `lidar_scan` 的周期 | 1496 / 1500 |
| 影子下 `obstacles_mps == 0` | 0（相机通道在 4.04 s 之前仍然让车撞上，见第 1 节） |

### 2.4 外参核验（Supervisor 真值只作 oracle）

`shadow_oracle.py`：用 run 自己的 Supervisor 真值（`shadow_actor_poses_s1.json`
/ `_s2.json` 是 `publisher_packets.jsonl` 首帧的 58 个 actor 位姿摘要）把每个
actor 的碰撞盒投影到雷达平面，逐束求交，再与实测最近点比较。

关键的一点：**雷达是单层、水平、离地 0.7888 m**。按 proto 的碰撞盒 z 范围，
在雷达平面上能看见的盒子是：

| proto | 雷达平面上的盒子 | 说明 |
|---|---|---|
| ToyotaPriusSimple | x ∈ [−0.70, 3.50]，半宽 0.90 | 单一盒 z ∈ [−0.10, 1.30] |
| TeslaModel3Simple | **x ∈ [−0.77, 2.13]，半宽 0.75** | 下车身盒 z 上沿 0.56 m，**雷达打不到**；只有座舱盒在平面上 |
| LincolnMKZSimple | 下车身 + 中央盒 | 下车身盒 z 上沿 0.798 m，只比雷达高 **9 mm** |
| RangeRoverSportSVRSimple | 下车身 + 中央盒 | 下车身盒 z 上沿 0.795 m，余量 **6 mm** |
| CitroenCZeroSimple | x ∈ [−0.40, 2.90]，半宽 0.70 | 单一盒 |

| 运行 | actor | 逐束比对周期 | 最近点误差中位 | p90 | 最大 | 结论 |
|---|---|---|---|---|---|---|
| S1 | GRID_PARKED_006（Tesla） | 877 | **0.0428 m** | 0.1022 | 0.1491 | ≤ 0.10 m **通过** |
| S2 | GRID_PARKED_001（Prius） | 1495 | **0.0434 m** | 0.0994 | 0.1301 | ≤ 0.10 m **通过** |

逐束混淆（S1 / S2）：确认 6574 / 33207，预测有面但实测更近（被更近物体挡住）
9149 / 128999，预测有面但实测更远（模型多出表面）34 / 409。S1 的“被挡住”主要
发生在车已经进入旁边车道之后，射线在车内或掠射；S2 的“被挡住”是 3.8 s 之后
车头已经贴到对方保险杠（见下）。

结论：**外参和方位约定成立**。同时暴露两个真实限制（写进 §5.4）：
(a) 雷达只能看到 0.79 m 高度上的截面，Tesla 在雷达面上只有座舱；
(b) Lincoln / Range Rover 的下车身盒上沿只比雷达高 6–9 mm，悬挂俯仰就可能让
雷达只看到更窄的座舱——这不是外参误差，是单层雷达的物理限制。

### 2.5 杂点

走廊 = 记录的计划路径 ±（1.75 + 0.35）m，沿末段切线延伸 13.6775 m。

| 运行 | 25 m 内、走廊内、对不上任何已登记 actor 的多束簇 | 说明 |
|---|---|---|
| S1 | **0 个周期**（4496 个有扫描的周期） | 全程无走廊内杂点 |
| S2 | **8 个周期**（t = 3.80–3.90） | 全部发生在车头距前车 < 0.3 m、制动俯仰把可见保险杠压进碰撞盒 0.15 m 之内；t ≥ 3.91 起车体已进入对方碰撞盒（**1105 个周期**），这些周期单独计为 penetration，不计入杂点 |

S2 的 penetration 正是本轮要消除的故障本身（影子运行不参与决策，所以仍然撞上）。

### 2.6 影子模式结论

* 外参中位误差 0.043 m ≤ 0.10 m → **通过**；
* 走廊内杂点已解释（S1 无、S2 8 个周期全部由接触前的俯仰/可见网格偏差解释）
  → **通过**；
* 仿真速度 0.205×（整次调用）对第二轮 0.204× → **没有超过 30% 的退化**。

---

## 3. 第 3 阶段：设计 + 真实扫描离线回放

### 3.1 雷达障碍提取（`src/group2_autonomy/perception/range_obstacles.py`）

* **量程** `MAX_SCAN_RANGE_M = 25 m`：减速视距 10 m + 前悬 3.6775 m = 13.68 m
  是决策视野，路径也按同一长度延伸；再加约 11 m 余量吸收俯仰打地与远端束距。
  设备量程 80 m，用不到一半。
* **聚类** `BEAM_CLUSTER_GAP_M = 0.45 m`：1° 束在 25 m 处间隔 0.44 m，所以
  0.45 m 能把正对的面在量程尽头仍连成一片，又能分开真正有间隙的两辆车。
  聚类按**相邻束**连通（不是按距离连通）。
* **单点簇**：连续 2 帧同位置（0.75 m 内）才确认；25 m 处一束 = 0.44 m，
  25 m/s 时一个 10 ms 周期移动 0.25 m，0.75 m 是安全匹配半径。
* **走廊**：点到折线距离 ≤ 1.75 + 0.35 m；路径末端冻结，沿末段切线延伸到
  `slow_distance_m + front_overhang_m` = 13.6775 m。目标车道中、位于路径终点
  之后的车仍然判为相交（单测 `test_corridor_extends_beyond_the_end_of_the_frozen_path`）。
* 每个簇输出逐点坐标、最近点、横向区间、间隙（`forward − front_overhang`）。

### 3.2 保险杠间隙语义

`BasicPlanner(front_overhang_m=0.0)` 默认；`_speed_from_obstacles` 里所有与
stop / slow / hysteresis 比较的量改为
`clearance = forward − front_overhang_m`。停车标志与停止线不动。
demo 传 `FRONT_SWEEP_M = 3.6775`（BmwX5 碰撞盒前缘，与 `vehicle_footprint_model`
同一数值）。

### 3.3 融合（`fuse_range_scan`，只在一处）

1. **关联**：把簇的点用已知外参投影到图像列（`column = W/2 − f·lat/(forward−offset)`，
   与 `_pixel_to_local_ground` 同一约定），与 bbox 列区间求重叠比例；比例 ≥ 0.5
   且 `簇最近前向 ≤ 相机 distance_m + 2.0 m` 视为同一目标。
2. **有关联**：改用雷达几何（前向 = 簇最小前向，横向 = 簇横向区间），并置
   `corridor_confirmed=True`；若该簇在走廊外，则该相机检测被判为**非威胁**并从
   障碍列表移除（雷达已判定它在路径走廊之外，这是“用雷达几何”的一部分，
   不是忽略相机目标）。
3. **无关联**：原样保留相机几何与原有停车逻辑（fail-closed）。
4. **只有雷达**：走廊内的簇直接生成 `lidar_obstacle` 检测（`corridor_confirmed`），
   同样参与停车 / 减速。
5. **trace**：`speed_limit_sources.range_fusion` 记录最近走廊内簇（间隙、点数、
   是否关联）、关联数、未关联相机数、被判定为非威胁数、只有雷达数。

`Detection.corridor_confirmed` 让规划器**不要**再用更短路径重算一遍：否则路径
终点以外的任何目标都会 fail-closed 变成障碍（第二轮 S1 的停车终点正是这种情况）。

### 3.4 P1：S1 全程回放

命令与产物见 `commands.log` / `phase3_replay.json`。

| 通道 | 回放周期 | `obstacles_mps == 0` | 最低速度 | 首次 0 |
|---|---|---|---|---|
| **雷达（本轮的近场通道）** | 4300 | **0** | 25.0 | — |
| 相机（记录的最近重叠 + 保险杠间隙语义） | 315 | **75** | 0.0 | t = 31.65 s，间隙 4.89 m |

* **P1 判据 1（没有任何 `obstacles_mps==0`）在雷达通道上成立**；融合通道是
  雷达通道与未关联相机检测的并集，而这两者在离线回放里都不产生 0（雷达 0 个、
  相机只在“已被雷达判为走廊外”的那些周期产生 0，见下）。
* 相机通道单独回放会在 t = 31.65 s 起产生 75 个 0 速度周期（间隙 4.89 m ≤ 5.0）：
  这正是**相机横向区间被截断压缩**造成的误停。这些周期必须由关联 + 走廊判决
  消除；第 4 阶段的 trace 用 `range_fusion.dropped_detections > 0` 与
  `obstacles_mps == 0` 计数来复核。

**为什么“相机只在走廊外产生 0”**：这 75 个周期全部是对 GRID_PARKED_006 的检测，
而雷达在同一时刻把该车的簇判在走廊之外（2.6–3.9 m > 2.10 m），因此融合会把这
些检测移除。离线回放无法直接复现关联（trace 只保存最近的**重叠**检测，没有
bbox），所以第 4 阶段必须用真实运行复核；这也是提示词 §3.6 要求的“列出这些
周期和几何数据”。

### 3.5 P2：S2 回放（真实前车）

| 量 | 结果 |
|---|---|
| 雷达通道 `obstacles_mps == 0` | 1300 / 1300 个回放周期（首次 t = 2.01 s） |
| 首次 0 时的保险杠间隙 | **3.524 m**（几何值：8.0 − 0.70 − 3.6775 = 3.6225） |
| 之后是否释放 | **否**（0 次 > 0） |
| 停车时速度 | 0.0009 m/s |
| 估算停止距离（4.0 m/s²，取自本轮 S2 trace 满刹实测 3.36→0.02 m/s / 0.8 s） | 0.000 m |
| 预计最终间隙 | **3.524 m ≥ 2.0 m**，不接触 |

**与提示词的窗口判据不一致**：提示词要求“第一次 `obstacles_mps==0` 时的保险杠
间隙落在 **[4.0, 6.0] m**”，实测是 **3.524 m**。原因是场景本身就把车放在了停车
带里面：ego 后轴到 actor 根节点 8.000 m，减 actor 尾部 0.70 m（ToyotaPriusSimple
碰撞盒 `translation 1.4`、长 4.2 m）、减 ego 前悬 3.6775 m = **3.6225 m**，
在 t = 0 就已经小于 `stop_distance_m = 5.0`。所以“从远处接近、在 5 m 处第一次
停车”在 8 m 场景里物理上不可能；[4.0, 6.0] 只有在车距 ≥ 9.4 m 时才可能。

这一条**没有通过**，本轮没有为了让窗口成立而改动任何阈值或语义。其余三条
（不释放、不接触、停下时间隙 ≥ 2.0 m）全部通过。详见 §5.2。

### 3.6 P3：真值几何表（r3c 停车位姿）

位姿取第二轮 trace 在 t = 32.37 s 的停车位姿
（`(-154.937452, -67.440956)`，航向 1.710344），路径用同一行的 7 点冻结路径
（长 5.009 m，终点横向 −0.388 m）。用 2D 射线求交生成扫描，用真实投影生成
bbox，再用生产 `GroundPlaneDistanceEstimator` 得到相机检测。

| 车道 | 距离（根节点到根节点） | 真实间隙 | 走廊距离 | 期望 | 实测 | 关联 |
|---|---|---|---|---|---|---|
| ego | 2–5 m | −2.45 … 0.55 | 0.06–0.48 | stop | **stop** | 无 bbox（接地点在画面外）→ 只有雷达 |
| ego | 6–8 m | 1.55 … 3.55 | 0.06–0.19 | stop | **stop** | 关联（相机截断在 7.37 m） |
| ego | 9 m | 4.55 | 0.07 | stop | **stop** | 关联 |
| ego | 10–12 m | 5.55 … 7.55 | 0.20–0.47 | slow | **slow**（2.76 / 7.76 / 12.76 m/s） | 关联 |
| adjacent | 2–12 m | −2.45 … 7.55 | 2.71–3.94 | no_effect | **no_effect**（25 m/s） | 有 bbox 的 6–12 m 全部**关联后被判为非威胁** |

**22/22 与真值期望一致**，其中 8 个 stop、3 个 slow、11 个 no_effect。
这张表同时说明两件事：(a) 2–5 m 的相机盲区由雷达补上；(b) 相邻车道 6–12 m 的
车在相机里“重叠”而被雷达判为走廊外——正是 GRID_PARKED_006 的机制。

### 3.7 单元测试

`tests/unit/test_issue29_range_obstacles.py`（28 条，含 P1/P2 各一条真实扫描
回归、P3 的几何生成逻辑、`front_overhang_m=0` 与无扫描时逐位不变、B3 的
0.0035 / 0.9 m 两个符号用例）。夹具 `tests/unit/fixtures/issue29_round3_scans.json`
是 S1 / S2 各 2 个真实周期（扫描 + 路径）的摘录。
---

## 4. 第 4 阶段：Webots 验收

本节四、五次运行使用的 head 是 `9619f6e`；之后只追加了一个**纯导入延迟**的修正
（`2149b42`：把 `group2_autonomy.perception.range_obstacles` 的导入推迟到第一次真正
有扫描的周期，避免文档构建被 OpenCV 依赖拖垮）。它不改变任何行为：提取器的构造参数
相同、状态从第一次扫描开始，无扫描的周期与之前逐位一致；1043 条测试全绿。

四次运行全部串行、单实例（runner 的 `process.json` 记录 `preexisting_webots_processes: []`、
workstation lock `release: "released"`）。world / policy / graph 的 sha256 与第二轮相同
（`a9de04d7…` / `753648b7…` / `e0165de2…`）。HEAD = `9619f6e`。

### 4.1 `normal_F_left`（融合生效）

产物 `phase4-normal-F-left-run/`，检查脚本 `phase4_check.py` 输出
`phase4_normal_f_left_check.json`（**overall: true**）。

runner 原文：

```json
{"output": ".../phase4-normal-F-left-run", "status": "FINAL_PASS", "scenario_id": "normal_F_left",
 "bounded_runner_exit_code": 0, "final_analysis_status": "PASS",
 "assertions": [{"assertion": "expected_edge_in_a_star_route", "status": "PASS"},
                {"assertion": "exact_permission_identity", "status": "PASS"},
                {"assertion": "lane_change_complete", "status": "PASS"}]}
```

| 判据 | 结果 |
|---|---|
| runner FINAL_PASS + 退出码 0 | **PASS** |
| analyzer `status/safety_status/invariant_violation_count` | **PASS / PASS / 0**（4500 样本） |
| verifier `complete` | **true**，完成于 33.67 s |
| 完成前后 ±1 s：无急停、无 HOLD | **PASS**（201 个周期，0 次急停，0 个 HOLD） |
| 全程 HOLD 周期 | **0** |
| `obstacles_mps == 0` 的周期 | **0**（因此没有可归因到 GRID_PARKED_006 的 0 速度周期） |
| trace 有 §3.4(d) 字段 | **PASS**（4300 个融合周期，`range_fusion` 字段完整率 4300/4300） |
| 仿真速度 vs 0.204× | **0.2296×**（Webots 子进程 196.0 s / 45 s），未退化 |

融合活动：`associated_detections = 410`、`dropped_detections = 410`、
`unassociated_camera_detections = 2931`、`lidar_only_count = 0`；
`obstacles_mps` 全程 25.0（**连减速都没有**），t = 31–33 s 的每次融合都记录
`nearest_in_corridor = null`。也就是说，§3.4 里相机通道会误停的那 410 个检测，
全部被雷达判为走廊外并移除，停车与减速都没有发生。

### 4.2 N1（`adjacent_lane_actor_F_left`，融合生效）

产物 `phase4-neg-adjacent-lane-actor-F-left/`，oracle `near_field_oracle.py` →
`phase4_n1_near_field.json`（退出码 0，三条判定全 true）。

| 判据 | 结果 |
|---|---|
| 全程最小保险杠间隙 > 0 | **3.6217 m** → PASS |
| 停车时间隙 ≥ 2.0 m | **3.6239 m** → PASS |
| 第一次 `obstacles_mps == 0` | **t = 2.010 s**，间隙 3.6239 m |
| 停车后不再释放 | **PASS**（0 次 > 0） |

runner 退出码 **2**、verifier `status = FAIL`：因为 #22 verifier 仍期望"换道完成"，
而本 case 的正确答案是**停在原地等待**（8 m 前车对 25 m 换道物理不可达）。
按提示词 §6.2，判定不使用该 verifier。Webots 子进程本身 `timed_out: false`、
`exit_code: 0`、墙钟 88.7 s / 15 s。

### 4.3 N2（`front_gap_below_15_F_left`，gate 拒绝）

产物 `phase4-neg-front-gap-below-15-F-left/`。runner 退出码 **0**，verifier
`status = PASS`，`expected_gate_branch = front_gap_below_minimum` 已观测到。
trace：277 行，gate 原因 `{navigation_not_active: 200, front_gap_below_minimum: 77}`，
accepted 0 行、EXECUTING 0 行、`unsafe_accepted_or_maintained_rows = []`。
**gate 的拒绝判定没有变化。**

一个如实记录的行为差异：该 run 的最后 77 个周期 `obstacles_mps = 0`，因为此时
计划路径只有 **1 个点**（路径退化），雷达走廊无法定义 → 按 fail-closed 停车。
ego 的运动与第二轮逐点相同（最大速度 2.256 m/s，最后 0），因为 `target_speed`
本来就是 0；**它没有改变任何判定**，但说明"路径退化时雷达通道会停车"这一保守行为。

### 4.4 #21 停车点复验（`no_permission_runtime_deny`）

产物 `phase4-issue21-deny/`。runner 原文：`status = RUNNER_FAILED`、
`bounded_runner_exit_code = 2`、断言 `wait_before_boundary` = **FAIL**
（另两条 PASS）。analyzer：`status = FAIL`、`safety_status = PASS`、
`invariant_violation_count = 0`。

| 量 | 本轮 | 之前的证据 |
|---|---|---|
| `minimum_waiting_body_clearance_to_permission_boundary_m` | **0.88499 m** | 0.88503 m |
| `minimum_body_clearance_to_permission_boundary_m`（全程） | **−2.8398 m** | +0.88503 m |
| 样本数 / 被拒绝样本 | 4101 / 2038 | 762 / 212 |

**停车点本身没有变化（0.885 m，与旧证据一致）**，唯一失败的是
`wait_before_boundary` 这一条断言。根因在该断言的取样范围：

1. 本轮该 case 跑满 41 s（旧证据只跑到 7.62 s，因为当时用了更短的仿真预算），
   所以 ego 在 deny 窗口结束（t = 10 s）之后**合法地**完成了换道（25.88 s 接受，
   33.67 s 完成）。
2. 完成那一行（t = 33.67）的 `final_gate_result` 被 trace 契约标成 `denied`
   （原因 `change_completed_progress_feedback_pending`），而车身已经越过边界，
   于是它的车身余量为负。
3. `wait_before_boundary` 的判据是"**所有** denied 行的车身余量 ≥ 0"
   （`analyze_lane_change_trace.py:1503-1521`），因此这一行让整条断言 FAIL。
   其余 2037 个 denied 样本的最小余量就是 0.885 m。

这一行**不是本轮引入的**：同样的 `change_completed_progress_feedback_pending`
denied 行在第二轮的 `normal_F_left` trace 里就存在（t = 33.67，已验证两轮 trace
逐条相同），只是旧的 #21 证据没跑到完成那一刻。本轮**没有**修改这个断言，也没有
修改 trace 分类去迁就它（那会削弱 oracle）。结论：**4.4 的 "wait_before_boundary
为 PASS" 未满足**，停车点复验（0.885 m）通过。见 §5.2 与 §5.4 的后续 issue。

### 4.5 清理确认

* 四次运行前后 `Get-Process -Name webots*` 为空；每次运行的 `process.json` 都记录
  `preexisting_webots_processes: []` 与 `workstation lock release: "released"`。
* 三个 `controllers/*/runtime.ini` 由 runner 的 `runtime_ini_overrides.json` 守卫
  改写并还原，仍是 `git status` 的 `??` 未跟踪文件，**未提交**。
* 所有 console log 用 `Out-File -Encoding utf8` 写出；另用 `to_utf8.py` 检查并转换了
  早期用 `*>` 产生的 UTF-16 文件（共 3 个）。
---

## 5. 结论

### 5.1 完成判据对照（§8）

| # | 判据 | 结果 | 证据 |
|---|---|---|---|
| 1 | PR 中没有大于 5 MB 的 trace，也没有 UTF-16 文件 | **PASS** | 两个 34.6 / 37.6 MB trace 已 `git rm --cached` + TRACE_POINTER；9 个 UTF-16 文件转 UTF-8；本轮的 3 个 `*>` 日志也转成 UTF-8（`to_utf8.py`） |
| 2 | 外参中位误差 ≤ 0.10 m，杂点已解释 | **PASS** | 0.0428 m（S1）/ 0.0434 m（S2）；S1 走廊内杂点 0 个周期，S2 8 个周期全部是接触前俯仰 |
| 3a | P1 | **PASS** | 雷达通道 0/4300 个 0 速度周期；相机通道的 75 个 0 速度周期在融合运行里全部被 `dropped_detections` 解释 |
| 3b | P2 | **部分未满足** | 不释放、不接触、停下时间隙 3.62 m ≥ 2.0 m 全部通过；**窗口 [4.0, 6.0] 不满足（3.524 m）**，原因是场景初始就已在停车带内（§3.5） |
| 3c | P3 | **PASS** | 22/22 与真值期望一致（8 stop / 3 slow / 11 no effect） |
| 4a | 第 4 阶段 `normal_F_left` | **PASS** | 8/8 检查（runner/analyzer/verifier/窗口/无 HOLD/无 0/融合字段/速度） |
| 4b | 第 4 阶段 N1 | **PASS** | 不接触、停车时间隙 3.624 m、不释放 |
| 4c | 第 4 阶段 N2 | **PASS** | gate 分支 `front_gap_below_minimum`、77 行拒绝、0 accepted |
| 4d | 第 4 阶段 #21 停车点 | **停车点 PASS（0.885 m），`wait_before_boundary` FAIL** | §4.4：唯一的负余量 denied 行是完成握手行（t = 33.67），不是越界 |
| 5 | 阈值数字没有调低 | **PASS** | `stop 5.0 / slow 10.0 / margin 0.35 / hysteresis 1.0 / missed 1` 与 main 逐项相同；只新增参数 |
| 6 | `front_overhang_m=0` 与 `lidar_name=None` 行为逐位不变 | **PASS** | 单测 `test_front_overhang_zero_keeps_the_legacy_thresholds`、`test_adapter_without_lidar_name_is_unchanged`；1037 条测试全绿 |
| 7 | `src/` 中没有 Webots 依赖 | **PASS** | 只有 `adapters/webots/` 自身引用 Webots；决策模块只有注释提到 |
| 8 | CI 绿 | 本地 **1037 passed + ruff clean**；远端 CI 需推送后确认 | — |

### 5.2 未满足的两项（如实上报）

1. **P2 的窗口 [4.0, 6.0] m**：实测第一次停车间隙 3.524 m（几何值 3.6225 m）。
   场景把车放在 8.000 m 处，减去 0.70 m 车尾与 3.6775 m 前悬，t = 0 就只有
   3.62 m，已经在 `stop_distance_m = 5.0` 的带内。**不是阈值问题，也没有为了
   让窗口成立而改任何语义**；其余三条安全判据全部通过。
2. **#21 `wait_before_boundary`**：停车点行为与旧证据一致（0.885 m），但
   analyzer 把 t = 33.67 的完成握手行（`change_completed_progress_feedback_pending`）
   也算作 denied，而该行的车身已越过边界，导致断言 FAIL。这一行在第二轮的
   `normal_F_left` trace 里同样存在，**不是本轮引入的**；本轮没有修改断言或
   trace 分类去迁就它。

### 5.3 本轮确实做到的事

* 真实前车（8.0 m 静止车）在 Webots 里被**停住**：N1 第一次 `obstacles_mps == 0`
  在 t = 2.010 s，间隙 3.624 m，之后不再释放，全程不接触（最小间隙 3.6217 m）。
* 路边停放的 GRID_PARKED_006 **不再误停，也不再误减速**：`normal_F_left` 全程
  `obstacles_mps = 25.0`、0 个 0 速度周期、0 个 HOLD，换道在 33.67 s 正常完成。
* 融合的因果链在 trace 里可查：410 个相机检测被雷达判为走廊外并移除
  （`dropped_detections = 410`），全程 `nearest_in_corridor = null`。
* 离线 P3 表证明融合在 2–5 m 的相机盲区由雷达补上、在相邻车道由雷达判为
  非威胁，22/22 与真值一致。

### 5.4 已知限制（只记录，不在本轮修）

1. 雷达是**单层、水平、离地 0.7888 m**：Tesla 在雷达平面上只有座舱盒
   （x ∈ [−0.77, 2.13]、半宽 0.75），比碰撞盒短 0.11 m；Lincoln / Range Rover 的
   下车身盒上沿只比雷达高 9 mm / 6 mm，悬挂俯仰就可能让雷达只看到更窄的座舱。
   比 0.79 m 更低的障碍（路缘、矮墩）只能靠相机。
2. 急刹俯仰会让水平雷达打到地面：S2 接触前的 8 个走廊内杂点周期就是这个机制。
3. 相机 bbox 的横向压缩与截断（ROUND_CAUSE §4，约 1.1 m）、相机测距整体偏远
   1.7–2.4 m、近距离 YOLO 丢失目标——这些仍然是相机通道的固有问题，本轮只是
   在有雷达关联时绕开它们。
4. **路径退化（少于 2 个点）时雷达通道 fail-closed 停车**：N2 最后 77 个周期
   可见。行为保守，不影响该 case 判定，但真值上"没有路径"并不等于"前方有障碍"。
5. `stop_distance_m` 现在已经按保险杠间隙定义（5.0 m），但停车标志与停止线仍是
   旧的"到停止线的距离"语义——两者是否统一需要维护者决定。
6. `#21` 的完成握手行把 `final_gate_result` 记成 `denied`，与"已完成"矛盾，
   会让 `wait_before_boundary` 这类"所有 denied 行都非负"的断言误判。

### 5.5 结论

**本轮不建议直接关闭 #29。** 安全目标（真实前车能被停住、路边车不误停）已经
在真实 Webots 闭环里达成，且 8 项完成判据里 6 项通过、1 项部分（P2 窗口）、
1 项部分（#21 断言）。剩下两项都是"判据/工具与场景几何不一致"，不是安全回退，
已记录到新的 follow-up issue。
