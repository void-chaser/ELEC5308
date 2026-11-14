# A4 坐标系审计表（issue #29 / 第二轮 阶段 A）

- run id：`issue29-round2-20261022-b1`
- 分支：`fix/issue29-lane-change-obstacle-stop`
- 方式：只读审计 `src/` 与 `examples/webots_demo/`；不重做 A1 测量，不运行任何代码。
- 上游事实（直接引用，本轮不重测）：相机离地 `1.7178 m`、`pitch = 0`、光心在车辆原点前方 `1.72 m`（`examples/webots_demo/controllers/group2_demo/camera_geometry.py:31`、`:34`、`:37`；`docs/issue29-evidence/issue29-rootcause-20261022-a1/ROOT_CAUSE.md:50-56`）。规划路径/车道几何的约定原点是**车辆原点（后轴）**（`ROOT_CAUSE.md:59-62`）。

## 0. 结论

1. 除 `GroundPlaneDistanceEstimator` 外，**所有像素→地面的投影仍以相机地面点为原点**：`lane.py:64-136`（`:112` 的 `scale` 只减高度、不平移）、`hazard.py:62-70`、`stop_line.py:49-58`、`multitask_road.py:459-469`、`deep_lane.py:139-147` 都没有 `camera_forward_offset_m`。
2. 距离估计是**自洽**的：`distance.py:134` 给出车体系 `distance_m`，`distance.py:144-164` 的 `lateral_bounds_m` 是同一地面接触点的横向值（按相机深度缩放，`:126-128` 已说明），二者仍描述同一物理点，不需要二次平移。
3. 决策路径里真正把两种坐标系放进同一个比较的只有两处：`basic_planner.py:1538-1548`（车体系 `distance_m` → 相机系车道边界插值）与 `lane_change_observation.py:833-846`（相机系视觉中心线 → 车体系地图带）。
4. `_select_base_path` 的 `lane.centreline` 分支（`basic_planner.py:969-970`）返回相机系点列；有两个可达路径把它送进 `_speed_from_obstacles`（`:577-582`），其中“换道返回完成”那一拍（`:439-447`）在当前 demo 配置下可达，但被同拍的 `lane_change_hold`（`:446`、`:619-620`）压成 0 速度。
5. 1.72 m 前向平移对横向判定的影响 ≈ `1.72 * |dy/dx|`；对纵向判定是把同一物理间距整体抬高 1.72 m（占 `stop_distance_m = 5.0` 的 34%，`basic_planner.py:59`）。

## 1. 三种坐标系与本文口径

| 名称 | 原点 | 用途 | 证据 |
|---|---|---|---|
| 车体系 V | 车辆原点（后轴），x 前、y 左 | 规划路径、换道冻结路径、导航局部路径、`distance_m` | `ROOT_CAUSE.md:59-62`；`basic_planner.py:644-646`、`:894-908`；`navigation_guidance.py:24-28` |
| 相机地面系 C | 相机光心的地面投影，x 前、y 左 | 所有 `_pixel_to_local_ground` 输出、车道/中心线点列 | `lane.py:64-136` |
| 世界系 W | ENU | 地图节点、冻结换道路径 | `basic_planner.py:869-871`；`navigation_guidance.py:26-28` |

平移关系：`f_V = f_C + 1.72`。C 系能看到的最小地面前向约 `5.59 m`（`camera_geometry.py:47-62`；`tests/unit/test_issue29_camera_frame.py:166`），折算到车体系是 `7.31 m`。

文档口径互相矛盾（只记录事实，不在本阶段裁决）：

- `core/types.py:76` 说 `LaneResult` 是 "local vehicle coordinates"，但生产方都是 C 系。
- `core/types.py:128-132` 说 `distance_m` 是车体系，`:217-219` 说 `stop_line_distance_m` 是 "camera ground origin"：同一个 `PerceptionResult` 里存在两种原点。
- `navigation_guidance.py:60` 说 `local_path_m` 与车道中心线"同帧"，实际两者原点差 1.72 m。

## 2. 生产方审计

检索口径：全仓搜索 `camera_forward_offset_m`、`_pixel_to_local_ground`、`_project_points_to_local`、`distance_m`、`to_vehicle_frame`，并逐个通读下表列出的函数体；"已加 offset"指该函数体内是否出现前向平移项，不看调用方。

### 2.0 帧-量对照总表（索引）

| 量 | 声明的帧 | 实际帧 | 生产方 | 首个消费者 |
|---|---|---|---|---|
| `LaneResult.centreline/left_boundary/right_boundary` | V（`core/types.py:76`） | **C** | `lane.py:501-508` / `multitask_road.py:484-491` / `deep_lane.py:329-336` | `basic_planner.py:969-970` |
| `LaneResult.lateral_offset_m` | 最近样本横向（`core/types.py:87-91`） | **C**（最近样本 ≥ 相机前 5.65 m） | `lane_offset.py:20` | 无决策消费者（仅诊断） |
| `Detection.distance_m` | V（`core/types.py:128-132`） | **V** | `distance.py:134` | `basic_planner.py:1493`、`:1538` |
| `Detection.lateral_bounds_m` | 在 `distance_m` 处取值（`core/types.py:133-136`） | **V**（同一点） | `distance.py:161-164` | `basic_planner.py:1508-1512` |
| `PerceptionResult.stop_line_distance_m` | C（`core/types.py:217-219`） | **C** | `stop_line.py:97-102` | 仅 `evaluation.py:20` |
| `TrafficCondition.distance_m` | 未声明 | **C（视宽斜距）** | `traffic_sign_distance.py:73-77` | `basic_planner.py:1833`、`:1858`、`:1882` |
| overlay 输入 `(forward, lateral)` | 未声明 | 入参按 **C** 解释 | `group2_demo.py:512-551` | `group2_demo.py:583` |
| 地图车道节点 | V | **V** | `lane_change_observation.py:547` | `lane_change_observation.py:833-846` |

### 2.1 像素 → 地面

| # | 生产方（文件:行） | 输入 | 输出原点 | 已加 offset | 默认 | 备注 |
|---|---|---|---|---|---|---|
| P1 | `perception/lane.py:64-136` `_pixel_to_local_ground` | 像素 `(u,v)` + 4 元 metadata | **C** | **否** | — | `:112` `scale = -camera_height_m / vehicle_up`；`:117-118` 直接输出；`:127` 丢弃 `>30 m`，`:130` 丢弃 `abs(lat) > 8 m` |
| P2 | `perception/lane.py:201-230` `_project_points_to_local` | C 系像素点列 | **C** | 否 | — | 逐点调用 P1（`:217-225`），无平移步骤 |
| P3 | `perception/lane.py:232-508` `LaneDetector.detect` | `ImageFrame` | **C** | 否 | — | 三次投影 `:355-383`；`LaneResult` 在 `:501-508`；`lateral_offset_m` 由 `:505` 取最近样本（`lane_offset.py:20`） |
| P4 | `perception/multitask_road.py:440-492` `CorridorLaneDetector.detect` | ego_corridor 概率图 | **C** | 否 | — | `project()` 在 `:459-469`，输出 `:471-473`、`:484-491`；**demo 默认后端**（`group2_demo.py:322`） |
| P5 | `perception/deep_lane.py:123-147` `_project_boundary` | 像素边界 | **C** | 否 | — | `:139-147` 直接调 P2；`:271` docstring 却写 "vehicle-local metres" |
| P6 | `perception/hazard.py:62-70` `HazardFilter.filter` | bbox 底边中点 | **C** | 否 | — | 前向 `:75`；随后在**同一 C 系**车道点上插值 `:80-90`（内部自洽） |
| P7 | `perception/stop_line.py:49-58`（`project`） | 条纹近边像素（`:82`） | **C** | 否 | — | 只输出标量距离（`:85`、`:97-102`）；`:19` 明说 "forward metres from the camera ground origin" |
| P8 | `group2_demo.py:458-565` `project_ground_point_to_pixel` | `(forward, lateral)` | **C**（反投影） | **否** | — | `:474-484` 必需字段没有 `camera_forward_offset_m`；`:526-537` 把入参直接当 C 系前向 |

### 2.2 距离估计

| # | 生产方（文件:行） | 输入 | 输出原点 | 已加 offset | 默认 | 备注 |
|---|---|---|---|---|---|---|
| D1 | `perception/distance.py:81-170` `estimate` | bbox bottom | **V** | **是**（`:134`） | `0.0`（`:33`） | `camera_depth_m` 保持 C 系（`:129-132`），`distance_m = camera_depth_m + offset` |
| D2 | `perception/distance.py:144-164` `lateral_bounds_m` | bbox 左右列 | 取值站点 = 接触点（= 车体系 `distance_m`） | 无需 | — | `:155-160` 用 `camera_depth_m` 缩放；这是同一点的角展宽，平移不改变横向值 |
| D3 | `perception/pipeline.py:248-310` `_add_distances` | `frame.camera_info` | 继承 D1/D2 | 转发（`:274`、`:282`） | `.get(..., 0.0)`（`:274`） | `:269` 只要求 3 个字段；缺 `camera_forward_offset_m` 时静默为相机系 |
| D4 | `perception/traffic_sign_distance.py:36-82` | bbox 宽度（视宽） | C（斜距） | 否 | — | 非地面投影（`:73-77`）；但 `basic_planner.py:1858` 用 `slow_distance_m*2 = 20 m`、`:1882` 用 STOP 距离做判据，故同样偏短约 1.72 m（斜距未加原点平移） |

### 2.3 camera_info 发布方

| 适配器 | 发布字段 | `camera_forward_offset_m` | 证据 |
|---|---|---|---|
| Webots | width/height/projection_model/hfov/vfov/height_m/pitch/offset | **是**（值 = `camera_geometry.py:37`） | `adapters/webots/adapter.py:336-345`；签名默认 `0.0` 在 `:107`；实参 `group2_demo.py:1163-1169` |
| CARLA | width/height/projection_model/hfov/vfov/height_m/pitch | **否** | `adapters/carla/adapter.py:106-114`；`camera_height_m` 默认 `1.4`（`:36`） |
| highway-env | `projection_model = "world_surface"` | 否 | `adapters/highway_env/adapter.py:53-57`；因此 `lane.py:148-149` 与 `pipeline.py:260-261` 都不产生地面度量 |

## 3. 消费方审计

| # | 消费方（文件:行） | 拿到的量 | 量真实帧 | 被当作 | 一致？ |
|---|---|---|---|---|---|
| C1 | `basic_planner.py:1493` `_obstacle_overlaps_path`：`x = distance_m` | `Detection.distance_m` | V | V | 一致（前提是路径为 V 系，见 C2） |
| C2 | `basic_planner.py:577-582` → `:1388-1405` 的 `waypoints` | 冻结换道路径（`:894-908`）或导航路径（`navigation_guidance.py:24-28`） | V | V | 一致；但 `lane.centreline` 分支（`:969-970`）是 C 系，见 4.4 |
| C3 | `basic_planner.py:1538-1548` `_obstacle_overlaps_lane` | `distance_m`(V) + `lane.left/right_boundary`(C) | V + C | 同一站点 | **不一致** |
| C4 | `basic_planner.py:1563-1598` `_boundary_lateral_at_forward` | 边界点列 + 车体系站点 | C | V | `:1592-1598` 只做 `np.interp`，无帧换算 |
| C5 | `basic_planner.py:1506`、`:1508-1512` | `lateral_bounds_m` 与路径横向值 | V + V | V | 一致（见 D2）；残余误差来自 billboard 投影（`ROOT_CAUSE.md:140-150`），不是坐标系 |
| C6 | `basic_planner.py:1444-1447`（`stop_distance_m = 5.0`，`:59`）、`:1459-1470`（`slow_distance_m = 10.0`，`:60`） | `distance_m` | V | 阈值 | 阈值未随 B2 重标定（见 4.2） |
| C7 | `perception/hazard.py:75-96` | 自算 C 系前向 + C 系车道 | C + C | 同一站点 | 一致；但其站点比 `distance_m` 小 1.72 m（同一物理点，两种标号） |
| C8 | `lane_change_observation.py:833-846` `_execution_visual_band_conflict` | `centre`(C) vs `map_source/target`(V) | C + V | 同一站点 | **不一致** |
| C9 | `lane_change_observation.py:557-569` `_local_visual_points` | `lane_result.*` | C | 原样透传（docstring `:558` 只写 "camera polyline"） | C 系 |
| C10 | `lane_change_observation.py:542-554` `_local_map_points` | 地图节点 | V | V | 一致（`to_vehicle_frame`，`:547`） |
| C11 | `lane_change_observation.py:452-474`、`:477-503`（IDLE 视觉门） | `centreline`(C) vs 地图(V) | C + V | 同一站点 | 与 C8 同源缺陷 |
| C12 | `group2_demo.py:786-829` overlay | 车道(C) 与 `planned_path.waypoints`(V) | C + V | 同一反投影 | 车道两色自洽；绿色路径整体前移 1.72 m |
| C13 | `pipeline.py:213` → `types.py:217-219` | `stop_line_distance_m` | C | 字段语义 | 语义与生产方一致；与 `distance_m`(V) 不同帧，目前无决策消费者（`basic_planner.py:398` 只置 None；`evaluation.py:20` 仅记录） |

## 4. 当前帧不一致的具体位置与偏差量级

### 4.1 站点差（横向判定）

`basic_planner.py:1538-1548`：`forward_m = float(detection.distance_m)` 是车体系，紧接着 `:1540-1548` 把同一数字当作 C 系横坐标索引 `lane.left_boundary/right_boundary`。等价于用“车体系 10.0 m 处的物体”去比“相机系 10.0 m（= 车体系 11.72 m）处的车道横向值”。

| 位置 | 混用 | 偏差 | 量级 |
|---|---|---|---|
| `basic_planner.py:1538-1548` | V 站点 → C 车道插值 | 站点整体 +1.72 m | 直道 ≈0；弯道 ≈`1.72*abs(dy/dx)` |
| `lane_change_observation.py:834-846` | C 视觉中心线 → V 地图带 | 视觉样本实际在 V 系 `s+1.72`，地图带在 `s` | 同上 |
| `lane_change_observation.py:468-471` | 同 C8，且用最近样本而非插值 | 附加最多半个样本间距 | 未确认 |
| `group2_demo.py:583`、`:823-829` | V 路径点 → C 反投影 | 绿色路径前移 1.72 m | 仅显示 |

数值示意（推导，非本轮测量）：以自车与车道切线对齐、半径 `R` 的圆弧近似 `y(x) ≈ x²/(2R)`，则在站点 `s` 处 `dy/dx ≈ s/R`，修正前后横向差 `Δy ≈ 1.72*s/R`：

| R | s = 5 m | s = 10 m | s = 15 m |
|---|---|---|---|
| 25 m（城市路口转弯） | 0.34 m | 0.69 m | 1.03 m |
| 50 m | 0.17 m | 0.34 m | 0.52 m |
| 100 m | 0.09 m | 0.17 m | 0.26 m |

对照容差：`VISUAL_BAND_LIMIT_M = 1.0 m`（`lane_change_observation.py:752`）与 `obstacle_lane_margin_m = 0.35`（`basic_planner.py:63`）。也就是说弯道工况下 1.72 m 的站点误差可以吃掉容差的三分之一到全部；直道工况（本 issue 的 `normal_F_left`）则接近 0。

### 4.2 阈值差（纵向判定）

- `distance.py:134` 的 `+1.72` 使同一物理间距的 `distance_m` 整体抬高 1.72 m；`stop_distance_m = 5.0`（`basic_planner.py:59`）与 `slow_distance_m = 10.0`（`:60`）没有重标定，因此 `basic_planner.py:1444-1447` 的停车判据物理含义从“相机前 5.0 m”变为“车原点前 5.0 m”。
- 与近距盲区叠加：C 系可投影最小前向约 `5.59 m`（`camera_geometry.py:47-62`），加 1.72 m 后 `distance_m` 可达最小值约 `7.31 m`，故车体系下的 `stop_distance_m = 5.0` 不可达，`slow_distance_m = 10.0` 只在 `7.31…10.0 m` 区间生效。
- 同一族但未受 B2 影响的字段：`TrafficCondition.distance_m`（视宽斜距，`traffic_sign_distance.py:73-77`）仍从相机量起，在 `basic_planner.py:1858`、`:1882` 处比“距车原点”短约 1.72 m；这是独立字段，不构成 B2 的自相矛盾，但属于同一类原点缺陷。

### 4.3 fail-closed 分支切换（横向判定的第二类影响）

`basic_planner.py:1495-1502` 要求站点落在某段路径的 `x` 区间内，否则 `return True`（当作重叠）。B2 把站点抬高 1.72 m 后，短路径更容易“越界”：r3c 的冻结路径终点是 `5.555 m`（`tests/unit/test_issue29_camera_frame.py:33`），任何车体系站点 `> 5.555` 的对象都会被 fail-closed 判为重叠，即使它在相邻车道。这是前向平移对横向判定的第二类影响（不是插值误差，而是命中哪条判定分支）。

### 4.4 `lane.centreline` 作为路径的两个入口

- `basic_planner.py:969-970`：可靠车道时直接返回 `lane.centreline`（C 系）。
- 入口 a（可达、但被掩盖）：换道“返回完成”那一拍在 `:443-447` 先 `_clear_lane_change()` 再 `_select_base_path`，而 `:440` 已把 `lane_change_active = True`，于是 `:577-582` 把 C 系路径传给 `_speed_from_obstacles`；同拍 `:446` 置 `lane_change_hold`，`:619-620` 把速度强制为 0，故当前无可观测后果。
- 入口 b（导航配置下可达）：`prefer_navigation_route` 为真且 `goal` 无 `waypoints` 时，`:969-970` 返回 C 系 `lane.centreline`，而 `:580` 的条件仍成立，路径照旧传入；`:1493` 的站点与路径因此不同帧。demo 中 `prefer_navigation_route = navigation_enabled`（`group2_demo.py:1248`），普通运行不触发；是否出现过无 waypoints 的 goal **未确认**。

### 4.5 已核对、不构成坐标系缺陷的两项

- `distance.py:144-164` 的 `lateral_bounds_m`：按 `camera_depth_m` 缩放等价于同一接触点的角展宽；平移只改 `distance_m`，不改横向值，与 `core/types.py:133-136` 的不变量相容。
- `hazard.py:62-96`：前向与车道插值都在 C 系，站点是该接触点的 C 系深度，内部自洽；它与 `_obstacle_overlaps_lane`（C3）对同一 detection 会用相差 1.72 m 的站点，是因为后者已切到 V 系。

## 5. #21 视觉车道带契约（`VISUAL_BAND_STATIONS_M`）的坐标系语义

契约（`lane_change_observation.py:752-757`、`:781-793`）：在**同一前向站点** 5/10/15 m 上，把相机视觉中心线的横向值与该站点的地图源/目标车道带比较，越界即 `centre_outside_lane_band`（`:870`），并作为 `visual_conflict` 参与拒绝（`:1339-1354`）；容差 `VISUAL_BAND_LIMIT_M = 1.0 m`（`:752`），最少样本 `VISUAL_BAND_MIN_SAMPLES = 2`（`:753`）。

| 站点 | 视觉侧（C 系）实际含义 | 地图侧（V 系）实际含义 | 是否同一物理断面 |
|---|---|---|---|
| 5.0 | 相机前 5.0 m | 车原点前 5.0 m（= 相机前 3.28 m） | 否；且 5.0 m 落在可见范围之外（见下） |
| 10.0 | 相机前 10.0 m（= 车 11.72 m） | 车原点前 10.0 m | 否，差 1.72 m |
| 15.0 | 相机前 15.0 m（= 车 16.72 m） | 车原点前 15.0 m | 否，差 1.72 m |

若把视觉中心线整体 +1.72 m 前移（即改成 V 系），同一站点上的横向取值变化：

- 直道（`dy/dx ≈ 0`）：比较值不变，影响 **≈ 0**；
- 弯道：比较值减少约 `1.72*|dy/dx|`（视觉样本从 V 系 `s+1.72` 移回 `s`）；
- 变化方向与符号：`dy/dx > 0`（车道中心随前向左移）时，现行比较取的是更远处、偏左更多的值，改到 V 系后该值变小；
- 该改动同时把视觉折线的最小前向从约 `5.65 m` 抬到约 `7.37 m`。`5.0 m` 站点**今天就已经不可用**（`_interpolated_lateral` 在 `:765-766` 对未包住的站点返回 `None`，`:837-838` 记 `usable: False`），所以有效样本今天只能是 10 与 15 两个，恰好等于下限 `VISUAL_BAND_MIN_SAMPLES`（`:753`），没有任何余量：15 m 一旦未被包住，`:882-888` 直接判冲突。
- 上述 5.65/7.37 m 由 `lane.py:109-118` 与 `camera_geometry.py:31`、`:39-44` 的常量推算（最低行 `v = 179`、`fy ≈ 292.9 px`、`h = 1.7178 m`、`pitch = 0`），**未在运行记录中核对**。

两种坐标系下“同一站点”的语义不同：在 C 系它表示“该像素行对应的地面距离”，是单目反投影唯一能给出的量；在 V 系它表示“距规划原点的里程”，是路径与地图带索引的量。两者相差一个固定前向平移，因此“同一前向站点”只在一个坐标系内部才是几何上一致的断面。若两侧都统一到 V 系（地图侧本来就在 V 系），上表第三列与第二列重合，比较才恢复为真正的同一断面。

## 6. 统一到车体系：改动清单

| # | 文件:行 | 一句话改动 |
|---|---|---|
| M1 | `perception/lane.py:139-198` | `_get_projection_metadata` 增加第 5 个返回值 `camera_forward_offset_m`（`camera_info.get(..., 0.0)`，兼容 CARLA/highway-env）。 |
| M2 | `perception/lane.py:64-136` | `_pixel_to_local_ground` 在 `:117-118` 之后把 offset 加进 `forward_m`，使输出直接是 V 系。 |
| M3 | `perception/lane.py:201-230`、`:355-383` | 把 offset 透传给 `_project_points_to_local` 的三个调用点。 |
| M4 | `perception/multitask_road.py:459-469` | `project()` 沿用 M3 的签名（默认后端走这条路），并注明输出为 V 系。 |
| M5 | `perception/deep_lane.py:139-147`、`:271` | 同上；并把 docstring 的 "vehicle-local metres" 与实现对齐。 |
| M6 | `perception/hazard.py:62-75` | 底点前向加 offset（或直接用 `detection.distance_m` 作站点），使 `:80-90` 的插值站点与 `distance_m` 同一标号。 |
| M7 | `perception/stop_line.py:49-58`、`:85`、`:19` | `project` 加 offset，并把 `:19` 的 "camera ground origin" 改成车体系（或保留 C 系但改字段名/文档）。 |
| M8 | `perception/pipeline.py:269-283` | 保留 0.0 兼容，但把 `camera_forward_offset_m` 的缺省语义显式写进必需/可选字段表。 |
| M9 | `adapters/carla/adapter.py:106-114` | 发布 `camera_forward_offset_m`（当前缺失，`pipeline.py:274` 静默取 0.0 → 仍是相机系）。 |
| M10 | `group2_demo.py:458-565` | `project_ground_point_to_pixel` 用 `forward_m - camera_forward_offset_m` 反投影，否则 overlay 的 V 系路径前移 1.72 m。 |
| M11 | `planning/basic_planner.py:1538-1548`、`:1563-1598` | 车道几何改为 V 系后删除隐式假设，并用注释/断言锁定 `_boundary_lateral_at_forward` 的输入帧。 |
| M12 | `planning/basic_planner.py:969-970`、`:439-447`、`:577-582` | 在 `_select_base_path` 的返回处标注帧，避免 C 系 `lane.centreline` 进入 `_speed_from_obstacles`。 |
| M13 | `lane_change_observation.py:557-569`、`:833-846` | `_local_visual_points` 明确自己假设的帧；统一后 `VISUAL_BAND_STATIONS_M`（`:754`）的 5.0 m 站点需重新定义。 |
| M14 | `navigation_guidance.py:60` | 修正“与车道中心线同帧”的说法（两者原点相差 1.72 m）。 |
| M15 | `core/types.py:76-95`、`:217-219` | M1–M7 落地后再把 `LaneResult` 声明为 V 系，`stop_line_distance_m` 的帧说明同步。 |
| M16 | `tests/unit/test_issue29_camera_frame.py:143-149` | 现有测试只锁定 `distance_m` 的平移不变性；补一条“车道/危险物/停止线同帧”的断言。 |

## 7. 未确认清单

1. CARLA 相机的实际前向安装偏移：`adapters/carla/adapter.py:29-51` 只接收 height/pitch，安装位姿来自外部 actor，仓库内无数据 → **未确认**。
2. demo 单帧视觉中心线的最大/最小前向：第 5 节的 5.65/7.37 m 是常量推算，未与 trace 对齐 → **未确认**。
3. 15 m 站点在真实帧里是否总被视觉折线包住（决定 `visual_band_valid_samples` 是否还能到 2）→ **未确认**。
4. 交叉口转弯车道的实际 `|dy/dx|`（把 4.1 的公式换算成米需要它）→ **未确认**。
5. `highway_env` 的 `world_surface`（`adapters/highway_env/adapter.py:53-57`）不产生地面度量，本表不覆盖其语义，是否需要单独审计 → **未确认**。
6. `lane_change_observation.py:468-471` 用“最近样本”而非插值，其附加误差量级 → **未确认**。
