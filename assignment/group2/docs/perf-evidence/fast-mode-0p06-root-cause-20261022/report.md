# Webots 城市场景 0.06x 实时速度：根因与结构性修复

日期：2026-10-22　分支：`fix/post-merge-pr18-followup`　任务范围：只修"打开后看起来卡住"的性能问题；不推进 Issue #21/#22 验收矩阵，不提交、不关闭 Issue。

## 0. 结论（TL;DR）

- **卡顿不是感知造成的，也不是物理/渲染造成的。** 真正的瓶颈是 Supervisor 侧 `lane_change_truth` 控制器在**每个 10 ms 物理步**都重新遍历整棵场景树做"场景车辆清点"（`discover_scene_vehicle_ids`）：每步 421 个节点、约 6–10 次 Webots API 往返/节点，实测 **136.4 ms/步**，占改前 160 ms 步预算的 85%。
- 改前实测：`25.73/420.7 = 0.061`、`21.47/373.5 = 0.057`（历史）→ 本轮复现 **0.0624 / 0.0621**（ego / supervisor 两侧独立计时）。
- 改后实测（同一场景、同一 fast/batch/渲染、同样 12 s）：**0.2923 / 0.2860**，约 **4.7 倍**；per-step 墙钟 160.1 ms → 34.2 ms。
- 感知与物理步长耦合确实是**第二**问题（感知约 36 ms/步：车道 16.6 + YOLO 14.8 + 跟踪 3.6 + 其余 ~1），但不是 0.06x 的主因（它与 Supervisor 的工作并行，被完全掩盖）；已用"相机 50 ms + 新帧门控"按传感速率契约解耦。
- **被数据否定的候选修复**：YOLO 输入 1280→320 只省 ≤0.8 ms/步（2%），却使真实城市帧上的原始检测数 8→3，故**保留 1280**；交通标志候选检测在真实帧上只占 0.38 ms/帧，随机噪声帧的 15 ms 热点不成立，故**不做**算法改写。
- 视角不跟车与速度无关：确认 `Viewpoint.follow "vehicle"` 与自车匹配（`BmwX5` PROTO 的 `name` 默认就是 `"vehicle"`，world 未覆盖），因此**不是名字不匹配**；不做世界修改，剩余假设（`followType "Mounted Shot"` + 场景脚本瞬移）需交互式会话确认。

## 1. 测量方法（先测量，不改业务逻辑）

### 1.1 分段计时器

新增 `src/group2_autonomy/perf.py`，由环境变量 `GROUP2_PROFILE_STEPS=1` 开启：

| 环境变量 | 作用 | 缺省 |
|---|---|---|
| `GROUP2_PROFILE_STEPS` | `1/true/yes/on` 时开启计时 | 关闭（`NULL_PROFILER`，共享 no-op context，不读时钟、不建文件） |
| `GROUP2_PROFILE_DIR` | 输出目录 | `$LANE_CHANGE_RUN_DIR` |
| `GROUP2_PROFILE_WINDOW` | 每 N 个控制步汇总一行 JSONL | 25 |

输出（运行目录下）：`profile_group2_demo_steps.jsonl`（ego 侧）、`profile_lane_change_truth_steps.jsonl`（Supervisor 侧）、以及各自的 `*.summary.json`（整轮精确分布）。每行含每个分段的 `n/total/mean/p50/p95/max`、`sim_per_wall`、`unattributed`。关闭时 `profiler.stage()` 返回同一个 no-op 对象（`tests/unit/test_step_profiler.py::test_null_profiler_never_reads_the_clock` 覆盖），因此对生产零开销、零 I/O。

计时点：

- ego：`driver.step()`、`read_frame`、`read_vehicle_state`、`perception.process` 及其子阶段（lane / segmenter / yolo / tracker / detection_distance / signs / sign_candidates / sign_inference / sign_tracker / sign_distance / lights / stop_line / hazard）、`lane_change.truth_read`、`lane_change.build`、`navigation.update`、`planner.plan`、`controller.compute`、`apply_control`、`trace.write`、`render.overlay`、`recorder.record`。
- Supervisor：`truth.supervisor.step`、`truth.snapshot`（`truth.inventory` / `truth.actor_reads`）、`truth.runtime.tick`、`truth.runtime.publisher_action`、`truth.serialize`、`truth.emit`、`truth.packet_log`。

### 1.2 运行方式

全部通过共享运行器（自带工作站锁、自动回收陈旧锁、运行后恢复 `runtime.ini`）：

```
PYTHONPATH=src GROUP2_PROFILE_STEPS=1 \
  elec5308/python.exe examples/webots_demo/tools/issue21_runtime_adapter.py \
  --case normal_F_left --simulation-time-s 12 --wall-time-s 900 \
  --output docs/perf-evidence/<run-id>
```

| run | 用途 | 配置 | sim/wall (ego / truth) |
|---|---|---|---|
| `perf-before-normal-F-left-20261022-a` | 改前 | 旧契约：相机每 10 ms、YOLO 1280、overlay 每步 | **0.0624 / 0.0621** |
| `perf-after-normal-F-left-20261022-c` | 改后（权威） | 相机 50 ms + 新帧门控、YOLO 1280、清点缓存 | **0.2923 / 0.2860** |
| `perf-after-normal-F-left-20261022-b` | imgsz 320 变体（仅评估） | 同上但 YOLO 320 | 0.2961 / 0.2895 |
| `perf-recording-20261022-a` | 录制真实相机帧（检测质量回放用） | 6 s，`ELEC5308_RECORD_DIR` | — |

> 说明（诚实口径）：改前后使用**同一份代码树**，仅用环境变量把传感器契约恢复成改前状态（`GROUP2_CAMERA_PERIOD_MS=10`、`GROUP2_OBJECT_IMAGE_SIZE=1280`、`GROUP2_FORCE_OVERLAY=1`）。这样改前/改后除"本轮修复"外没有别的差异（同一 world、同一模型、同一机器）。12 s 截断运行结束时 Issue #21 断言为 `INSUFFICIENT_EVIDENCE`（换道尚未完成），**这是刻意的**：本任务只做性能证据，不领取验收结论。

## 2. 改前时间分账（1000 个稳态步，sim 2.01→12.00 s，wall 160.1 s）

### 2.1 ego 控制器（`group2_demo`）

| stage | mean ms/步 | calls | p95 上界 ms | max ms |
|---|---:|---:|---:|---:|
| `driver.step` | **118.31** | 1000 | 153.76 | 163.88 |
| `perception.lane` | 16.55 | 1000 | 20.00 | 24.75 |
| `perception.yolo` | 14.82 | 1000 | 19.00 | 22.30 |
| `perception.tracker` | 3.56 | 1000 | 79.57 | 85.26 |
| `navigation.update` | 1.31 | 1000 | 1.24 | 158.38 |
| `render.overlay` | 1.21 | 1000 | 1.97 | 2.12 |
| `lane_change.truth_read` | 1.06 | 650 | 1.99 | **220.95** |
| `perception.signs` | 0.39 | 1000 | 0.63 | 0.84 |
| `perception.stop_line` | 0.39 | 1000 | 0.58 | 0.70 |
| `perception.sign_candidates` | 0.38 | 1000 | 0.61 | 0.82 |
| `perception.segmenter` | 0.31 | 1000 | 0.45 | 0.54 |
| `trace.write` | 0.16 | 1000 | 0.33 | 0.37 |

### 2.2 Supervisor（`lane_change_truth`）

| stage | mean ms/步 | calls | p95 上界 ms | max ms |
|---|---:|---:|---:|---:|
| `truth.snapshot` | **150.47** | 1000 | 181.53 | 891.55 |
| ├ `truth.inventory` | **136.39** | 1000 | 167.90 | 890.69 |
| └ `truth.actor_reads` | 14.01 | 1000 | 22.11 | 32.67 |
| `truth.supervisor.step`（物理/渲染/等待） | 8.70 | 1000 | 11.43 | 124.63 |
| `truth.runtime.tick` | 1.20 | 1000 | 1.76 | 21.72 |
| `truth.packet_log` | 0.19 | 1000 | 0.32 | 0.44 |
| `truth.serialize` | 0.18 | 1000 | 0.27 | 0.40 |
| `truth.emit` | 0.01 | 1000 | 0.04 | 0.24 |

### 2.3 账能对上

```
1/0.0624 × 10 ms ≈ 160.3 ms / 步
  truth.inventory        136.4 ms   (85%)
  truth.actor_reads       14.0 ms   ( 9%)
  physics/render/同步      8.7 ms   ( 5%)
  truth.runtime.tick       1.2 ms   ( 1%)
  pub/serialize/log        0.4 ms   ( 0%)
  -------------------------------------
  合计                   160.7 ms   ✓
```

ego 侧约 36 ms 感知 + 约 4 ms 其他（导航 1.3 / overlay 1.2 / 真值读取 1.1 / trace 0.2）与 Supervisor 的工作**并行**发生（Webots 每步等待所有控制器），因此它不叠加在 160 ms 之上，而是被 Supervisor 的 152 ms 完全掩盖——这正是"感知不是主因"的直接证据，也解释了为什么单纯优化感知最多只能把 0.06x 抬到 0.06x 附近。

### 2.4 为什么清点这么贵

`discover_scene_vehicle_ids()` 是"覆盖性校验"：它必须证明注册的 58 台车与实时场景一一对应，因此每个控制步都从根节点递归遍历允许的容器类型（Group/Pose/Transform/Solid/Slot），并对每个节点调用 `getDef / getTypeName / getBaseTypeName / getProto + Proto 链 / getField("model")`。本轮实测（`scene_inventory_cached` 启动记录）：**scanned_nodes = 421，found_vehicles = 58，errors = null**，单次耗时约 136 ms → **≈0.32 ms/节点**。这是 Webots Python API 的往返成本，不是算法复杂度问题；重新遍历本身在拓扑不变时纯属重复劳动。

> 反过来说：0.06x 的"卡住感"来自一个**每个物理步都做一次全场景审计**的诊断型控制器，它与感知/物理无关，因此把检测间隔或相机降频都救不了它。

## 3. 修复清单（按实测排序，与"改了什么/为什么/行为影响/其他调用方"）

### 3.1 修复 1（根因）：场景清点缓存 + 显式失效

- **改了什么**：`lane_change_truth.py` 新增 `SceneInventoryCache`。清点结果被缓存，仅在以下情况重算：(a) 某个注册 actor 的 `getFromDef` 找不到（同一步发现，`force=True`）；(b) 根节点 `children` 数量变化（场景脚本的插入/删除都在根层，同一步发现）；(c) 缓存超过 `INVENTORY_MAX_AGE_S = 0.5 s`（兜底嵌套编辑）。`make_snapshot(..., inventory_cache=None)` 的默认行为与旧实现完全一致，只有城市控制器传入缓存。
- **为什么**：136 ms/步 × 100 Hz 是纯粹的重复审计；而覆盖性语义并不需要每步重算，只需要"变化当步可见"。
- **行为影响**：`coverage_valid`、`missing_actor_ids`、`unregistered_actor_ids`、`inventory_error` 的逐包计算逻辑不变；注册 actor 消失、根层插入（含 `insert_unregistered_vehicle` 故障）仍然是**同一步**可见；只有"嵌套层级里被插入的未注册车辆"会延迟 ≤0.5 s 被标记（当前 harness 不做这种注入，已记录为已知边界）。
- **其他调用方**：`examples/webots_demo/tests/test_lane_change_scene_inventory.py` 的 7 个既有测试仍走无缓存路径，语义未变；新增 4 个缓存语义测试（复用/根层插入/注册 actor 消失/TTL 过期）。

### 3.2 修复 2：传感器速率契约（相机 50 ms + 新帧门控）

- **改了什么**：
  - `WebotsAdapter(..., camera_period_ms=None)`：`None` 保持旧行为（每个 basic time step 采样一次）；显式值时相机按该周期 `enable()`，GPS/Gyro/IMU 仍按 basic time step。周期必须是 basic time step 的正整数倍，否则 `ValueError`。
  - 适配器按采样边界缓存 `ImageFrame`：非采样步直接返回同一个 frame（`frame_id` 不增、时间戳保持原观测时间），并新增 `has_new_frame()`；时间戳取"最近一次采样边界"（`floor(t/period)*period`，且不超过当前时刻）。
  - `group2_demo` 显式设置 `CAMERA_PERIOD_MS = 50`（20 Hz，可用 `GROUP2_CAMERA_PERIOD_MS` 覆盖），planner 传 `max_perception_age_s=0.30`。
  - 新增 `FrameGatedPerception`（`src/group2_autonomy/perception/gating.py`）：仅当 `frame_id` 变化才调用整条感知管线；其余步返回缓存结果的 `is_fresh=False` 版本，**保留原始 `timestamp` 与每个 `observed_at`**；红绿灯降级为 `state="unknown", confidence=0.0`（不重复计票）；时间倒退时 `reset()` 整条管线。
- **为什么 50 ms**：规划速度上限 25 m/s → 50 ms 对应 1.25 m，远小于 10 m 的障碍减速视距；导航模式（本次验收使用的模式）上限 5 m/s → 0.25 m。最大复用年龄 0.30 s 是最坏情况下的 6 个相机周期，远小于 2 s 的红灯保持窗口，也远大于 40 ms 的正常复用延迟。
- **行为影响**：物理与控制仍每 10 ms 一步；感知以 20 Hz 更新、复用结果被显式标为不新鲜。控制质量：5 m/s × 50 ms = 0.25 m 的车道中心滞后，小于车道半宽（1.75 m）一个数量级。
- **其他调用方**：`camera_period_ms` 缺省为 `None` → `scripts/run_a2_perception.py`、`adapter_smoke_demo.py`、离线回放、全部既有单测行为不变；`BaselinePerceptionPipeline` 的 `min_detection_interval_s` 语义未动（默认仍 0.2 s）。

### 3.3 修复 3：Supervisor 真值通道不再积压

- **改了什么**：`group2_demo` 的换道观测工厂改为**每步**读一次真值接收器（原来只有"换道边进入视野"时才读）。
- **为什么**：改前实测 `lane_change.truth_read` 出现 **220.95 ms** 的单步尖峰：接收器 5.5 s 未读，队列积压约 550 个包，`read()` 会对每个排队包做 `json.loads` + 规范化 `json.dumps` 去重指纹，一次排空 ≈221 ms；同时那一步的包被判 `truth_snapshot_stale_or_future`。
- **行为影响**：队列长度稳定在 1，尖峰消失（改后 max 2.65 ms）；真值新鲜度检查（`MAX_TRUTH_AGE_S = 0.15`）不变、且更容易满足；`latest_lane_change_observation` 的更新时机不变（无请求时不写诊断）。

### 3.4 修复 4：headless 不再绘制无人查看的叠加层

- **改了什么**：`draw_camera_view` / `create_telemetry_panel` 只在 `display_enabled`（或诊断用 `GROUP2_FORCE_OVERLAY=1`）时执行。
- **为什么**：批处理/无人查看时这些 OpenCV 绘制是死工作量（实测 1.19–1.21 ms/步）。
- **行为影响**：交互式运行完全不变；本机 `_display_available()` 返回真，所以改后仍在绘制（1.19 ms），该修复只在真正无显示时生效。

### 3.5 评估后**拒绝**的修复

| 候选 | 实测 | 结论 |
|---|---|---|
| B. YOLO 1280 → 320 | 真实 121 帧原始检测：320→**3**、640→**21**、1280→**8**；p95 推理 9.1 / 9.6 / 13.1 ms；每控制步只省 0.8 ms（2%） | **拒绝**，保留 1280（不拿召回换 2%） |
| C. 交通标志候选检测改写 | 真实帧 `sign_candidates` = **0.38 ms/帧**（0.1% 步预算），随机噪声帧的 15 ms 不复现 | **不做**，无数据支持 |
| D. 世界/物理改动 | 物理+渲染+同步合计 ≤10 ms/步（p95 90 ms 的尾部是 API 争用，不是物理） | **不改世界语义** |
| 提高 `min_detection_interval_s`、关感知分支、改 `basicTimeStep` | — | 明令禁止，未采用 |

## 4. 改后时间分账（1100 个稳态步，sim 1.01→12.00 s，wall 37.6 s）

### 4.1 ego 控制器

| stage | mean ms/步 | calls | p95 上界 ms | max ms |
|---|---:|---:|---:|---:|
| `driver.step` | **22.16** | 1100 | 48.15 | 155.36 |
| `perception.lane` | 3.19 | **220** | 19.80 | 19.80 |
| `perception.yolo` | 2.78 | **220** | 26.51 | 26.51 |
| `lane_change.truth_read` | 1.34 | 1100 | 2.16 | 2.65 |
| `render.overlay` | 1.19 | 1100 | 2.18 | 2.75 |
| `navigation.update` | 1.00 | 1100 | 1.38 | 184.35 |
| `perception.tracker` | 0.61 | **220** | 67.75 | 67.75 |
| `trace.write` | 0.16 | 1100 | 0.31 | 0.44 |
| `perception.signs` | 0.08 | **220** | 0.62 | 0.62 |
| `perception.stop_line` | 0.07 | **220** | 0.58 | 0.58 |
| `perception.segmenter` | 0.06 | **220** | 0.52 | 0.52 |

`calls = 220 / 1100 = 20%`：每个感知分支都还在运行，且严格按 50 ms 契约（每 5 个控制步一次）。

### 4.2 Supervisor

| stage | mean ms/步 | calls | p95 上界 ms | max ms |
|---|---:|---:|---:|---:|
| `truth.snapshot` | **23.41** | 1100 | 44.17 | 884.75 |
| ├ `truth.actor_reads` | 20.96 | 1100 | 44.01 | 882.32 |
| └ `truth.inventory` | 2.38（摊薄） | 1100 | 0.52 | 141.74 |
| `truth.supervisor.step` | 9.96 | 1100 | 90.07 | 97.17 |
| `truth.runtime.tick` | 1.11 | 1100 | 1.72 | 4.71 |
| `truth.packet_log` + `serialize` + `emit` | 0.39 | 1100 | — | — |

### 4.3 账能对上

```
1/0.2923 × 10 ms ≈ 34.2 ms / 步（ego 视角）；Supervisor 视角 34.9 ms
  truth.actor_reads           20.96 ms   (60%)   ← 剩余瓶颈
  physics/render/同步          9.96 ms   (29%)
  truth.inventory（摊薄）       2.38 ms   ( 7%)   ← ≈19 次刷新 × ~138 ms 摊到 1100 步（0.5 s 一次 × 11 s）
  truth.runtime.tick           1.11 ms   ( 3%)
  pub/serialize/log            0.39 ms   ( 1%)
  --------------------------------------------
  合计                        34.8 ms   ✓
```

ego 侧自身工作从 **约 40 ms/步**（其中感知 36.1）降到 **约 10.5–12 ms/步**（感知 6.8 + 真值读取 1.34 + overlay 1.19 + 导航 1.0 + trace 0.16），已不是关键路径。

### 4.4 前后对照

| 项 | 改前 | 改后 | 变化 |
|---|---:|---:|---:|
| per-step 墙钟（ego） | 160.12 ms | 34.18 ms | −4.7× |
| per-step 墙钟（truth） | 160.84 ms | 34.94 ms | −4.6× |
| sim/wall（ego / truth） | 0.0624 / 0.0621 | **0.2923 / 0.2860** | ×4.7 |
| `truth.inventory` | 136.39 ms | 2.38 ms | −57× |
| `truth.actor_reads` | 14.01 ms | 20.96 ms | **上升**（见 §7） |
| 感知（per-step 摊薄） | 约 36.1 ms | 约 6.8 ms | −5.3× |
| `lane_change.truth_read` 尖峰 | 220.95 ms | 2.65 ms | −83× |

## 5. 安全语义影响分析

### 5.1 新鲜度契约（每个安全相关消费者）

| 消费者 | 用到的感知数据 | 允许的最大观测年龄 | 超龄行为 |
|---|---|---|---|
| `BasicPlanner`（车道/障碍/标志/红绿灯/停止线） | `PerceptionResult` 全部 | `max_perception_age_s = 0.30 s`（仅 demo 传入，缺省 `None` = 旧行为） | 丢弃全部观测 → `target_speed = 0`、`emergency_stop = True`（fail closed），不沿用旧帧 |
| 停车标志确认（`stop_sign_confirmation_s = 0.35 s`） | `TrafficCondition.timestamp` | 由规划器时间戳推进决定 | 复用帧时间戳不前进 → 不累计确认（新增测试覆盖） |
| 红灯保持（`traffic_light_persistence_s = 2.0 s`） | `TrafficCondition` | 复用帧的红绿灯被降级 `unknown/0.0` | 沿用既有"红灯不因观测过期而放行"逻辑 |
| 换道观测（Supervisor 真值） | `ActorSnapshot.timestamp_s` | `MAX_TRUTH_AGE_S = 0.15 s`（与相机无关，每步更新） | `truth_snapshot_stale_or_future` → 拒绝构造观测 → 规划器 hold |
| 换道观测（视觉一致性，辅助） | `PerceptionResult.lane_result` | `MAX_LANE_CHANGE_VISUAL_AGE_S = 0.20 s` | 超龄时**不**用旧车道结果做视觉冲突判定，并把 `visual_lane_result_age_s` 写入 trace；主判据仍是真值通道 |

`PerceptionResult.is_fresh` 与 `Detection.is_fresh` 为本轮新增字段（默认 `True`），复用路径显式置 `False`；`TrafficCondition.is_fresh` 沿用既有字段。

### 5.2 trace 新增字段

`ego_trace.jsonl` 每周期新增：`perception_timestamp_s`、`perception_age_s`、`perception_is_fresh`、`visual_lane_result_age_s`（后两者沿用既有 `observation_age_s`、`packet_age_s` 不变）。实测（12 s 截断运行）：`perception_age_s ∈ [0, 0.04] s`，`observation_age_s` 在本段未构造观测（换道边未进入视野，见 §6.3）。

## 6. "不是掩盖"的证明

### 6.1 单元测试（新增/更新）

| 测试 | 覆盖点 |
|---|---|
| `tests/unit/test_perception_gating.py`（新，5 项） | 同一采样期内多次 step 只调用一次管线；复用保留 timestamp/observed_at 且 `is_fresh=False`；红绿灯不重复计票；年龄随时间线性增长；时间倒退触发 `reset()` 并重新推理 |
| `tests/unit/test_step_profiler.py`（新，5 项） | 关闭时不建任何文件、返回 `NULL_PROFILER`；缺少输出目录时自动禁用；开启时按窗口写 JSONL 并写 summary；NaN/负时长被忽略；null profiler 不持有时钟 |
| `tests/unit/test_basic_planner.py`（+6 项） | 超龄感知 → 停车 + `emergency_stop`；恢复新鲜后重新行驶；负年龄视为不一致；`max_perception_age_s=None` 保持旧行为；**复用帧不能累计 STOP 确认**；真正的新帧仍按原 0.35 s 确认 |
| `tests/unit/test_webots_adapter.py`（+3 项，改 1 项） | 相机 50 ms 时同一帧跨 4 步复用、第 5 步更新；GPS/Gyro/IMU 仍按 10 ms；非整数倍周期被拒 |
| `examples/webots_demo/tests/test_lane_change_scene_inventory.py`（+4 项） | 缓存复用、根层插入当步失效、注册 actor 消失当步失效、TTL 过期刷新 |
| `tests/unit/test_perception_pipeline.py`（改 1 项） | 管线内部复用检测时 `is_fresh=False`、`observed_at` 保留 |

### 6.2 检测质量回放（`ELEC5308_RECORD_DIR` 录制，121 个真实相机帧）

录制运行：`perf-recording-20261022-a`（6 s，20 Hz，121 个唯一帧，320×180）。回放工具：`docs/perf-evidence/replay_detection_quality.py`（同一份生产 `YOLOObjectDetector` + `UnifiedTrafficSignProcessor`）。

| YOLO `imgsz` | 原始检测总数 | 分类 | 推理 p95 ms | 交通条件 |
|---|---:|---|---:|---|
| 320 | 3 | vehicle 2 / pedestrian 1 | 9.12 | 0 |
| 640 | 21 | vehicle 21 | 9.58 | 0 |
| 1280（保留） | 8 | vehicle 8 | 13.11 | 0 |

结论与容差：

- 该段路况稀疏（远处小车 4–25 px），跨尺寸 IoU@0.5 匹配几乎全部失配（亚像素差异主导），因此**以计数和人工目视为准**：只有 640 命中的那一帧（`frame_000049.jpg`，0.5 s）目视确有一辆远处车辆，320 与 1280 均未检出。
- 320 省下的 4 ms/次推理在 20 Hz 门控下等于 **0.8 ms/步（2%）**，不足以抵消小目标召回下降，故**不改变现有 1280**；640 作为"更快且召回更好"的候选留给带标注的评测。
- 交通标志/红绿灯：三种尺寸下本段均为 0 条条件（视野内无路侧标志、无灯），标志管线的颜色候选检测实现**未改动**，因此不存在"改前/改后"质量差异。
- 口径说明：录制时生产管线在 320 下记录到 **0 条跟踪后检测**（predictions.jsonl 全为空），而回放的原始 YOLO 输出在 320 下有 3 条。两者不可直接相减：生产结果经过 DeepSORT（n_init=2，需要连续两帧确认）与距离估计，回放比较的是**原始检测**。回放里的 recorded_predictions_vs_baseline 字段保留该差异，仅作交叉核对，不作为质量结论。

### 6.3 行为等价（同一场景、同样 12 s）

| 指标 | 改前 | 改后 |
|---|---:|---:|
| trace 行数 | 1200 | 1200 |
| 最大车速 | 2.565 m/s | 2.565 m/s |
| 12 s 位移 | 13.14 m | 13.14 m |
| gate 结果分布 | `planner_did_not_take_over` 650 / `no_lane_change_edge_in_local_horizon` 350 / `navigation_not_active` 200 | **完全相同** |
| `perception_age_s` | 0.00 s | 0.04 s（= 相机周期上限，符合契约） |
| 换道观测链 | 每步调用，denial `change_edge_not_imminent` | 相同 |

轨迹、速度、每一次门控决策的分布逐项一致；唯一差异是感知年龄从 0 变成"≤1 个相机周期"。红灯/停止标志行为：该 12 s 片段不覆盖（0 条交通条件），留待 Issue #21 闭环运行验证。

### 6.4 感知分支全部仍在运行

- 启动日志 `production_perception_initialized`：`lane_model_loaded=true`、`object_model_loaded=true`、`traffic_sign_model_loaded=true`、`object_tracker_class=DeepSORTObjectTracker`、`camera_period_ms=50`、`perception_gated=true`、`max_perception_age_s=0.3`、`profiler_enabled=true`。
- 计时记录：`perception.lane / segmenter / yolo / tracker / signs(+candidates, inference) / sign_tracker / sign_distance / lights / stop_line / hazard / detection_distance` 全部有调用记录，`calls = 220`（1100 步的 20%），与 50 ms 契约一致。
- Supervisor：`scene_inventory_cached` 记录 `scanned_nodes=421, found_vehicles=58, errors=null, max_age_s=0.5`；`truth.actor_reads` 每步 58 台车。



## 7. 剩余瓶颈与下一步

改后每步 34.2–34.9 ms 的构成（见 §4.3）里，**60% 是 Supervisor 每步读取 58 台注册车辆的位姿/速度**：`truth.actor_reads = 20.96 ms/步`，即 58 × 5 次 Webots API ≈ 290 次调用、约 72 µs/次。这不是可以"缓存掉"的：换道间隙计算需要当步真值。

> 观察：同样 290 次调用在改前只占 14.0 ms（≈48 µs/次），改后升到 20.96 ms（≈72 µs/次）。步进变快后，单位**仿真时间**内的 Supervisor API 往返次数变成原来的 4.7 倍，与 Webots 主线程（物理/渲染）的争用随之上升；本报告只陈述这一实测差异，未进一步分解其内核原因。

下一步（按收益排序，均未在本轮实施）：

1. **减少每台车的 API 次数**：`getField("translation").getSFVec3f()` + `getField("rotation").getSFRotation()` 共 4 次调用，可换成 Supervisor 的 `getPosition()` + `getOrientation()`（2 次，且 `atan2(m10, m00)` 与现有 `_yaw_from_axis_angle` 数学等价）。预计 20.96 → 约 12–13 ms/步，整体再快约 1.35×（≈0.39x）。需要同步更新 `make_snapshot` 的测试替身。
2. **降低真值发布频率**：`MAX_TRUTH_AGE_S = 0.15 s` 允许 10 Hz（≤0.1 s）发布，而不是 100 Hz；但这会改变 Issue #21 的故障注入时序语义，**必须与 Issue #21 验收一起评审**，本轮不动。
3. **让单次清点更省**：当前 0.5 s 刷新一次、每次约 140 ms（摊薄 2.38 ms/步）。若把 `discover_scene_vehicle_ids` 的分类收敛为"只对可能是车辆的节点做 Proto 链 + model 读取"，单次刷新可降一个量级，摊薄到 <0.5 ms/步。
4. **物理/渲染**：剩余约 10 ms/步是 Webots 本体（物理 + 320×180 相机渲染 + 控制器同步），属世界语义，未改动；`--no-rendering` 诊断本轮**未跑**，因为它会改变相机输入（可能全黑），得到的对比不可比。

## 8. 测试与静态检查（本轮真实数字）

```
# 全量回归（tests + examples/webots_demo/tests）
PYTHONPATH=<repo>\src  python -m pytest tests examples/webots_demo/tests -q
    888 passed in 36.74s

# 改动的 20 个文件
python -m ruff check <changed files>
    All checks passed!

# 仓库级 ruff
python -m ruff check .
    46 errors，全部位于本轮未改动的既有文件：
      docs/issue22-evidence/*、examples/webots_demo/tools/generate_*、
      examples/webots_demo/tools/verify_issue22_scenario.py、
      examples/webots_demo/controllers/{lane_change_observation,issue22_startup}.py、
      examples/webots_demo/tests/test_lane_change_observation.py、
      .issue21-environment-extended-20261022/*（本地未跟踪）
    改动文件 0 条（上一节的 20 个文件全部通过）
```

> 环境提示：`PYTHONPATH` 必须用**绝对路径**。用相对 `src` 时，`tests/integration/test_lane_visualisation_headless.py` 会在子进程里切到临时目录后找不到包（888 中的 1 个失败），与本轮改动无关。

## 9. 视角不跟车：独立结论（与速度无关）

- `group2_city_demo.wbt` 的 `Viewpoint` 设 `follow "vehicle"`、`followType "Mounted Shot"`、`followSmoothness 0`。
- 自车 `DEF EGO_GROUP2_RED_CAR BmwX5` 没有覆盖 `name`；Webots 资产缓存中的 `BmwX5.proto` 声明 `field SFString name "vehicle"`，因此 `follow "vehicle"` **确实指向自车**。
- 结论：**"名字不匹配"这个假设被否定**。剩余假设是 `followType "Mounted Shot"` 与场景脚本在 t≈0 用 Supervisor `translation.setSFVec3f()` + `resetPhysics()` 瞬移自车之间的交互（瞬移后可能保留旧挂载偏移），以及批处理模式根本没有 3D 视图可看。
- 因此**未修改 world**（符合"只在原因明确时做最小修复"）。验证方式：交互式（非 batch）会话跑 10 s 观察 `Viewpoint`；若确认是 Mounted Shot 与瞬移冲突，最小改动是 `followType "Tracking Shot"` 或 `followSmoothness 0.2`，单独提交，与性能无关。

## 10. 变更文件清单（区分本任务与上一轮 Issue #21 改动）

### 10.1 本任务新增

| 文件 | 内容 |
|---|---|
| `src/group2_autonomy/perf.py` | 分段计时器（opt-in，窗口 JSONL + summary） |
| `src/group2_autonomy/perception/gating.py` | `FrameGatedPerception` + `mark_reused` |
| `tests/unit/test_perception_gating.py` | 门控/复用/时间倒退/不重复计票 |
| `tests/unit/test_step_profiler.py` | 计时开关/零 I/O/summary/异常输入 |
| `docs/perf-evidence/analyze_step_profile.py` | 窗口 JSONL → 时间分账 JSON |
| `docs/perf-evidence/replay_detection_quality.py` | 录制帧的检测质量回放 |
| `docs/perf-evidence/collect_provenance.py` | 运行 provenance 采集 |
| `docs/perf-evidence/fast-mode-0p06-root-cause-20261022/` | 本报告 + 改前/改后分账 + provenance + 回放结果 |
| `docs/perf-evidence/perf-*`（4 个目录） | 原始运行证据（trace、启动日志、profile JSONL、锁记录） |

### 10.2 本任务修改（这些文件上一轮已被 Issue #21 改过，本轮只做下列增量）

| 文件 | 本轮增量 |
|---|---|
| `examples/webots_demo/controllers/lane_change_truth/lane_change_truth.py` | `SceneInventoryCache`；`discover_scene_vehicle_ids(stats=...)`；`make_snapshot(inventory_cache=...)`；Supervisor 侧计时 |
| `examples/webots_demo/controllers/group2_demo/group2_demo.py` | 相机周期契约、`FrameGatedPerception` 接线、`max_perception_age_s=0.30`、真值接收每步排空、视觉年龄门控、trace 感知年龄字段、计时接线、overlay 仅在有显示时绘制 |
| `examples/webots_demo/controllers/group2_demo/demo_pipeline.py` | `run_autonomy_step(profiler=...)`（默认 `NULL_PROFILER`，行为不变） |
| `src/group2_autonomy/adapters/webots/adapter.py` | `camera_period_ms`、按采样边界缓存 `ImageFrame`、`has_new_frame()`、采样时间戳 |
| `src/group2_autonomy/perception/pipeline.py` | `profiler` 注入 + 子阶段计时；管线内部复用的检测标 `is_fresh=False` |
| `src/group2_autonomy/perception/unified_signs.py` | 候选/推理分段计时（逻辑不变） |
| `src/group2_autonomy/perception/runtime.py` | `build_a2_perception(profiler=...)` 透传 |
| `src/group2_autonomy/core/types.py` | `Detection.is_fresh`、`PerceptionResult.is_fresh`（默认 `True`） |
| `src/group2_autonomy/planning/basic_planner.py` | `max_perception_age_s`（缺省 `None` = 旧行为）+ 超龄 fail-closed + `last_perception_age_s` |
| `tests/unit/test_webots_adapter.py` | 相机周期契约（+3，改 1） |
| `tests/unit/test_perception_pipeline.py` | 复用检测的新鲜度断言 |
| `tests/unit/test_basic_planner.py` | 感知年龄 fail-closed / 不重复计票（+6） |
| `examples/webots_demo/tests/test_lane_change_scene_inventory.py` | 清点缓存语义（+4） |

### 10.3 未改动（上一轮 Issue #21 的既有改动，原样保留）

`lane_change_observation.py`、`navigation_advisor.py`、`navigation_guidance.py`、`navigation_planner_bridge.py`、`navigation_route_planner.py`、`perception_bridge.py`、`lane_change.py`、`basic_controller.py`、`run_issue22_scenario.py`、`issue21_runtime_adapter.py`、`webots_workstation_lock.py`、`generate_grid_roads.py`、`generate_webots_waypoints.py`、`waypoints/*.json`、`group2_city_demo.wbt`、`tests/unit/test_a2_unified_and_evaluation.py`、`tests/unit/test_lane_change_*.py`、`tests/unit/test_planning_control_lane_change.py`、`tests/unit/test_perception_bridge.py`、`examples/webots_demo/tests/test_navigation_*.py`、`test_lane_change_demo_integration.py`、`.gitignore`。

工作区未 `git add`、未提交；`.webots_workstation.lock` 运行后已释放（`provenance.json` 中 `workstation_lock_present = false`），三份 `runtime.ini` 均已恢复为 `elec5308` 解释器。

## 11. 证据索引与复现

| 证据 | 路径 |
|---|---|
| 本报告 | `docs/perf-evidence/fast-mode-0p06-root-cause-20261022/report.md` |
| 改前时间分账 | `.../time_budget_before.json`（原始：`perf-before-normal-F-left-20261022-a/`） |
| 改后时间分账 | `.../time_budget_after.json`（原始：`perf-after-normal-F-left-20261022-c/`） |
| imgsz=320 变体分账 | `.../time_budget_after_imgsz320.json`（`perf-after-normal-F-left-20261022-b/`） |
| 运行 provenance | `.../provenance.json`（run id、命令行、源码/world/policy/graph SHA-256、解释器与 torch/CUDA、锁事件、runtime.ini 状态） |
| 检测质量回放 | `.../detection_replay.json`（原始帧：`perf-recording-20261022-a/frames/`） |
| 原始 profile | `perf-*/webots/profile_group2_demo_steps.jsonl`、`profile_lane_change_truth_steps.jsonl` + `*.summary.json` |

复现：

```bash
# 1) 运行（改后契约）
PYTHONPATH=<repo>/src GROUP2_PROFILE_STEPS=1 \
  <elec5308>/python.exe examples/webots_demo/tools/issue21_runtime_adapter.py \
  --case normal_F_left --simulation-time-s 12 --wall-time-s 900 --output docs/perf-evidence/<new-run>

# 2) 分账
python docs/perf-evidence/analyze_step_profile.py --run-dir docs/perf-evidence/<new-run> \
  --warmup-s 1.0 --out docs/perf-evidence/<new-run>/time_budget_after.json

# 3) provenance（可同时传多个 run 目录）
python docs/perf-evidence/collect_provenance.py --out docs/perf-evidence/<new-run>/provenance.json \
  docs/perf-evidence/<new-run>
```

## 12. 限制与未做项（明确边界）

1. 12 s 截断运行**不覆盖**换道完成、红灯/停止标志行为；这些留给 Issue #21 单例 `normal_F_left` 的真实闭环运行。运行器结尾报 `RUNNER_FAILED / INSUFFICIENT_EVIDENCE` 是截断导致断言未满足，不是仿真失败（`process.exit_code`、trace 与 profile 均正常）。
2. 改前基线用"同一代码树 + 旧传感器契约环境变量"复现，而不是回退代码；两轮之间只差本轮修复。
3. `p95` 列是"窗口 p95 的最大值"（上界），精确整轮分布见 `*.summary.json`；稳态统计排除模型加载窗口（改前 sim < 2.0 s，改后 sim < 1.0 s）。
4. `--no-rendering` 诊断未跑（理由见 §7.4）。
5. 检测质量回放无标注真值，只能给计数 + 目视，不能给召回率；这正是选择"保留 1280"而不是"换成 640"的原因。
6. 本机 `_display_available()` 为真，因此 headless overlay 修复在本轮运行中没有实际生效（仍是 1.19 ms/步）；它只在真正无显示的环境生效。
7. 所有运行都在同一台工作站、开启工作站锁、同一 world/policy/graph 哈希下完成；根层之外的嵌套场景编辑最多延迟 0.5 s 才被清点缓存发现（已知边界）。
