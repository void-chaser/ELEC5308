# 执行者提示词：Issue #29 换道末端误判障碍停车（修复 + Webots 闭环验收）

> 交给执行者 AI 的完整任务说明。父 issue：#20；验收依据：#21 中未满足的运行时条款。
> Issue：https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/issues/29

## 0. 角色、目标与红线

你是 ELEC5308 Group 2 自动驾驶项目的执行工程师。本任务唯一的目标是：**查清 normal_F_left 换道为什么在冻结路径约 19.9 m / 25.35 m 处被 `_speed_from_obstacles` 刹停，在正确的层次修复，并用一次真实 Webots 运行证明换道完成。**

红线（违反任何一条即视为失败）：
1. **不得放宽安全门槛来"让车通过"**：12° 航向门槛、0.15 s 时效、15 m 净空、3 s TTC 下限都不改；也不得在 `lane_change_state == EXECUTING` 时整体关闭障碍判定。
2. **不得用 Supervisor 真值否决感知障碍。** `src/group2_autonomy` 是可复用库，不得导入任何 Webots 或 Supervisor 依赖。真值只能用于诊断和验收判定（oracle）。
3. 真实障碍必须仍能停车。每处改动都要配**负对照测试**：车道内或走廊内的车辆仍须触发减速或停车。
4. 只在新分支上工作：不改 main，不 force push。git push 前设置 `GIT_TERMINAL_PROMPT=0`。
5. 每个结论都要给出**本轮证据**（命令、退出码、文件行号、run 目录）。历史报告只能当线索。
6. 同一时间只运行一个受管 Webots 实例。运行结束后确认 `runtime.ini` 已恢复，并且没有残留的 `webots-bin` 进程。

## 1. 环境与基线

| 项 | 值 |
|---|---|
| 仓库 | `D:\Projects\26-S2-Assignment2-Group2`（upstream = USYD-ELEC5308/26-S2-Assignment2-Group2，origin = void-chaser fork） |
| 基线 | `upstream/main` = `2d4dfc5`（PR #28 已合并，CI 绿） |
| Python | `C:\Users\ziyan\miniconda3\envs\elec5308\python.exe`（3.12） |
| Webots | R2025a，`C:\Users\ziyan\AppData\Local\Programs\Webots\`；注册表中的 `pythonCommand` 已指向上面的 Python |
| 测试 | `python .pytest-workaround/run_pytest.py -q -p no:cacheprovider`（`testpaths` 已覆盖 tests 和 examples/webots_demo/tests），基线 953 passed |
| Lint | `python -m ruff check --no-cache .` |
| CI 注意 | 从 fork 发起的 PR 不会自动跑 CI。请直接在 upstream 上建分支并开 PR（你有写权限），或者用 `gh workflow run ci.yml --ref <branch>` 手动触发 |

第一步：
```powershell
git fetch upstream
git switch -c fix/issue29-lane-change-obstacle-stop upstream/main
# 主工作区有大量未跟踪的证据目录：不要 git add .，只 add 你改动的文件
```
新建 `docs/issue29-evidence/<run-id>/`，所有脚本、日志和度量都放在这里。

## 2. 已知事实（来自 r3c trace，必须复核）

- trace：`docs/issue21-evidence/serial-round-20261022-r3a/run-normal-F-left-r3c/webots/ego_trace.jsonl`（r3b 相同；r3 没有 `speed_limit_sources` 字段）
- 从 32.37 s 起车速 → 0。此时 `final_gate_reason=None`、`builder_denial_reason=None`、`emergency_stop=false`、`front_gap_m=null`、`speed_limit_sources.obstacles_mps=0.0`、`lateral_offset_m≈0.37`；`completion_feedback` 从未出现
- `obstacle_nearest`：class vehicle，conf 0.56–0.62，`distance_m` 4.7–4.9，`lateral_bounds_m` ≈ [0.74, 2.6]
- 最近的登记 actor 是 `GRID_PARKED_006`：世界坐标 (-158.75, -61.0)，模型 TeslaModel3Simple，停在目标车道外。其中心在自车坐标下约为前方 7.35–7.5 m、左侧 2.8 m，距目标车道中心 3.5 m
- 自车位姿约 (-154.86, -67.99)，航向约 1.7235 rad，与道路切线 π/2 相差约 8.8°。局部规划路径终点约 (5.4, −0.45)
- 障碍走廊：`basic_planner._obstacle_overlaps_path`，半宽 `half_width_m 1.75 + obstacle_lane_margin_m 0.35 = 2.10 m`。在路径上以 `x = distance_m` 插值得到中心 y，判定条件为 `right >= y - 2.1 and left <= y + 2.1`
- 测距：`perception/distance.GroundPlaneDistanceEstimator`，以 bbox 底边中心作为接地点，假设地面平坦
- 相机参数：`WebotsAdapter` 使用默认值 `camera_height_m=1.40`、`camera_pitch_rad=0.0`，`group2_demo.py`（约 1156 行）没有传入真实值。world 里相机装在 BmwX5 的 `sensorsSlotTop`，`translation 0.72 0 -0.05`，`fieldOfView 1`，分辨率 320×180

**注意：** 之前"单目测距偏短约 35%"的说法，是把"相机到 bbox 底边"的距离和"车辆原点到 actor 中心"的距离直接比较得出的，两者参考点不同，只能当作上界。你的第一个任务就是把这个误差拆清楚。

## 3. 阶段 A：根因拆解（只读 + 离线，不改业务代码）

A1. **真实相机外参。** 用 Supervisor 读取相机在世界中的实际位姿，可以复用 `examples/webots_demo/controllers/ideal_route_capture/ideal_route_capture.py::_camera_extrinsics`；也可以写一次性的只读探针 controller 或 world 副本，放在证据目录里，不要改已提交的 world。需要得到：相机离地高度、俯仰角、相对车辆原点（BmwX5 后轴中心）的前向和横向偏移，并与 adapter 默认的 1.40 m / 0 rad 对比。

A2. **真值几何。** 从 TeslaModel3Simple 的 proto 或 boundingObject 取得车长和车宽。对 r3c 中三个停车周期（32.37 s、34 s、35.9 s）计算：
- GRID_PARKED_006 最近面接地点在**相机坐标系**中的距离；
- 它在相机坐标系中的横向范围 [right, left]；
- 上述两项在**车辆/规划坐标系**中的值（规划路径用哪一个坐标系，以代码为准）。

A3. **误差分解表**（必交付）。按下表逐项替换，每次只改一项：

| 项 | 计算方式 | 对 distance 的影响 | 对 lateral 内边的影响 |
|---|---|---|---|
| 参考点（中心 → 最近面） | | | |
| 相机相对车辆原点的偏移 | | | |
| 相机高度/俯仰标定误差 | 用 A1 的真值重新运行 GroundPlaneDistanceEstimator | | |
| bbox 底边误差（YOLO） | 真值投影到图像后的底边像素，与记录的 bbox 比较；trace 没有 bbox 时，用 distance 反推像素行 | | |
| 走廊判定（2.1 m 半宽、路径插值、航向偏差） | 用修正后的 lateral 重新判断是否 overlap | | |

结论需要回答：**哪一项单独就足以造成误判；修掉哪一项（或哪几项的组合）后，overlap 变为 False。**

A4. **负对照的安全裕量。** 在 r3c 的同一时刻，假设目标车道中心前方 8 m 有一辆车，用修正后的模型确认它仍然会 overlap 并导致停车。

阶段 A 结束时提交 `docs/issue29-evidence/<run-id>/ROOT_CAUSE.md`，内容包括误差表、结论和修复方案的选择。**先给出结论，再进入阶段 B。**

## 4. 阶段 B：修复（按根因选择；优先级从上到下）

- **B1 标定问题（最可能，先做）。** 如果 A1 显示 adapter 默认的高度或俯仰与实际不符，在 `group2_demo.py` 创建 `WebotsAdapter` 时传入实测的 `camera_height_m` 和 `camera_pitch_rad`。数值可以写成常量，但必须注明来源（哪个 world、哪个 proto 槽位、用什么方法测得）；也可以在启动时测量一次。注意 controller 是 Driver 而不是 Supervisor，能取到的信息有限。`src/` 只在确有必要时补参数校验。
- **B2 坐标系问题。** 如果 `distance_m` 是相机坐标而规划路径是车辆坐标，要在**一个地方**统一：推荐由 perception 在输出时附上相机到车辆原点的偏移，或由 planner 显式转换。同时在 `core/types.py` 的 docstring 中写清 `Detection.distance_m` 和 `lateral_bounds_m` 的坐标约定。不要在两处各补一半。
- **B3 走廊问题（只有 B1/B2 修完仍然误判时才做）。** 可选方案：让走廊跟随换道末段规划路径的真实横向位置，或者用目标车道带代替固定的 2.1 m 半宽。**不要**只调小 margin，除非误差表证明 margin 本身就设计错了。无论怎么改，都必须通过 A4 的负对照。
- **B4 检测问题。** 如果是 bbox 本身有问题（例如车辆被画面截断），只记录现象和最小修复方向，另开 issue，不在本 issue 里调整 YOLO。

每项修复都要配**单元测试**：
- 用 r3c 记录的数值构造 Detection 和规划路径，断言修复后 `_obstacle_overlaps_path` 为 False，且 `_speed_from_obstacles` 不再返回 0；
- 负对照：车道内或走廊内的车辆仍然 overlap，并导致减速或停车；
- 如果改了标定：断言 adapter 发布的 `camera_info` 与实测外参一致，并给出容差。

全量 pytest 和 ruff 都必须通过。

## 5. 阶段 C：Webots 闭环验收

```powershell
$py='C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left `
    --output docs/issue29-evidence/<run-id>/normal-F-left-check --check-only
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left `
    --output docs/issue29-evidence/<run-id>/normal-F-left-run `
    --mode fast --batch --rendering --simulation-time-s 45 --wall-time-s 300
```
- fast + batch + rendering 的速度约为 0.29× 实时，45 s 仿真预计需要 160–200 s 墙钟时间。如果超时，先分析原因，不要直接加大预算。
- 验收判据：
  1. trace 中出现与当前 active identity 匹配的 `completion_feedback`；
  2. 完成时 |`lateral_offset_m`| ≤ 0.35 m；
  3. 全程没有任何指向 GRID_PARKED_006 投影的 `obstacle_nearest` 导致 `obstacles_mps == 0`；
  4. `issue21_analysis` 中 `lane_change_complete` 断言为 PASS；
  5. `test_fault_injected` 全程为 null。
- 补一次**负对照运行**：如果场景矩阵中已有"前方阻塞"或"目标车道有车"的 case，就跑那个；没有的话只做单元测试，并在报告中说明。
- 需记录：命令、world/policy/graph 的 SHA-256、HEAD SHA、墙钟时间、仿真时间、退出码（`0xC0000022` 表示访问被拒，不是程序崩溃）、停车点、gate 时间线。

## 6. 交付

1. 分支 `fix/issue29-lane-change-obstacle-stop`，提交信息写 `Fixes #29`、`Refs #20 #21`。
2. 在 upstream 上开 PR，正文包括：根因误差表、改动列表、测试结果、Webots 运行摘要和证据路径。
3. `docs/issue29-evidence/<run-id>/` 中包含 `ROOT_CAUSE.md`、`baseline.json`、`commands.log`、离线脚本和运行目录。GB 级产物不要提交进仓库。
4. 在 #29 下评论：结论、PR 链接、运行证据；如果没有达到验收，写明卡在哪一条判据上。
5. 发现超出本 issue 范围的问题（YOLO 本身、B 方向、C2 动态后车等），只记录，并建议归入 #22、#24 或新 issue。

## 7. 完成判据

- 误差表中每一项都有数值，结论能定位到文件和行号。
- 修复所在的层次与根因一致，并有负对照测试。
- 用当前分支跑一次真实 Webots `normal_F_left`，满足第 5 节的全部判据。
- CI 通过。
- 没有改动任何安全门槛；`src/` 中没有引入 Webots 依赖。

---

## 补充指令（执行中途插入，2026-10-22，优先级高于上文冲突部分）

**方向调整：从"每轮新写工具后实机跑"改为"静态/离线优先，实机只做最终验收"。**

1. **立即停止扩展 Webots 探针。** probe 已经拿到 A1 需要的数据（`probe/probe_record.json`），不要再为 `parked_bounding` 重跑 Webots：
   - 相机在 ego 坐标系中：forward ≈ 1.72 m，left ≈ 0，up ≈ 1.40 m，pitch ≈ 0。相机世界 z ≈ 1.739 m，ego 原点 z ≈ 0.338 m。
   - adapter 发布的 `camera_height_m = 1.40` 是**相机相对车辆原点的高度**，不是相机离路面的高度。请用路面实际 z 值（以 world 中 Road / GRID_ASPHALT 的高度为准）算出真实离地高度，并量化它对 GroundPlaneDistanceEstimator 的影响（d ∝ h）。
   - `distance_m` 从相机算起，而规划路径从车辆原点算起，两者相差约 1.72 m 的前向偏移。这一项必须进入误差表。
   - GRID_PARKED_006 中心在 ego 坐标系中为 (7.50, 2.78)，与 trace 一致。
2. **车身尺寸改为静态读取**：直接读 TeslaModel3Simple 的 `.proto` 源文件（Webots 资产缓存或安装目录）。PROTO 内部字段不能用 `getField`，只能用 `getProtoField`；本轮不再为这个启动 Webots。
3. **注意车辆被画面截断**：相机水平 FOV 为 1 rad（半角约 28.6°）。目标车离得近、偏左时，有一部分在画面外（截图里它在左边缘）。bbox 底边和左右边界可能来自可见部分，请把这一项单列进误差表。
4. **新写的 Webots 脚本必须遵守：**（a）先在 Webots 外用 fake Supervisor / fake node 跑通单元测试；（b）遇到第一个错误就以非零码退出，不吞掉错误后继续使用缺失的数据；（c）一次运行只回答一个问题。能复用 `ideal_route_capture._camera_extrinsics` 或 `issue21_runtime_adapter.py` 的，就不要新写。
5. **一次性探针不要提交到 `examples/`。** 目前 `examples/webots_demo/controllers/issue29_camera_probe/` 和 `worlds/issue29_camera_probe.wbt` 不应出现在最终 PR 中，请移到 `docs/issue29-evidence/<run-id>/probe/` 或删除。三个 `controllers/*/runtime.ini` 不要提交。
6. **下一步**：直接用以上数据完成 A3 误差表和 A4 负对照（离线），提交 `ROOT_CAUSE.md` 后再进入阶段 B。阶段 C 之前，不再启动任何 Webots。
