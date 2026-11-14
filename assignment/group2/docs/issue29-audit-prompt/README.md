# Issue #29 审阅记录与执行者提示词

本目录存放 Issue #29（normal_F_left 换道末端误判障碍停车）各轮交给执行者的提示词，以及每轮结束后的审阅结论。
证据目录：`docs/issue29-evidence/`。PR：#30（分支 `fix/issue29-lane-change-obstacle-stop`）。

| 文件 | 轮次 | 起点 head |
|---|---|---|
| [EXECUTOR_PROMPT_ISSUE29.md](EXECUTOR_PROMPT_ISSUE29.md) | 第一轮：根因拆解 + 标定修复 | `2d4dfc5`（upstream/main） |
| [EXECUTOR_PROMPT_ISSUE29_ROUND2.md](EXECUTOR_PROMPT_ISSUE29_ROUND2.md) | 第二轮：统一坐标系、收尾瞬态、trace 契约、近场语义 | `b4068d6` |
| [EXECUTOR_PROMPT_ISSUE29_ROUND3.md](EXECUTOR_PROMPT_ISSUE29_ROUND3.md) | 第三轮：激光雷达近场通道 + 保险杠间隙语义 | `5108709` |
| [EXECUTOR_PROMPT_ISSUE29_ROUND4.md](EXECUTOR_PROMPT_ISSUE29_ROUND4.md) | 第四轮（收口）：接近前车闭环、融合/时效加固、#21 标签修复 | `5eaf69e` |
| [EXECUTOR_PROMPT_ISSUE29_ROUND5.md](EXECUTOR_PROMPT_ISSUE29_ROUND5.md) | 第五轮：文档更正、squash 合并、main 复验、关闭 #29 | `83a7551` |

## 各轮审阅结论

### 第一轮（证据 `issue29-rootcause-20261022-a1`）
- 根因成立：adapter 发布的 `camera_height_m=1.40` 是相机相对车辆原点的高度，离地实际 1.7178 m；相机到后轴前向偏移 1.72 m 未建模。仅修高度即可消除误停。
- 审阅发现的问题：
  - 修正后近场盲区 5.59 m，`distance_m` 饱和在约 7.3 m，大于 `stop_distance_m=5.0`，Webots 中真实前车既不停车也不减速（安全回退）；
  - 负对照用了估计器产生不了的距离；
  - runner 总判定实为 `RUNNER_FAILED`（`unauthorized_body_crossing` 1 条、verifier `complete=false`），汇报却写全部 PASS；
  - 坐标系只改了距离估计器一处；
  - PR 和提交中带 `Fixes #29`。

### 第二轮（证据 `issue29-round2-20261022-b1`）
- 已达成：所有地面投影统一到车体系；收尾瞬态不再急刹；trace 补 `completed_lane_change_identity` 和 `route_epoch`；`normal_F_left` 判 FINAL_PASS（analyzer PASS/PASS/0）。
- 近场 fail-closed 判定为 BLOCKED：只用相机时，GRID_PARKED_006 有 471/471 个周期会误停。
- 审阅发现的问题：
  - 负对照中前车可见时测距偏远 1.7–2.4 m，近距离时 YOLO 丢失目标；
  - 后轴语义下 `stop_distance_m=5.0` 只相当于 1.32 m 保险杠间隙；
  - 执行阶段放宽符号检查的范围（1.5 m）过宽；
  - 分支上提交了约 70 MB 的 trace，另有 9 个 UTF-16 证据文件。

### 第三轮（证据 `issue29-round3-20261023-c1`）
- 已达成：
  - 雷达外参中位误差 0.043 m；
  - 410 个对 GRID_PARKED_006 的相机检测被雷达判为走廊外，`normal_F_left` 全程 0 次 0 m/s，FINAL_PASS；
  - 停车判定改为按保险杠间隙；
  - 执行阶段放宽符号检查的范围收紧到 0.35 m；
  - P3 真值表 22/22；
  - 仓库卫生完成；CI 绿。
- 审阅发现的问题（第四轮处理）：
  - N1 中 ego 全程静止，只证明了"不起步"，没有"从远处接近能停住"的闭环证据；
  - 减速区间按 `cruise_speed_mps=25` 缩放，导航限速 8 m/s 下几乎不起作用，接近停车余量估计不足；
  - 融合丢弃条件用较窄宽度归一、缺"有走廊内簇即按威胁处理"的兜底；雷达扫描没有时效检查；
  - 完成握手行被 trace 标成 `denied`，导致 #21 的 `wait_before_boundary` FAIL（trace 标签缺陷，不是断言问题）；
  - 第三轮提示词中 P2 的 [4.0, 6.0] m 窗口在该场景几何下不可达，已作废。

### 第四轮（证据 `issue29-round4-20261023-d1`）
- 已达成：
  - #21 完成握手行改标为 `completed`，`wait_before_boundary` 恢复 PASS（0.885 m）；
  - 融合丢弃条件改按 bbox 宽度归一，有走廊内簇时一律按威胁处理；过期扫描不参与融合；
  - 按预先约定的规则触发并启用运动学包络（2.5 m/s²）；
  - 接近前车场景 5 m/s 和 8 m/s 都停在 4.76 m 保险杠间隙；
  - `normal_F_left` 判 FINAL_PASS，0 个 0 m/s 周期；CI 绿。
- 审阅发现的问题（第五轮处理）：
  - §6.1 把 45 个限速周期归因于"少丢弃的检测"，实际是超出路径终点、按 fail-closed 判为重叠的远处相机检测，再叠加包络；
  - 高速接近能停住只有离线证据；
  - harness 在 truth 包流结束后多写约 100 行 trace，导致 #22 verifier 判失败（记入 #31）；
  - 3 个 UTF-8 BOM 文件；
  - PR 的 `closingIssuesReferences` 为 [29]，直接合并会自动关闭 #29；
  - POST_MERGE_CHECKLIST 用错远端，且 worktree 方案受 editable 安装影响，会测错代码；
  - 本目录第二到四轮提示词归档时误带了多余的反斜杠，已在第五轮修正。

## 状态（第五轮开始前）
- 第四轮成果已全部推送（`83a7551`），CI 绿；本目录的第五轮改动作为本地提交保存在其上，随第五轮的推送一起上传。
- 剩余：文档更正 → squash 合并（显式提交信息，不删分支）→ 在 main 上复验 `normal_F_left` → 关闭 #29。
