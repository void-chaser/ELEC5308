## 第三轮结果（run issue29-round3-20261023-c1，PR #30 head 847885b）

结论：**"换道结束时被路边停车误停"已消除，"真实前车会被停住"已在 Webots 闭环里成立。**
但本轮有两个验收子项没有通过（见文末），所以这份评论建议：先按 PR #30 的 squash
说明合并，在 main 上补跑 normal_F_left，再关闭本 issue。**不是我关，留给维护者。**

### 验收条款逐条对照

| 条款 | 结果 | 证据 |
|---|---|---|
| 误差预算说明是哪些项造成误判，并给出实测数字 | **PASS** | 第一轮 ROOT_CAUSE 第 3 节 R1-R6（参考点、相机偏移、相机高度、bbox 底边、截断、走廊规则）；本轮复核 F1：120 个周期相机测距偏远 +1.73~+2.98 m，中位 +1.94 m |
| 单测锁定修正后的行为（含"走廊内/目标车道有车仍会停"的负对照） | **PASS** | test_issue29_camera_frame.py（r3c 数字）、test_issue29_range_obstacles.py（P2/P3：走廊内前车停、相邻车道不停）、test_issue29_completion_endgame.py；全套 1043 passed |
| 新的一次 Webots normal_F_left：发出 completion_feedback、结束横向误差 <= 0.35 m、没有归因到 GRID_PARKED_006 的障碍停车、trace 有 obstacle_nearest | **PASS** | phase4-normal-F-left-run：FINAL_PASS / exit 0，analyzer PASS/PASS/0，verifier complete=true，identity_completion_feedback_rows=2，稳定段 11.33 s、最大横向误差 0.0496 m，**0 个 obstacles_mps==0 周期**，obstacle_nearest 与 range_fusion 字段齐全 |
| 不因为换道进行中而放松任何安全阈值；Supervisor 真值不能否决感知障碍 | **PASS** | stop 5.0 / slow 10.0 / margin 0.35 / hysteresis 1.0 / missed 1 与 main 逐项相同；融合只消费真实激光雷达，Supervisor 真值只用于离线 oracle 与验收 |
| CI 绿 | 本地 1043 passed + ruff clean；远端 CI 见 PR #30 的 checks | — |

### 关键数字

* 误停已消除：normal_F_left 全程 obstacles_mps = 25.0，0 个 0 速度周期，0 个 HOLD，
  换道在 33.67 s 完成；410 个相机检测被雷达判为走廊外并移除（dropped_detections = 410）。
* 真实前车会停：N1（同一 8 m 静止前车）第一次 obstacles_mps==0 在 t = 2.010 s，
  保险杠间隙 **3.624 m**，之后不再释放，全程最小间隙 **3.6217 m > 0**，不接触。
* 雷达外参用 Supervisor 真值核验：最近点误差中位 **0.0428 m**（S1）/ **0.0434 m**（S2），
  要求 <= 0.10 m。
* 真值几何表 P3：22/22 与期望一致（8 stop / 3 slow / 11 no effect）。

### 本轮没通过的两个子项（如实上报）

1. **第三轮自定的 P2 窗口 [4.0, 6.0] m 不满足**：实测第一次停车间隙 3.524 m。
   场景把前车放在后轴前 8.000 m，减去 Prius 车尾 0.70 m 与 ego 前悬 3.6775 m，
   t = 0 就只有 3.6225 m，已经在 5.0 m 停车带内——窗口在该场景几何下不可达。
   没有为此改任何阈值或语义。
2. **#21 的 wait_before_boundary 为 FAIL**（见 #21 的评论）：停车点本身与旧证据一致
   （0.88499 m vs 0.88503 m），失败来自 t = 33.67 s 的完成握手行被算作 denied。
   该行在第二轮 normal_F_left trace 里同样存在，不是本轮引入。

### 后续

* 已知限制（单层雷达高度、相机近场、路径退化、停车标志语义、#22 场景窗口、
  #21 断言与 trace 分类）已记录在 #31，只记录不修。
* 合并说明（含写死的 squash 提交信息、以及必须删掉 e382fe4 里的 Fixes #29）在 PR #30 正文末尾。
