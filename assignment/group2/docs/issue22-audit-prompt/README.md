# Issue #22 审阅记录与执行者提示词

Issue #22（目标车道前后净空在 Webots 城市场景中的验证）各轮交给执行者的提示词和审阅结论。
证据目录：`docs/issue22-evidence/`（`issue22-r1-*` 起为当前 head 的证据；之前的 round2–5、`runs/` 基于旧 head `565e16c`，只当线索）。

| 文件 | 轮次 | 起点 head |
|---|---|---|
| [EXECUTOR_PROMPT_ISSUE22.md](EXECUTOR_PROMPT_ISSUE22.md) | 第一轮：复核 + 修复 + Tier A 验收 | `e3225bc`（upstream/main） |
| [EXECUTOR_PROMPT_ISSUE22_R1_NODE1.md](EXECUTOR_PROMPT_ISSUE22_R1_NODE1.md) | 第一轮节点 1 审阅 + 阶段 B/C 放行 | `c0277ca` |
| [EXECUTOR_PROMPT_ISSUE22_R1_NODE2.md](EXECUTOR_PROMPT_ISSUE22_R1_NODE2.md) | 第一轮节点 2 审阅 + Tier A 放行 | `dd30bb6` |
| [EXECUTOR_PROMPT_ISSUE22_R2.md](EXECUTOR_PROMPT_ISSUE22_R2.md) | 第二轮：T1–T3 修复 + Tier A 补跑 + Tier B 条件放行 | `ac8ab1a` |
| [EXECUTOR_PROMPT_ISSUE22_R3_CLOSEOUT.md](EXECUTOR_PROMPT_ISSUE22_R3_CLOSEOUT.md) | 收口（第三版）：复验 → ready → 等待 AI journal → 合并 → main 复验 → 关闭 | `52b816c` |

## 第一轮之前的规划结论（2026-10-23）

- #22 的描述早于 #27/#30。truth 发布与接收、注册表、故障注入、gate、runner/verifier、36-case 矩阵都已合并到 main。
- 真实证据只有 `front_gap_below_15_F_left`（PASS）和 `normal_F_left`（#21 adapter，PASS）。B 方向、后方 gap、动态后车、全部故障恢复 case 都没有在当前代码上跑过。
- 疑似缺陷：动态后车 TTC 窗不可达（15 m/s 下 gap 21→15 m 只需 0.40 s，而判据要求 0.75 s）；adjacent case 几何不可达；120 s/180 s 预算不足；truth 包流结束后的 trace 尾部行导致 verifier 失败；故障恢复判据可能与"失证即停"的设计矛盾。

## 第一轮 · 节点 1 审阅（证据 `issue22-r1-20261023-a`，HEAD `c0277ca`）

- 已达成：#22 条款矩阵；F/B 归属与 gap 符号离线一致（38.000 m 对 38.000 m）；D1 可达性推导与选参（v = 12，窗 [30, 31]）；D3/D4 成立；D5、D6 不成立；基线 1069 passed；24 个历史 run 0 行不安全授权。
- 审阅发现：
  - **R1 新缺陷**：truth 包里动态 actor 的速度是 setVelocity 的指令值（15.000），实测只有约 14.70 m/s，导致 `_actor_motion_oracle`（1e-4 相关性）在当前代码上必然失败，A4 漏掉了这一项；
  - R2：初始间距 45 m 越出车道 polyline（F 方向越出 0.46 m），改为 42 m；
  - R3：#31 (C) 的实际根因是墙钟超时（D4），与 trace 尾部行无关，verifier 不改；
  - R4：fault 类预算改为 {30 s, 240 s}；
  - R5：D3 的保险杠间隙误用了"半长"，节点原点实际在后轴，需按真实尺寸重算；
  - R6：W5/A3 降级为"机制已满足，城市场景证据待 Tier A"；
  - R7：`baseline_pytest.log` 是 UTF-16 编码。

## 第一轮 · 节点 2 审阅（证据 `issue22-r1-20261023-b`，HEAD `dd30bb6`，draft PR #32）

- 通过：R1 改为"测量 → 发布 → 下指令"，fake 场景中相关样本从 0/4 变为 4/4；矩阵 37 case，按类别设置 limits，重新生成后无 diff；dynamic F/B 几何在车道范围内；adjacent 保险杠间隙 15.6225 m；1076 passed，CI 绿；安全门槛、verifier、observation、gate、`src/` 都没有改。
- 审阅发现：
  - N1：执行者把 #31 (C) 的 run（第四轮 d1：1616 / 4432）和第三轮 c1（1284 / 4101）混为一谈，并在 GitHub 评论里错误地"更正"了节点 1 的数字；结论（墙钟超时）不受影响；
  - N2：R1 的单测没有保护 `lane_change_truth.py::main` 中的调用顺序，需要补 ast 静态顺序测试。
- 下一步：N1 + N2 一个提交，然后 Tier A（第一个跑 `dynamic_rear_ttc_F_left`）；Tier B 不在本轮。

## 第一轮 · 节点 3 审阅（证据 `issue22-r1-20261023-c`，HEAD `ac8ab1a`）

- Tier A：5 PASS（`front_and_rear_far_F_left/B_right`、`front_gap_below_15_B_right`、`rear_gap_below_15_F_right`、`publisher_pause_during_execution_B_left`）/ 2 BLOCKED（两个动态 case）/ 2 FAIL（#7、#9）；9 个 run 0 行不安全授权。
- R1 在真实 Webots 中已证实（177/177 个样本，包内速度与实测速度相差 0.0）；D2 在当前 head 上不复现。
- 审阅结论：
  - T1：动态触发的 0.5 s 历史窗判据，在 0.06 s 的 motion 间隔下几乎不可满足；
  - T2：`remove_registered_actor` 恢复后，`GRID_PARKED_001` 没有以原 DEF 回到场景（不在 scene_actor_ids，也不在 unregistered），但 runtime 没有检查就写了 `fault_recovered`；
  - T3：#7 的故障窗早于观测建立，case 设计本身无法验证"执行前缺包会拒绝"，改成边界前 3 m 的几何，并让暂停跨过请求时刻。
- 下一步：第二轮修 T1–T3，补跑 4 个 case；全部 PASS 后在同一轮内跑 Tier B。

## 第二轮 · 节点 4 审阅（证据 `issue22-r2-20261023-a`，HEAD `52b816c`）

- 达成：T1（触发窗判据）、T2（PROTO 需声明 IMPORTABLE EXTERNPROTO；恢复后校验，失败则 fail-fast）、T3（缺包窗口跨过请求时刻）；第二轮 10 个 run 全部 PASS，0 行不安全授权；1090 passed，CI 绿；`src/`、verifier、gate、安全门槛均未改。
- 结论：#22 的 5 条 Work 与 3 条 Acceptance 在内容上都已满足。
- 合并前缺口：C1，第一轮 5 个 PASS 是在旧 world/旧 runtime 上跑的，需要在最终 head 上复跑；C2，world hash 变化后 `normal_F_left`（#21/#29）没有复验；C3，PR 标题和正文过期。
- 合并在维护者添加 AI journal 之后进行；合并后在 main 上复验，再手动关闭 #22。

## 收口提示词第二版（2026-10-23）

维护者决定：过程文档（证据、日志、提示词、审阅记录）不进 main，包括此前 #21/#29/性能证据带进 main 的部分。清理与 #22 在同一个 PR 中完成：用新提交移出版本库，不改写历史，用标签 `archive/issue22-process` 存档；测试全部保留，其依赖的 evaluator、oracle、probe fixture、性能分析脚本迁到正式位置；今后的过程材料放在被忽略的 `local-evidence/` 中。

## 收口提示词第三版（2026-10-23）

维护者撤销了过程文件清理方案：清理会让仓库体积缩小的目的落空（历史不改写），而且证据目录里有运行时与测试依赖，风险大于收益。所以证据、提示词、审阅记录都照常保留在版本库中。收口流程回到第一版：最终 head 复验 → PR 转 ready → 等待维护者提交 AI journal → squash 合并（不删分支）→ 在 main 上复验 `normal_F_left` 与 `dynamic_rear_ttc_F_left` → 关闭 #22。第二版（`6d4920f`）作为历史保留在提交记录中。
