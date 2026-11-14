# 执行者提示词：Issue #22 收口轮 · 最终 head 复验 → PR ready → 等待 AI journal → 合并 → main 复验 → 关闭

> 本版取代同名文件的前两版（`ea6f875`、`6d4920f`）。**过程文件清理方案已撤销**：证据目录、提示词和审阅记录照常保留在版本库中，不迁移、不删除、不改 `.gitignore`。
> 之前各轮提示词的红线与环境仍然有效；冲突处以本文件为准。
> 起点：分支 `fix/issue22-clearance-validation`，HEAD = 本文件所在提交（祖先 `52b816c`）。
> 证据目录：`docs/issue22-evidence/issue22-r3-<yyyymmdd>-a/`。
> 本轮分三个阶段，**每个阶段结束都要停下来汇报**，收到维护者的"继续"后才进入下一阶段。

## 0. 节点 4 审阅结论

**#22 的内容层面已满足关闭条件。** 规划会话复核了以下各项：
- 第二轮 10 个 run 全部 PASS，都没有超时，head 均为 `7e4d26c`，world 为 `aa689ec1…`，与仓库当前文件一致；10 个 run 扫描 0 行不安全授权；
- T1/T2/T3 的修复层次正确：T2 的根因（Supervisor 导入 PROTO 必须声明 `IMPORTABLE EXTERNPROTO`）有 Webots R2025a 源码行号支撑；恢复后先用 `getFromDef`/类型/位姿校验，失败时写 `fault_recovery_failed` 并退出，不再伪造恢复；
- world 文件只改了一行声明。旧 world hash 在非 docs 文件中已无残留，policy、两份 waypoint graph、矩阵、#21 的 permission fixture 都已同步；
- `src/`、verifier、observation、gate、安全门槛均未改；`52b816c` 相对 `7e4d26c` 只改了 docs；1090 passed，CI 绿。

合并前还剩三处缺口：

| 编号 | 问题 | 原因 |
|---|---|---|
| C1 | Tier A 中有 5 个 PASS（`front_and_rear_far_F_left/B_right`、`front_gap_below_15_B_right`、`rear_gap_below_15_F_right`、`publisher_pause_during_execution_B_left`）是第一轮在 `a50f4ce`、world `a9de04d7` 上跑的，之后 world、runtime、矩阵都改过 | 关闭证据最好全部出自最终代码；5 个 run 墙钟合计约 5 分钟 |
| C2 | world hash 变化会影响 #21 的 adapter 和 #29 的回归，但 `normal_F_left` 没有在新 world 上复跑 | #21、#29 已关闭，不能因为本 PR 让它们回归 |
| C3 | PR #32 的标题和正文还停留在"round 1, phase B; Tier A pending" | 转 ready 前必须与最终状态一致 |

## 1. 阶段 1：最终 head 复验（不改代码）

1. 确认 HEAD 包含本文件所在提交，tracked 文件干净（`full_pytest_exit.txt` 如果只是重跑测试覆盖了内容，先 `git restore`）。
2. 串行跑 C1 的 5 个 case：先 `--check-only`，再正式跑，每个最多两次。期望全部 PASS，关键数字与第一轮一致（front/rear gap 38.0014/37.9986 m、首次拒绝 2.01/2.0/2.0、#8 同 identity 恢复）。
3. 跑 `normal_F_left`（#21 adapter，命令与 `docs/issue29-evidence/issue29-postmerge-20261023-e1/commands-postmerge.log` 相同），判据：
   - runner `FINAL_PASS`；
   - analyzer `PASS / PASS / 0`；
   - `lane_change_completion_oracle.complete = true`；
   - 全程 0 个 `obstacles_mps == 0` 周期；
   - 完成时刻与 33.67 s 相差 ±1 s 以内，超出范围要解释。
4. 对这 6 个 run 运行 `scan_unsafe_authorizations_r2.py`（传入本轮 run 目录），输出 `unsafe_authorization_scan_r3.json`。
5. 写 `RUN_LOG.md`，末尾附一张最终证据表：#22 的 8 条条款 × 证据 run 目录，**只引用最终 world `aa689ec1…` 上的 run**（第二轮 10 个 + 本轮 6 个）。第一轮的 run 标为历史证据。
6. 提交并推送（大 trace 不提交，只提交摘要和小 JSON）。
7. 任何一项失败：停下来报告，不要改代码。
8. **停下来汇报**：HEAD、6 个 run 的结果表、扫描结果。

## 2. 阶段 2：PR 转 ready（不合并）

1. 重写 PR #32：
   - 标题：`fix(webots): validate target-lane front and rear clearance in the city scene (#22)`
   - 正文写：
     - 最终 STATUS_MATRIX 摘要；
     - 三处修复：R1 发布实测速度；T1 触发窗判据；T2 恢复校验 + `IMPORTABLE EXTERNPROTO`；
     - 场景修正：D1/D3/D4/T3；
     - 测试数；
     - 最终证据表；
     - 已知限制：超出范围、归入 #31 的项。
   - 正文只写 `Refs #22 #20 #31`，**不写关闭关键词**；完成后用 `gh pr view 32 --json closingIssuesReferences` 确认结果为 `[]`。
   - 把最终正文存档为 `docs/issue22-evidence/issue22-r3-*/PR_BODY_FINAL.md`。
2. 推送，CI 绿后执行 `gh pr ready 32`。确认 `isDraft = false`、`mergeable = MERGEABLE`。**不合并，不 approve，不关闭 #22。**
3. 在 #22 下发一条收口评论：最终证据表 + PR 链接，并说明"维护者提交 AI journal 后合并；合并后在 main 上复验 `normal_F_left` 与 `dynamic_rear_ttc_F_left`，再关闭本 issue"。
4. **停下来汇报**：HEAD、PR 状态（ready、CI、mergeable、closingIssuesReferences）、评论链接。
5. 然后**等待**维护者把 AI journal 提交到本分支，预期为 `docs/ai-journal/2026-10-23-issue22-*.json` 加对应的 `.provenance.json`，命名参照现有的 `2026-10-23-issue29-pr30-sessions.*`。**维护者说"继续"之前，不进入阶段 3。**

## 3. 阶段 3：合并、main 复验、关闭 #22（维护者提交 AI journal 并说"继续"之后）

参照 #29 的做法：

1. 前置检查：
   - `git fetch upstream`；本地分支与 `upstream/fix/issue22-clearance-validation` 一致；
   - `git log --oneline -3 -- docs/ai-journal` 能看到维护者的提交；**不修改 AI journal 的内容**；
   - PR #32 CI 绿、`mergeable = MERGEABLE`、`closingIssuesReferences = []`。
2. squash 合并，提交信息显式写明，**不删除分支**（证据链接依赖它）：
   ```powershell
   gh pr merge 32 --squash --subject "fix(webots): validate target-lane front and rear clearance in the city scene (#22)" --body-file docs/issue22-evidence/issue22-r3-<yyyymmdd>-a/SQUASH_BODY.txt
   ```
   - `SQUASH_BODY.txt` 写修复要点（R1/T1/T2，以及场景修正）、测试数、`Refs #22 #20 #31`，不写关闭关键词。这个文件先提交到分支，再执行合并。
   - 合并后用 `gh pr view 32 --json mergeCommit,state` 记录合并提交 SHA，并确认 `git ls-remote --heads upstream fix/issue22-clearance-validation` 仍然存在。
3. 在 main 的合并提交上复验：
   - 主工作区执行 `git fetch upstream; git switch --detach <merge-sha>`，并确认 editable 安装的导入路径就是本工作区的 `src/`。**不要**用 git worktree，否则会测错代码。
   - `normal_F_left`：判据同阶段 1 第 3 步；
   - `dynamic_rear_ttc_F_left`：verifier PASS，`rear_ttc_below_3s` 连续 ≥ 0.75 s，`dynamic_actor_motion_oracle` PASS；
   - 输出到 `docs/issue22-evidence/issue22-postmerge-<yyyymmdd>-a/`；
   - 复验结束后 `git switch fix/issue22-clearance-validation`。复验证据的摘要可以在分支上追加一个提交并推送，**不得**再向 main 推送。
4. 两项都 PASS 后：
   - 在 #22 发最终评论：合并提交 SHA、两项复验的关键数字、证据路径（链接指向 `fix/issue22-clearance-validation` 分支）；然后执行 `gh issue close 22 --reason completed`；
   - 在 #20 发一条简短进度同步：#22 已关闭，剩余事项见 #23/#24/#31。**#20 保持 open。**
   - 任一项复验失败：**不关闭 #22**，停下来报告。
5. **最终汇报**：合并 SHA、两项复验结果、#22 与 #20 的状态、分支仍然存在。

## 4. 红线（本轮）

- 不改写任何已推送的历史：不 rebase，不 amend 已推送的提交，不 force push，不删除分支。
- 不迁移、不删除任何证据或文档文件，不改 `.gitignore`（清理方案已撤销）。
- 不改 `src/`、verifier、observation、gate 或任何安全门槛；复验失败时不要临时改代码。
- AI journal 由维护者提交，执行者不修改它的内容。
