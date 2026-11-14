# 执行者提示词：Issue #29 第五轮（文档更正 → squash 合并 → main 复验 → 关闭 #29）

> PR #30：head `83a7551`，分支 `fix/issue29-lane-change-obstacle-stop`，CI 绿，MERGEABLE，落后 main 0 个提交
> #29 OPEN；#21 CLOSED；#31 OPEN（follow-up）；#20 OPEN（父 issue）
> 本轮 run-id：`issue29-postmerge-<yyyymmdd>-e1`
> 本轮**不改任何代码**：只改文档、GitHub 文本，做合并和合并后复验。

## 0. 目标与红线

目标（按顺序做，前一步没完成不要进入下一步）：
1. 确认第四轮的成果已经全部提交并推送；
2. 修正文档里的错误归因、补全 #31、去掉 3 个 BOM、修好合并后复验清单，作为一个小提交推送到 PR；
3. 修正 PR 正文，确认合并 PR **不会**自动关闭 #29，然后用写死的提交信息做 squash 合并；
4. 在合并后的 main 上复验一次 `normal_F_left`；
5. 复验通过后，在 #29 贴出结果并关闭 #29；同时在 #21、#20 同步。

红线：
1. 不改 `src/`、`examples/`、`tests/` 下的任何代码，不改任何阈值、断言或 oracle。
2. 不 force push，不重写历史，不直接 push 到 main。合并只能通过 PR #30 的 squash merge。
3. 合并时**不删除**分支 `fix/issue29-lane-change-obstacle-stop`：#29、#21、#31 的评论都链接到这个分支上的 blob，删除分支会让所有证据链接失效。
4. 合并后的复验不过，就**不关闭 #29**，也不回滚合并，如实上报并停下。
5. 汇报时照抄 runner、analyzer、verifier 的总判定原文。
6. git 操作设置 `GIT_TERMINAL_PROMPT=0`。证据文件用 Python 写，或用 `Out-File -Encoding utf8`；**禁止**用 `>`、`*>`、`Tee-Object` 写证据（之前因此产生过 UTF-16 和 BOM 文件）。
7. Webots 一次运行约 200–230 s 墙钟。上一轮工具侧的 120 s 超时曾把运行中断过：本轮请用后台任务或足够长的超时来跑，**不要中途杀掉**。同一时间只运行一个受管 Webots。

环境：Python `C:\Users\ziyan\miniconda3\envs\elec5308\python.exe`；测试 `python .pytest-workaround/run_pytest.py -q -p no:cacheprovider`（当前 1069 passed）；lint `python -m ruff check --no-cache .`。
远端：`upstream` = USYD-ELEC5308/26-S2-Assignment2-Group2（PR 与 main 都在这里）；`origin` = void-chaser 的 fork，**本轮不用**。

## 1. 审阅已核实的事实（开工前复核，结果写进 `commands.log`）

- F1【进度已保存】第四轮成果已经全部提交并推送：`upstream/fix/issue29-lane-change-obstacle-stop` = `83a7551`，**不需要再做空提交**。审阅人在本地又追加了一个**未推送**的提交（提交信息 `docs(issue29): archive the round-5 prompt and fix the archived prompts`，父提交为 `83a7551`），只改了 `docs/issue29-audit-prompt/`：新增本提示词，更新 README，并修正第二到四轮提示词归档时误带的反斜杠。
- F2【合并会自动关闭 #29】`gh pr view 30 --json closingIssuesReferences` 返回 `[29]`。PR 正文第 136–138 行有 `Fixes #29`、"will close #29 on merge" 这类字样，GitHub 把它们识别成了关闭引用（反引号挡不住）。**不改正文就合并，#29 会被自动关闭。**
- F3【ROUND4_ANALYSIS §6.1 归因错误】第四轮 `normal_F_left` 中 `obstacles_mps < 25` 的 45 个周期（t=13.05–24.94 s）的真实情况是：
  - 全部是相机检测到的远处车辆：前向 27.2–39.6 m，间隙 23.5–35.9 m；
  - 全部位于本周期规划路径终点之外（路径长 16.7–19.3 m）。`_obstacle_overlaps_path` 对超出路径终点的目标按 fail-closed 处理，一律判为重叠；
  - 其中 40 个周期，第三轮在同一时刻的最近重叠检测完全相同（例如 39.558 m，横向 [4.91, 7.02]），只是当时间隙超过 slow 距离，限速仍是 25；
  - 9.61–12.79 m/s 这些值是**包络**算出来的，不是慢速带：√(2·2.5·(23.48−5)) = 9.61，√(2·2.5·(35.88−5)) = 12.43；
  - 其余 5 个周期，第三轮同一时刻没有最近重叠检测；
  - 45 个周期里限速都没有低于当时的目标速度，所以不影响行为。

  "少丢弃的 75 个检测在约 6.9 m 的慢速带把限速压到 9.61"这一说法不对。410→335 的 `dropped_detections` 总数是对的（逐行求和已核实）。

  **含义**：启用包络后，超出路径终点、按 fail-closed 判为重叠的相机检测，在间隙 < 5 + v²/(2a) 时就会限速。在导航上限 8 m/s 下，这个间隙是 17.8 m。方向是保守的，但文档必须写对。
- F4【高速接近只有离线证据】两个接近场景里，曲率限速把车速反复压到 1 m/s。间隙小于 8 m 以后，实际车速只有 1–1.8 m/s；8 m/s 那一档最高只在间隙约 12 m 时跑到 5.75 m/s。"8 m/s 接近也能停住"的依据是离线模型（最终间隙 4.15 m）加运动学余量（包络假设 2.5 m/s²，实测满刹约 4.3 m/s²），Webots 里没有直接验证过。
- F5【harness 问题】`no_permission_runtime_deny` 的 runner 退出码仍是 2。来源是 #22 verifier 的 `independent_traffic_geometry_oracle`：truth 包流在 t≈44.32 s 结束后，controller 又写了约 100 行 trace（`trace row has no valid packet identity`），`sample_count=0`。这是 harness 层面的问题，和 #21 的判定无关。**决定：记入 #31，本轮不修。**
- F6【BOM】下面 3 个已跟踪文件以 UTF-8 BOM（`EF BB BF`）开头：
  - `docs/issue29-evidence/issue29-round3-20261023-c1/phase4-issue21-deny.console.log`
  - `docs/issue29-evidence/issue29-round3-20261023-c1/phase4-neg-adjacent-lane-actor-F-left.console.log`
  - `docs/issue29-evidence/issue29-round3-20261023-c1/phase4-neg-front-gap-below-15-F-left.console.log`
- F7【POST_MERGE_CHECKLIST 有两个会让复验失真的错误】
  - (a) 用的是 `git fetch origin` / `origin/main`，而 `origin` 是 fork，应该用 `upstream`；
  - (b) 建议新建 `git worktree` 来跑。但 elec5308 环境里的项目是 editable 安装：`__editable__.elec5308_group2_autonomy-0.1.0.pth` 指向 `D:\Projects\26-S2-Assignment2-Group2\src`，`issue21_runtime_adapter` 启动 Webots 时又不设置 `PYTHONPATH`（见 `command.json` 的 `environment_overrides`）。所以在 worktree 里跑，控制器实际导入的是**主工作区**的 `src`，而不是 worktree 里 main 的代码，复验就测错了对象。
  - **正确做法**：在主工作区里 detach 到合并后的 main 提交上跑（`checkpoints/`、`yolo26n.pt` 本来就在主工作区，不用复制），并在运行前核实导入路径（见第 4 阶段）。

## 2. 第 0 阶段：确认进度已保存（只读）

```powershell
$env:GIT_TERMINAL_PROMPT=0
git fetch upstream
git status -sb
git rev-parse upstream/fix/issue29-lane-change-obstacle-stop    # 期望 83a7551…
git log --oneline -2                                           # 期望：审阅人的本地提交在上，83a7551 在下
git diff --name-only upstream/fix/issue29-lane-change-obstacle-stop HEAD   # 期望：只有 docs/issue29-audit-prompt/ 下的文件
git status --short --untracked-files=no                        # 期望：为空
```
期望全部满足。不一致就停下来上报，不要自己 reset、rebase 或 pull。审阅人的本地提交会在 1.5 随你的提交一起推送。

## 3. 第 1 阶段：文档更正（一个提交，推送到 PR）

1.1 **ROUND4_ANALYSIS.md**：文件头约定第 1–4 节"不得修改"，第 5 节以后"只追加"，所以**不要改原有的任何一行**。在文件末尾追加：

`## 7. 更正（第五轮审阅，<日期>）`

- 7.1 更正 §6.1"与第三轮的行为差异"一段的归因。先写一个脚本 `docs/issue29-evidence/<run-id>/recheck_round4_limited_cycles.py`，输出 `recheck_round4_limited_cycles.json`。输入是第四轮和第三轮 `phase4-normal-F-left-run` 的 `ego_trace.jsonl`（本机有，不提交）。脚本逐周期给出：
  - 时间、`obstacles_mps`、`obstacle_nearest` 的前向距离、间隙、横向区间、`geometry_source`；
  - 本周期路径长度，以及检测是否超出路径终点；
  - 包络算出的值 √(2·2.5·(间隙−5))，以及它与 `obstacles_mps` 的差（应 < 1e-6）；
  - 第三轮同一时刻的最近重叠检测，以及当时是否有丢弃；
  - `obstacles_mps` 是否低于当时的目标速度。

  然后用脚本算出的数字写更正文字。预期结果是第 1 节 F3 的数字；如果你算出来不一样，以你的结果为准，并说明差异。
- 7.2 写清楚 F3 的含义：在 8 m/s 上限下，包络会对间隙小于 17.8 m、超出路径终点、按 fail-closed 判为重叠的相机检测生效。只说明，不改行为。
- 7.3 写清楚 F4：高速接近能停住，目前只有离线模型和运动学余量作为证据。

1.2 **POST_MERGE_CHECKLIST.md**：可以直接修改，但要在文件开头加一行"第五轮更正：……"说明改了哪些地方。按 F7 改正：
  - 把 `origin` 改成 `upstream`；
  - 删掉 worktree 方案，换成第 4 阶段的"主工作区 detach + 导入路径核实"步骤；
  - 写明**不要删除** PR 分支，并说明原因。

1.3 **去掉 BOM**：用 Python 读取 F6 的 3 个文件，去掉开头的 `EF BB BF`，按原字节写回（不改换行符）。再对 `git ls-files docs/issue29-evidence docs/issue29-audit-prompt` 做一次全量检查，要求没有任何文件以 `EF BB BF` 或 `FF FE` 开头。

1.4 **归档提示词**：审阅人已经把 `docs/issue29-audit-prompt/` 的改动提交在本地（见 F1），你不需要再处理这个目录。

1.5 提交并推送：
```powershell
git add docs/issue29-evidence/issue29-round4-20261023-d1/ROUND4_ANALYSIS.md `
        docs/issue29-evidence/issue29-round4-20261023-d1/POST_MERGE_CHECKLIST.md `
        docs/issue29-evidence/issue29-round3-20261023-c1/*.console.log `
        docs/issue29-evidence/<run-id>/recheck_round4_limited_cycles.py `
        docs/issue29-evidence/<run-id>/recheck_round4_limited_cycles.json `
        docs/issue29-evidence/<run-id>/commands.log
git diff --cached --stat      # 只允许出现上面这些文件
git commit -m "docs(issue29): correct the round-4 limited-cycle attribution and the post-merge checklist" -m "Refs #29 #31"
git push upstream fix/issue29-lane-change-obstacle-stop     # 快进推送，会同时带上审阅人的本地提交
```
提交信息里**不能**出现 fix/fixes/close/closes/resolve/resolves 紧跟 `#数字` 的写法。
等 CI 两个 job（Documentation、Lint and unit tests）都通过再往下走；CI 失败就停下上报。

## 4. 第 2 阶段：GitHub 文本更正

2.1 **PR #30 正文**（`gh pr edit 30 --repo USYD-ELEC5308/26-S2-Assignment2-Group2 --body-file <file>`，正文先写进证据目录里的 `PR_BODY_ROUND5.md`）：
  - 把"The 75 detections the old rule dropped now survive, slow the target to 9.61 m/s…"那段，改成 F3 的正确归因（指向 ROUND4_ANALYSIS §7）；
  - 把"Squash message"一节改成第 3 阶段写死的提交信息原文；
  - **删掉所有在 issue 编号前出现关闭关键词的写法**，包括反引号里的、引号里的、否定句里的（例如 `Fixes #29`、"will close #29"）。要提到 e382fe4，就写成"commit e382fe4 的提交信息里含有对 issue 29 的关闭关键词"，不要在关键词后面紧跟 `#29`；
  - 加一行：合并后不删除分支（证据链接依赖它）。

2.2 **核实不会自动关闭 #29**：
```powershell
gh pr view 30 --repo USYD-ELEC5308/26-S2-Assignment2-Group2 --json closingIssuesReferences --jq '.closingIssuesReferences|map(.number)'
```
**必须返回 `[]`**。如果改完正文仍返回 `[29]`，很可能是 PR 页面右侧 "Development" 栏手动关联了 #29，这只能在网页上解除：停下来，请维护者在网页上解除关联后再继续。**不要带着 `[29]` 合并。**

2.3 **#31 追加评论**（用 `--body-file`），新增三项：
  - (A) F3：超出路径终点的相机检测按 fail-closed 判为重叠，启用包络后会在 17.8 m 内限速（8 m/s 上限下）。写出 45 个周期的统计，链接 ROUND4_ANALYSIS §7；
  - (B) F4：高速接近能停住，目前只有离线证据；建议以后做一个曲率限速不会把车速压低的直道接近场景；
  - (C) F5：truth 包流结束后多出约 100 行 trace，导致 #22 verifier 的 `independent_traffic_geometry_oracle` 判失败，runner 退出码为 2（`no_permission_runtime_deny`，第四轮 4.2）。写出 `sample_count=0`、包流结束时刻约 44.32 s、受影响的 trace 下标范围。建议的修法是：在 verifier 里裁掉包流结束之后的尾部行，或者让 controller 在 truth 停止后不再写 trace 行，修法需要另行讨论。

## 5. 第 3 阶段：squash 合并

3.1 合并前检查（任一项不满足就停下）：
```powershell
$env:GIT_TERMINAL_PROMPT=0
gh pr view 30 --repo USYD-ELEC5308/26-S2-Assignment2-Group2 --json headRefOid,mergeable,state,closingIssuesReferences
gh pr checks 30 --repo USYD-ELEC5308/26-S2-Assignment2-Group2
git fetch upstream; git rev-list --count upstream/fix/issue29-lane-change-obstacle-stop..upstream/main   # 期望 0
```
期望结果：state OPEN、mergeable MERGEABLE、headRefOid 等于第 1 阶段推送后的 SHA、closingIssuesReferences 为 `[]`、两项检查都通过、落后 main 0 个提交。如果 main 有了新提交，**不要 rebase**，停下上报。

3.2 合并。用显式的标题和正文，**替换掉** GitHub 自动拼接的子提交信息（这样 e382fe4 的关闭关键词不会进入 main）。`--match-head-commit` 防止合并到意料之外的 head；**不加** `--delete-branch`。

把下面的正文原样写入证据目录里的 `SQUASH_BODY.txt`：
```text
Issue 29 work across four review rounds; evidence under docs/issue29-evidence/.

- Camera extrinsics measured in the city world (1.7178 m above the road,
  1.72 m forward of the rear axle); every ground projection now reports
  vehicle-frame coordinates.
- Lane-change endgame: the arrival transient no longer holds or brakes; the
  trace records completed_lane_change_identity and a "completed" gate result,
  so both oracles read the same completion evidence.
- Optional planar lidar range channel fused with the camera detections
  (fail-closed when unsure, stale scans are not fused); obstacle rules compare
  the bumper clearance; optional kinematic obstacle envelope (2.5 m/s^2 in the
  Webots demo). All new parameters default to the previous behaviour.
- Webots: normal_F_left FINAL_PASS; approach-to-stop at 5 and 8 m/s commands
  stops at a 4.76 m bumper gap; no_permission_runtime_deny keeps
  wait_before_boundary PASS at 0.885 m.

Known limits and follow-ups: #31.

Refs #29 #21 #20
```
然后执行：
```powershell
$head = gh pr view 30 --repo USYD-ELEC5308/26-S2-Assignment2-Group2 --json headRefOid --jq .headRefOid
gh pr merge 30 --repo USYD-ELEC5308/26-S2-Assignment2-Group2 --squash `
  --subject "fix(perception): calibrate the camera, add a lidar near-field channel and complete normal_F_left (#30)" `
  --body-file docs/issue29-evidence/<run-id>/SQUASH_BODY.txt --match-head-commit $head
```

3.3 合并后立即核对：
```powershell
gh pr view 30 --repo USYD-ELEC5308/26-S2-Assignment2-Group2 --json state,mergeCommit --jq '[.state,.mergeCommit.oid]'
gh issue view 29 --repo USYD-ELEC5308/26-S2-Assignment2-Group2 --json state --jq .state   # 必须仍是 OPEN
git fetch upstream; git log -1 --format='%H%n%B' upstream/main                        # 必须等于 mergeCommit，提交信息与上面一致
git ls-remote upstream refs/heads/fix/issue29-lane-change-obstacle-stop               # 分支必须仍然存在
```
如果 #29 被自动关闭了：立即执行 `gh issue reopen 29`，评论说明原因，并在报告中如实写出。

## 6. 第 4 阶段：在合并后的 main 上复验 `normal_F_left`

4.1 切到合并提交（在主工作区里做，不建 worktree，原因见 F7）：
```powershell
git status --short --untracked-files=no      # 必须为空
$merge = git rev-parse upstream/main
git switch --detach $merge
git rev-parse HEAD                           # 必须等于 $merge
```
4.2 核实导入的是这份代码（结果写进 commands.log）：
```powershell
$py='C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
& $py -c "import group2_autonomy, inspect; from group2_autonomy.planning.basic_planner import BasicPlanner; print(group2_autonomy.__file__); print('obstacle_envelope_decel_mps2' in inspect.signature(BasicPlanner).parameters)"
```
期望：路径为 `D:\Projects\26-S2-Assignment2-Group2\src\group2_autonomy\__init__.py`，第二行输出 `True`。另外确认 `checkpoints\road_perception\inference_fp32.pt` 和 `yolo26n.pt` 都存在，且没有残留 `webots*` 进程。

4.3 运行（用后台任务，或把超时设为 ≥ 600 s，不要中途中断）：
```powershell
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left `
    --output docs/issue29-evidence/<run-id>/postmerge-normal-F-left-run `
    --mode fast --batch --rendering --simulation-time-s 45 --wall-time-s 300
```
4.4 判定（与第四轮 4.1 完全相同，开跑前已写死，跑完不得修改）：
  - runner `status = FINAL_PASS` 且 `bounded_runner_exit_code = 0`；
  - analyzer `status / safety_status / invariant_violation_count` = `PASS / PASS / 0`；
  - verifier `lane_change_completion_oracle.complete = true`（完成时间约 33.7 s）；
  - 完成前后 ±1 s 内 0 次 `emergency_stop`、0 个 `lane_change_phase = HOLD`；
  - 全程 **0 个 `obstacles_mps == 0` 周期**；
  - 照实记录（不作为判据）：`dropped_detections` 总数（第四轮 335）、`skipped_reason` 非空的周期数（第四轮 0）、`obstacles_mps < 25` 的周期数（第四轮 45）、仿真速度（第四轮 0.2228×）。

  复用第四轮的 `phase4_check.py`。需要改路径时，复制一份到本轮目录再改，不要改原文件。输出 `postmerge_check.json`。

4.5 收尾：
  - 确认没有残留 `webots*` 进程；三个 `controllers/*/runtime.ini` 已被 runner 还原（仍是未跟踪文件）；
  - 执行 `git switch fix/issue29-lane-change-obstacle-stop` 回到原分支；
  - 本轮复验产物**留在本机**，不提交、不推送到 main。要进仓库的话，以后走单独的文档 PR。

## 7. 第 5 阶段：记录与关闭

5.1 **复验全部通过时**：
  - 在 #29 下评论（`--body-file`），内容包括：合并提交 SHA；4.2 的导入路径核实结果；runner、analyzer、verifier 的总判定原文；4.4 每条判据的结果和记录项；PR #30 和 #31 的链接；说明复验产物只保存在本机。
  - 然后关闭：`gh issue close 29 --repo USYD-ELEC5308/26-S2-Assignment2-Group2 --reason completed`。
  - 在 #21 下简短评论：PR #30 已合并，合并提交 `<sha>` 上的 `normal_F_left` 复验结果。#21 保持 closed。
  - 在 #20 下同步进展：#29 已关闭，剩余事项见 #31。**不要关闭 #20 和 #31。**

5.2 **复验任一判据不通过时**：
  - **不关闭 #29**；
  - 把差异和总判定原文贴到 #29，并在 #31 里记一条；
  - 不回滚合并，不改代码，停下来上报。

## 8. 交付清单

报告中逐项写明：
1. 第 0 阶段的两个 SHA；
2. 第 1 阶段的提交 SHA、CI run 编号和结论、BOM 全量检查结果；
3. 第 2 阶段 `closingIssuesReferences` 的前后对比，以及 #31 评论的链接；
4. 第 3 阶段的合并提交 SHA、main 上的提交信息全文、#29 在合并后的状态、分支是否仍然存在；
5. 第 4 阶段的命令、导入路径核实结果、world/policy/graph 的 sha256、墙钟和仿真时间、三份总判定原文、判据表；
6. 第 5 阶段 #29、#21、#20 的评论链接，以及 #29 的最终状态。

## 9. 停止点（任一项出现就如实上报，不要绕过）

- 第 0 阶段的检查与预期不一致（远端 SHA、本地提交、改动范围、工作区）；
- 第 1 阶段 CI 失败；
- `closingIssuesReferences` 不是 `[]`；
- main 已经前进（落后数不为 0）；
- 合并后 #29 被自动关闭（先 reopen 再上报）；
- 4.2 的导入路径不是主工作区的 `src`，或者签名检查不是 `True`；
- 复验任一判据不通过。
