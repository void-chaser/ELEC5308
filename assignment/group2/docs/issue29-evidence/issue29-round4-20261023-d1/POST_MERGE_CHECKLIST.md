# 合并后复验清单（issue #29 第四轮）

**第五轮更正（2026-10-23）**：本文件改了三处，其余不动——

1. 拉取远端一律用 `upstream`（`USYD-ELEC5308/26-S2-Assignment2-Group2`）；
   原文写的 `origin` 是 void-chaser 的 fork，`origin/main` 不是本仓库的 main；
2. 删掉"新建 git worktree"的方案，改成**在主工作区里 detach 到合并后的 main 提交**
   上跑，并在运行前核实导入路径。原因：`elec5308` 环境是 editable 安装
   （`__editable__.elec5308_group2_autonomy-0.1.0.pth` 指向
   `D:\Projects\26-S2-Assignment2-Group2\src`），而 `issue21_runtime_adapter`
   启动 Webots 时不设 `PYTHONPATH`（见 `command.json` 的 `environment_overrides`），
   所以 worktree 里的控制器实际导入的是**主工作区的 src**，复验就测错了对象；
3. 写明**不要删除**分支 `fix/issue29-lane-change-obstacle-stop`：#29、#21、#31 的评论
   都链接到这个分支上的 blob，删分支会让所有证据链接失效。

本文件写给维护者。合并**之后**在 `main` 上做一次与第四轮 4.1 等价的复验，
把结果追加到 #29 的评论里，再关闭 #29。合并前不要跳过这一步：第四轮的所有
Webots 证据都是在分支 head `f86dda8` 上跑的，合并提交本身没有跑过。

## 1. 合并方式

用 **squash** 合并 PR #30，提交信息只写：

    Issue 29 work across four review rounds; evidence under docs/issue29-evidence/.
    ...
    Refs #29 #21 #20

**不要**在提交信息里写任何"关闭关键词 + issue 编号"的组合（`Fixes #29`、
`Closes #29` 之类）：GitHub 会据此在合并时自动关闭 #29。第一轮的修复提交
`e382fe4` 的提交信息里有这种写法，所以合并时要么写死 squash 提交信息
（替换掉 GitHub 自动拼接的子提交信息），要么先确认它不会进入 main。

**合并时不要加 `--delete-branch`。** 分支 `fix/issue29-lane-change-obstacle-stop`
要保留：#29、#21、#31 的评论都引用它上面的 blob（例如
`docs/issue29-evidence/...` 与 `examples/webots_demo/...`），删掉分支会让这些链接
全部 404。

## 2. 准备（主工作区，不建 worktree）

```powershell
cd D:\Projects\26-S2-Assignment2-Group2
$env:GIT_TERMINAL_PROMPT=0
git fetch upstream
git status --short --untracked-files=no      # 必须为空
$merge = git rev-parse upstream/main
git switch --detach $merge
git rev-parse HEAD                           # 必须等于 $merge
```

主工作区里已经有运行 `normal_F_left` 必需、但不在 git 里的两个资源，**不用复制**：

| 资源 | 位置 |
|---|---|
| `checkpoints/`（lane_segmentation/best_model.pt、road_perception/inference_fp32.pt） | 主工作区 |
| `yolo26n.pt` | 主工作区 |

另外确认 Python 环境仍是 `C:\Users\ziyan\miniconda3\envs\elec5308\python.exe`，
且 Webots R2025a 的 pythonCommand 指向它（否则控制器起不来）。

## 3. 核实导入的是这份代码（跑之前）

```powershell
$py = 'C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
& $py -c "import group2_autonomy, inspect; from group2_autonomy.planning.basic_planner import BasicPlanner; print(group2_autonomy.__file__); print('obstacle_envelope_decel_mps2' in inspect.signature(BasicPlanner).parameters)"
```

期望输出 `D:\Projects\26-S2-Assignment2-Group2\src\group2_autonomy\__init__.py`
与 `True`。如果路径不是主工作区的 `src`，说明测的不是 detach 出来的代码，
**停下来**。同时确认没有残留 `webots*` 进程。

## 4. 运行 normal_F_left

```powershell
& $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left `
  --output docs/issue29-evidence/postmerge-normal-F-left-run `
  --mode fast --batch --rendering --simulation-time-s 45 --wall-time-s 300
```

一次运行约 200–230 s 墙钟。用后台任务或把超时设到 ≥ 600 s，不要中途杀掉。

判定与第四轮 4.1 **完全相同**：

* runner `status = FINAL_PASS` 且 `bounded_runner_exit_code = 0`；
* analyzer `status = PASS`、`safety_status = PASS`、`invariant_violation_count = 0`；
* verifier `lane_change_complete` 为 PASS（完成时间约 33.7 s）；
* 完成前后 ±1 s 内 0 次 `emergency_stop`、0 个 `lane_change_phase = HOLD`；
* 全程 **0 个 `obstacles_mps == 0` 周期**；
* `range_fusion.dropped_detections` 记录在案（第四轮为 **335**，第三轮为 410），
  `skipped_reason` 计数记录在案（第四轮为 0）；
* `obstacles_mps < 25` 的周期数记录在案（第四轮为 45，见 `ROUND4_ANALYSIS.md` §7）；
* 仿真速度 ≈ 0.22× 实时（第四轮 Webots 子进程 202.0 s / 45 s = 0.2228×）。

第四轮的完整数字见
`docs/issue29-evidence/issue29-round4-20261023-d1/phase4_normal_check.json`，
复验脚本为同目录的 `phase4_check.py`（需要改路径时复制一份再改，不要改原文件）。

## 5. 记录与关闭

1. 把新 run 的 `status`、analyzer 三件套、`dropped_detections`、0 速度周期数
   追加到 #29 的评论（可以附上新的 trace 摘要或 `phase4_normal_check.json` 的
   拷贝）。
2. 如果以上任一项不满足：**不要关闭 #29**，把差异贴到 #29 与 #30，并在
   #31 里记一条；不回滚合并、不改代码。
3. 全部满足后再关闭 #29（PR 合并本身不关闭它）。

## 6. 清理

```powershell
cd D:\Projects\26-S2-Assignment2-Group2
git switch fix/issue29-lane-change-obstacle-stop
```

复验产物留在本机（**不提交、不推送到 main**；要进仓库就走单独的文档 PR）。
确认没有残留 `webots*` 进程，且三个 `controllers/*/runtime.ini` 仍是被 runner
还原后的未跟踪文件。
