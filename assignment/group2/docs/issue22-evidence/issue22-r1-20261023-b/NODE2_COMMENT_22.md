## 节点 2：阶段 B 完成（draft PR #32，Tier A 待跑）

- HEAD：`dd30bb6`；PR：https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/pull/32（**draft**）
- `gh pr view 32 --json closingIssuesReferences` → `[]`；PR 正文只写 `Refs #22 #20 #31`。
- 本评论同时更正 #31 (C) 的归因（见最后一节）。

### 本轮提交

| commit | 内容 |
|---|---|
| `85195f9` | fix(webots)：truth 包发布**实测**速度（R1）；新增 3 个 fake Supervisor 单测（含负对照与 stationary/parked 回归） |
| `43293ac` | test(issue22)：dynamic F/B（v=12、[30,31]、42 m）、adjacent 后方 20 m、deny/complete/fault 预算；生成器与几何单测；重新生成矩阵 JSON |
| `48e41be` | docs(issue22)：R3/R5/R6/R7 修正；`baseline_pytest.log` 转 UTF-8 无 BOM；证据索引；删除 4 个未引用脚本 |
| `dd30bb6` | docs(issue22)：本轮 PR 正文存档 |

### R1：新发现的 truth 包缺陷（阶段 A 漏项，已修）

修复前：`tick()` 先 `getVelocity` 记录实测值，随后 `setVelocity(15)`；`make_snapshot` 再读一次 `getVelocity`，
拿到的是刚下发的指令值 **15.000 m/s**，而物理实测约 **14.70 m/s**（接触损失约 2%）。
`_actor_motion_oracle` 要求两者差 ≤ 1e-4（`verify_issue22_scenario.py:553-554`），所以从 t ≥ 0.17 s 起
每个样本都判 `no unique time-aligned packet actor`；C2-b 只有 2/10 个样本相关成功。
对 `rear_ttc_below_3s` 的 deny case，verifier 的 PASS 条件包含 `motion_oracle=PASS`（`1035-1037`），
**修复前这个 oracle 不可能通过**。

修复后：`tick()` 只测量并写 `actor_motion.jsonl` → `make_snapshot` 发布同一物理样本 → 发包结束后
`runtime.after_publish()` 才下指令。同一 fake 场景：旧顺序包内/实测 = 15.000/14.700（0/4 相关），
新顺序 = 14.700/14.700（4/4 相关），见 `docs/issue22-evidence/issue22-r1-20261023-b/R1_BEFORE_AFTER.md`。
1e-4 容差未放宽；`parked_proto` / `physics_solid_stationary` 仍然永远不收指令。

### R2/R5：动态与相邻车几何

- `dynamic_rear_ttc_F_left`：v 15→**12 m/s**、触发窗 [19.5,21]→**[30,31] m**、初始间距 **42 m**；
  新增 `dynamic_rear_ttc_B_right`（同参数）。42 m 时 actor 距车道起点 **2.5429 m**（45 m 会越界 0.46 m，
  `_project_polyline` 会把站位夹到端点）。触发时刻 `(42−31)/12 = 0.916667 s`；最坏 `T=(30−15)/12=1.25 s ≥ 1.10 s`。
- `adjacent_lane_actor_*`：从源车道前方 8 m 改为**后方 20 m**。按 PROTO 真实尺寸（节点原点在后轴）：
  ego 后悬 **0.8775 m**、Prius 前悬 **3.50 m** → 保险杠间隙 **15.6225 m**（≥ 9.4 m，且 > 6 m 释放带）。
  走廊出口推导同步更正：16.84 m 行程 + 5 m 停车 → 21.84 m 保险杠间隙 = **26.2211 m 中心距**。
- 预算：deny **{10 s, 120 s}**、complete **{60 s, 420 s}**、fault **{30 s, 240 s}**。

### R3：#31 (C) 归因更正

#31 (C) 对应**第四轮** run `docs/issue29-evidence/issue29-round4-20261023-d1/phase4-issue21-deny/`：
`timed_out=true` / `exit_code=1`，墙钟 **180.451 s** > 180 s，走 `verify_issue22_scenario.py:1021-1022`；
与 `packet_correlation_failures` 无关。同 run `receiver_publisher_correlation.status=PASS`
（2817 相关 + **1616** not_applicable；4432 包、4433 行 trace），`lane_change_completion_oracle.complete=true`。
第三轮的 `issue29-round3-20261023-c1` run（180.487 s、2817+1284、4101 行）是同类、同根因，但数字属于另一个 run。
所以 `sample_count=0` 只是现象，根因是墙钟预算。verifier 本轮不改；更正已同步到 #31。

### 验证

- 全量 pytest：**1076 passed**（基线 1069，+7；3 个 truth 顺序 + 4 个生成器/几何），exit 0；
- `ruff check --no-cache .`：All checks passed；
- 安全门槛（15 m / 3 s / 0.15 s / 12°）零改动；`verifier`、`observation`、`gate`、`src/` 未改。

### 下一步

阶段 C（Tier A）先跑 `dynamic_rear_ttc_F_left`；若仍在触发前被 Webots 结束（`step()==-1`、无 stop/limit 事件），
保存 webots stdout/stderr、heartbeat、`supervisor_runtime.jsonl` 后停下报告，不重跑。

Refs #22 #20 #31
