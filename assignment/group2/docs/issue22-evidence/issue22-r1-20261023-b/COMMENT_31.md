## (C) 归因更正（来自 #22 节点 2 复核，2026-10-23 追加）

本项对应**第四轮** run `docs/issue29-evidence/issue29-round4-20261023-d1/phase4-issue21-deny/`
（`trace_index 4333–4432`、t ≈ 44.32 s）。它的 verifier FAIL 来自 `webots/process.json` 的
`timed_out=true`、`exit_code=1`：墙钟 **180.451 s** 超过 180 s 上限，走
`verify_issue22_scenario.py:1021-1022`；与 `packet_correlation_failures` 无关。

同一个 run：

- `receiver_publisher_correlation.status = PASS`：2817 行相关成功 + **1616** 行 not_applicable
  （4432 行 packet、4433 行 trace）；
- `lane_change_completion_oracle.complete = true`。

第三轮的 `docs/issue29-evidence/issue29-round3-20261023-c1/phase4-issue21-deny/` 是同类 run
（墙钟 180.487 s、2817 + 1284 = 4101 行），根因相同；两组数字属于不同 run，不能混用。
此前“节点 1 的 1616 有误”的说法是错的：1616 对应 d1，正确。

因此本项原写的 `sample_count = 0` 只是**现象**，根因是墙钟预算（#22 的 D4）。
#22 已按类别把预算改为 deny `{10 s, 120 s}`、complete `{60 s, 420 s}`、fault `{30 s, 240 s}`；
verifier 判定代码不改。

Refs #22
