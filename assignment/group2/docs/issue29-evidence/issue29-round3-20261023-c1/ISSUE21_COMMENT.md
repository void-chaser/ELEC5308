## 运行时条款已满足（第三轮，PR #30 head 847885b）

三项证据，全部是最终 head 上的真实 Webots 运行
（run issue29-round3-20261023-c1）：

1. **停车点复验**（no_permission_runtime_deny）：
   minimum_waiting_body_clearance_to_permission_boundary_m = **0.88499 m**
   （PR #30 之前的证据 0.88503 m）。ego 在 deny 窗口里停在边界前 0.885 m，
   直到窗口结束后才执行换道。
2. **换道完成**（normal_F_left）：runner FINAL_PASS / exit 0，analyzer
   PASS/PASS/0，verifier complete=true，identity_completion_feedback_rows = 2，
   完成后稳定段 11.33 s、最大横向误差 **0.0496 m**；全程 0 个 HOLD、0 个
   obstacles_mps == 0。
3. **gate 拒绝**（front_gap_below_15_F_left）：gate 分支
   front_gap_below_minimum 已观测，77 行连续拒绝，0 个 accepted、0 个
   EXECUTING，unsafe_accepted_or_maintained_rows = []。

### 一个必须说明的断言结果

同一个 no_permission_runtime_deny 运行里，runner 的
**wait_before_boundary 断言是 FAIL**（另两条 PASS），所以该次 runner 退出码是 2。
原因不是停车点：analyzer 的 minimum_waiting_body_clearance 仍是 0.885 m，但
"所有 denied 行的车身余量 >= 0"这条判据把 t = 33.67 s 的完成握手行
（final_gate_reason = change_completed_progress_feedback_pending，带
completed_lane_change_identity）也算成 denied，而该行车身已合法越过边界。

这一行在第二轮的 normal_F_left trace 里同样存在，因此不是第三轮引入的；
本轮没有修改断言或 trace 分类去迁就它。已记录到 #31 第 2 节，等维护者决定
（完成握手行不再标 denied，或断言排除带完成证据的行）。

本 issue 保持 closed；如果维护者认为上面这条断言必须在关闭前变绿，那是 #31
的工作，不需要重开本 issue。
