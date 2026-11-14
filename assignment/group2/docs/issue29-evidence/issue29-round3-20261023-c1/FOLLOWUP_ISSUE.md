## 背景

这份 issue 只**记录**，不修任何东西。它收集 issue #29 第三轮（run
issue29-round3-20261023-c1，PR #30，head 847885b）里被证实、但明确不在 #29
范围内的东西。全部数字可以在
docs/issue29-evidence/issue29-round3-20261023-c1/ROUND3_ANALYSIS.md
与同目录的 JSON 里复核。

## 1. 场景/矩阵判据与几何不一致（#22）

* adjacent_lane_actor_F_left 把 actor 放在 ego 后轴前方 **8.000 m**。ego 前悬
  3.6775 m、ToyotaPriusSimple 车尾 0.70 m，因此 t = 0 的保险杠间隙只有
  **3.6225 m**，已经在 stop_distance_m = 5.0 的停车带内。"从远处接近、在
  [4, 6] m 第一次停车"在这个场景里物理上不可达。要么把 actor 放到 >= 9.4 m，
  要么把期望窗口改成"停在原地且间隙 >= 2 m"。
* 同一 case 的 limits.wall_time_s = 180 s 在 0.2x 实时下跑不完
  simulation_time_s = 120 s（第二轮实测 180 s 只跑到 t = 41.08 s，
  timed_out = true）。要么缩短仿真预算，要么放宽墙钟。

## 2. #21 的完成握手行与 wait_before_boundary

normal_F_left 与 no_permission_runtime_deny 在完成时刻（t = 33.67 s）都会写一行
final_gate_result = "denied"、final_gate_reason =
"change_completed_progress_feedback_pending" 的 trace，同时带
completed_lane_change_identity。这一行在完成之后，车身已经越过边界。

analyze_lane_change_trace.py 的 wait_before_boundary
（examples/webots_demo/tools/analyze_lane_change_trace.py:1503-1521）要求
**所有** denied 行的车身余量 >= 0，于是这一行让该断言 FAIL：第三轮
no_permission_runtime_deny 跑满 41 s（旧证据只跑 7.62 s）后
wait_before_boundary = FAIL，而停车点本身没有变化
（minimum_waiting_body_clearance_to_permission_boundary_m = 0.88499 m，
旧证据 0.88503 m）。

需要决定：(a) 完成握手行不再标成 denied；或 (b) 断言排除带完成证据的行。
两者都会动 trace 契约/工具，本轮刻意没有改。

## 3. 相机通道的固有限制

* bbox 的横向区间按最近距离投影，4.5 m 长的车侧视时被压缩约 **1.1 m**
  （第一轮 ROOT_CAUSE 第 4 节）；
* 地面测距整体偏远 **1.7-2.4 m**（第三轮实测 120 个周期，中位 +1.94 m）；
* 底边截断后 distance_m 饱和在 **7.373 m**，接地点的可见下限是 5.59 m；
* 近距离（间隙 < 1 m）YOLO 会丢失目标：S2 里 t = 3.35 s 起
  detection_count = 0，最后一次检出在 t = 3.64 s。

第三轮的融合只在"有雷达关联"时绕开这些误差，相机通道本身没有修。

## 4. 单层雷达的物理限制

* 雷达是**单层、水平、离地 0.7888 m**。TeslaModel3Simple 在雷达平面上只有
  座舱盒（x 在 [-0.77, 2.13]、半宽 0.75），比整车碰撞盒短 0.11 m、窄 0.15 m；
  Lincoln MKZ / Range Rover 的下车身盒上沿只比雷达高 **9 mm / 6 mm**，
  悬挂俯仰就可能让雷达只看到更窄的座舱。
* 比 0.79 m 更低的障碍（路缘、矮墩、倒地物）完全看不见，只能靠相机。
* 急刹俯仰会让水平雷达打到地面：S2 在接触前（3.80-3.90 s）有 8 个周期出现
  走廊内、无法归因的短距点。
* 已用真值 oracle 量化外参（最近点误差中位 0.043 m），但**没有**做俯仰补偿；
  如果要长期使用，建议记录 IMU 俯仰并在融合层补偿或剔除。

## 5. 停车标志 / 停止线的距离语义

stop_distance_m 现在按**保险杠间隙**定义（5.0 m）。停车标志与停止线仍按
"到停止线的距离"，两者在同一套判断里混用。是否统一成保险杠间隙，需要维护者
决定（本轮按要求没有动）。

## 6. 路径退化时雷达通道 fail-closed

计划路径少于 2 个点时走廊无法定义，雷达通道会把所有簇当作走廊内障碍并停车
（N2 的最后 77 个周期可见）。这是保守行为，但"没有路径"并不等于"前方有障碍"，
建议后续按"路径不可用 -> 只用相机通道 + 降低速度上限"处理。

## 复现

    docs/issue29-evidence/issue29-round3-20261023-c1/ROUND3_ANALYSIS.md
        第 3.5、4.4、5.2、5.4 节
    docs/issue29-evidence/issue29-round3-20261023-c1/phase3_replay.json
    docs/issue29-evidence/issue29-round3-20261023-c1/shadow_oracle_s1.json / _s2.json
    docs/issue29-evidence/issue29-round3-20261023-c1/phase4_normal_f_left_check.json
    docs/issue29-evidence/issue29-round3-20261023-c1/phase4-issue21-deny/issue21_analysis/summary.json
