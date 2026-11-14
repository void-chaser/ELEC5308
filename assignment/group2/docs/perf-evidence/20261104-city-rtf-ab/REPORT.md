# 城市场景 RTF A/B — perf/city-rtf-port-20261104

日期：2026-11-04  主机：RTX 4060 Laptop / 24 逻辑核 / 交流供电 / Turbo
World：examples/webots_demo/worlds/group2_city_demo.wbt（只测这一个）
BASE = upstream/main 80f671d；OPT = perf/city-rtf-port-20261104（4 个独立 commit）

## 0. 结论（先行）

- **通过（主判据，中位数比值）：OPT/BASE = 1.484**（B 组，安静主机，各 3 次，按 §5.1 交错 A B A B A B）。
- 敏感性对照（A 组，同一协议，但主机上有外部重负载）：**1.060**，落在 1.05–1.10 的 marginal 区间。
- 两组都 ≥ 1.05；合规组（B）≥ 1.10。结论：**移植成立，收益量级 1.06–1.48，取决于主机负载/GPU 频率态**。
- 行为一致性：31 次运行全部通过可复现的门槛（`scripts/perf/check_city_arms.py`，31/31 PASS）；70 s / 120 s 运行全部跑完 377.33 m 路线并停在终点；里程跨度 0.006 m（0.0016%）；0 次急停；无异常退出。
- test-mode 验收（issue-21 normal_F_left，两臂各一次）：均 FINAL_PASS，publisher 均为 100 Hz、序号连续、无重复时间戳，**packet_age max 0.010 s**，换道受理/完成时刻与 gate 结论**逐位一致**（见 §4.6）。
- 逐项实测（安静主机，相对 BASE 中位数）：**P1 +3.2%**、**P2 +42.2%**、**P3+P4 在 P2 之上再 +4.3%**、**P6 无需移植（上游已关闭）**。
- P5：FP16 几何等价（横向偏移差 0.18 mm、中心线差 0.02 px），但概率图 max abs 0.01047 > 0.01 阈值 → **不建议本轮翻转默认**。

## 1. 测量装置

- `scripts/perf/run_city_arm.py`（新建，未复用 ad08591）：
  - 生产模式：**不设 LANE_CHANGE_TEST_MODE**；把 world 复制到 run 目录 `<run>/worlds/` 并在副本里把自车起点改成 normal_F_left（x=-151.75, y=-121.0571, z=0.65, heading=1.570796）；仓库 world 从未被写。
  - 为了让 Webots 从副本里找到控制器，run 目录内用 junction 暴露 `controllers/ plugins/ textures/`；控制器代码里 `Path(__file__).resolve()` 经 junction 解析回真实仓库路径，因此两臂跑的就是各自 commit 的文件（meta.json 记录每个文件的 SHA-256）。
  - 写 `<run>/navigation/navigation_request.json`（request_id=perf-<run>，action=navigate，destination_id=EXIT_G_V_B_4_5），并覆盖 `LANE_CHANGE_NAV_RUNTIME_DIR=<run>/navigation`（默认会写进仓库 waypoints，已避免）。
  - 子进程环境从白名单构建：WEBOTS_HOME、PYTHONPATH=<repo>\\src、GROUP2_ACCELERATOR=auto、GROUP2_TRAFFIC_DEBUG=0、GROUP2_PROFILE_STEPS=1、GROUP2_PROFILE_DIR=<run>；显式删除 LANE_CHANGE_TEST_MODE / 录制 / AMP / 线程覆盖等一切实验开关。
  - 启动：`webots.exe --batch --mode=fast --stdout --stderr <world 副本>`；仿真时间 ≥ 目标后 `taskkill /T` 强杀（窗口已 flush，不丢数据）。
  - 请求在**驱动第一个 profile 窗口出现后**写入：此时 NavigationAdvisor 已构造完毕，新 request_id 必然被接受（advisor 只忽略启动时已存在的 id）。
  - meta.json：git HEAD/分支/脏文件、world 源与副本 SHA-256、两处编辑行、控制器与权重 SHA-256、GPU 时钟中位数/极值、墙钟、完整环境快照、host 进程快照。
  - 已存在的 run 目录一律拒绝复用。
- 指标：区间 RTF = (sim_t2 − sim_t1)/(wall_t2 − wall_t1)，t1 = 首个 `sim_time_end_s ≥ 8 s` 的窗口，t2 = 最后一个 `sim_time_start_s ≤ 68 s` 的窗口；wall 为该区间各窗口 `wall_total_s` 之和。**不是**逐窗口 RTF 的算术平均。
- 数据源：项目自带 step profiler（25 步/窗口，每窗口带 sim 区间与 wall 总时长），`scripts/perf/summarize_city_ab.py` 汇总为 runs.json / ab-summary.md。
- 行为观测：`ELEC5308_SCORING_TRACE`（两臂相同，每步一行，含位置/速度/目标速度/油门/刹车），用于里程、1 Hz 车速占比、急停计数、终点状态。其开销约 0.2%/步，两臂对称。

## 2. 两臂 RTF 表

### B 组（主判据；安静主机，协议组）

| arm | run1 | run2 | run3 | 中位数 | 均值 | p10 | p90 | min | max | GPU MHz(中位) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BASE | 0.6018 | 0.5930 | 0.5924 | **0.5930** | 0.5957 | 0.5924 | 0.6018 | 0.5924 | 0.6018 | 840–855 |
| OPT  | 0.8876 | 0.8736 | 0.8798 | **0.8798** | 0.8803 | 0.8736 | 0.8876 | 0.8736 | 0.8876 | 1080 |

- **中位数比值 OPT/BASE = 1.4835**；离散度：BASE (max−min)/median = 1.6%，OPT = 1.6%（远小于 15%，无需补测）。
- 区间：sim 60.24 s / wall 100.1–101.7 s（BASE）对 wall 67.9–69.0 s（OPT）。

### A 组（敏感性对照；同一协议，但主机上有外部 Python 评估作业占用 ~9 核）

| arm | run1 | run2 | run3 | 中位数 | 均值 | p10 | p90 | GPU MHz(中位) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BASE | 0.5811 | 0.4780 | 0.4821 | 0.4821 | 0.5137 | 0.4780 | 0.5811 | 750–855 |
| OPT  | 0.5813 | 0.5048 | 0.5108 | 0.5108 | 0.5323 | 0.5048 | 0.5813 | 810–915 |

- 中位数比值 **1.0596**（marginal）；均值比 1.036；成对比值 1.000 / 1.056 / 1.060。
- A 组期间外部作业把整机 CPU 打到 ~58–60%，两组都被压慢；证据见 `host-contention-20261104T0251.json`，被污染的一次 loop-opt 运行已作废删除。

### A/A 对照（排除"交替顺序/热惯性"解释）

| run | arm | RTF | GPU MHz |
| --- | --- | --- | --- |
| cbase-1 | BASE | 0.5896 | 825 |
| cbase-2 | BASE | 0.5987 | 862 |

连续两次 BASE 仍是 0.59 / ~840 MHz，与交错序列里的 BASE 一致 → **BASE 的低频、低 RTF 是该项自身的稳态，不是 A/B 交替造成的**。

## 3. 每项改动与实测收益

安静主机，插值对照（同时间段）：

| 臂 | RTF（逐次） | 中点 | 相对 BASE 中位数 | 相对 BASE 均值 | GPU MHz |
| --- | --- | --- | --- | --- | --- |
| BASE | 0.5924 / 0.5930 / 0.6018 | 0.5930 | 1.000（均值 0.5957） | 1.000 | 840–855 |
| 仅 P1 | 0.6097 / 0.6140 | 0.6118 | **+3.2%** | +2.7% | 870 |
| 仅 P2 | 0.8430 / 0.8439 | 0.8435 | **+42.2%** | +41.6% | 1065–1080 |
| OPT = P1+P2+P3+P4 | 0.8736 / 0.8798 / 0.8876 | 0.8798 | **+48.3%** | +47.8% | 1080 |

口径：相对量一律除以 **BASE 的中位数 0.593046**（行内另列相对均值 0.595743 的值）；单项臂只有 2 次，
其中位数取两次的**中点**（P1 0.611817、P2 0.843484）。若改用"较低样本"当 2 次的中位数（0.6097 / 0.8430），
P2 会读作 +42.1%、P3+P4 会读作 +4.4%；本报告统一用中点，故为 **+42.2%** 与 **+4.3%**。

因此 **P3+P4 在 P2 之上再贡献 +4.3%**（0.8798/0.8435）。

### 各 stage 实测（安静主对，每步/每帧均值）

| stage | BASE | OPT | 变化 |
| --- | --- | --- | --- |
| 每步墙钟 | 16.61–16.88 ms | 11.26–11.44 ms | −32% |
| driver.step（P1 目标） | 3.08–3.38 ms | 2.16–2.25 ms | −32% |
| perception.lane（P3/P4 目标） | 33.53–34.05 ms/帧 | 23.53–23.79 ms/帧 | −30% |
| perception.yolo（P2 影响面） | 20.54–20.90 ms/帧 | 15.75–15.88 ms/帧 | −24% |
| planner.plan（纯 CPU，无推理） | 2.63–2.65 ms | 1.60–1.61 ms | −39% |
| GPU SM 时钟中位 | 840–855 MHz | 1080 MHz | +27% |

- **P1**：把 Supervisor 会合从每 10 ms 一次改成每 50 ms 一次后，driver.step 稳定下降（contended 组同样 −0.57/−0.60/−0.59 ms，3/3 一致）。收益 **+3.2%**（相对 BASE 中位数；相对均值为 +2.7%）。
- **P2**：把 torch CPU 线程池在 CUDA 主机上压到 1。**这是本轮最大项**：不仅推理帧变快，连完全不碰 torch 的 `planner.plan` 都降 39%，说明 BASE 的 24 线程 OpenMP 池在与同进程的单线程工作抢 CPU；同时 GPU 能稳定在 1080 MHz（BASE 只有 840–855），即共享功耗预算被让给了 GPU。这与历史"python 侧吃掉 10.9 个核"的记录一致。
- **P3/P4**：lane 后处理等价改写 + 只回传 ego_corridor 单头，lane 每帧 −30%，在 P2 之上再 **+4.3%**（0.8798/0.8435）；单元测试把与 `np.quantile` 的差异限定在 **1 ulp 以内**（生产形状上 max ≈1e-14；两者在约 0.5% 的调用上差 1 ulp），单头与三头的几何输出完全相同。
- **P6（条件项，放弃）**：31 次运行的 profile 中**从未出现** `perception.segmenter` 或 `perception.stop_line`——上游 controller 已在 `build_a2_perception(enable_segmentation=False, enable_stop_line=False)` 关掉，本项已被上游完成，无可移植，收益 0 ms（< 0.2 ms 判据）。

## 4. 行为一致性证据

判定口径以 `scripts/perf/check_city_arms.py` 为准（可重复生成 `all-run-checks.json`）。每一项都给出
"读到的值 + 阈值"，判定就是这些布尔的与；没有任何一项可以在值不满足时判真。

| 检查（判据） | 阈值 | 实测 | 结果 |
| --- | --- | --- | --- |
| route_accepted（run.json phases） | true | 31/31 true | ✓ |
| moved_m（telemetry.mileage_m） | gate 组 ≥ 50 m；70 s/120 s 组 ≥ 300 m | gate：262.9 / 263.4 m；其余 377.3258–377.3319 m（跨度 0.006 m = **0.0016%**） | ✓ |
| moving_share_driving（telemetry.driving_moving_share） | ≥ 0.80 | **31/31 = 1.000** | ✓ |
| end_state_ok | 末速≈0 且目标速度≈0，或按预算在行驶中截断（>0.5 m/s） | 29 次 arrived（末速≈0、目标 0）+ 2 次 gate 运行按设计截断（5.73 / 5.72 m/s，目标 6.0） | ✓ |
| no_hard_stops | 0 | 31/31 = 0 | ✓ |
| clean_exit_to_target（killed_after_target_sim_time） | true | 31/31 true | ✓ |
| §5.0 门槛（30 s，两臂各 1 次） | 全项通过 | BASE/OPT 均 PASS（route 接受：start G_V_B_2_3:F0:00002 → goal PARK_G_V_B_4_5_L_04:016，376 航点） | ✓ |
| 120 s 闭环 | 两臂一致 | 里程同为 377.3258 m、终点坐标同为 (-39.0576, 151.7499)，均到达 | ✓ |
| 目标速度区间 | 两臂一致 | 最大速度同为 14.4492 m/s，终点目标速度同为 0 | ✓ |
| 异常退出 | 0 | 0；全部由 runner 在 sim 达标后终止（exit code 1 = 强杀，正常） | ✓ |
| **参考字段** speed_above_1mps_share | **不判定** | 0.397（120 s loop，含 ~47 s 终点停车段）、0.657–0.676（70 s）、1.000（30 s gate） | 仅参考 |

- `telemetry.speed_above_1mps_share` 是**全窗口**值，包含到达终点后的停车段，因此一条跑满 377 m 的健康
  70 s 运行也只读到 0.66。它现在只作为参考字段输出（`reference.speed_above_1mps_share`），**不参与判定**；
  判定的字段是 `driving_moving_share`——"首次 >1 m/s 到末次 >1 m/s"窗口内的占比。两者的差异由单元测试
  固定在真实数据上（loop-base-01 0.397 → 1.000、abq-1-base 0.662 → 1.000）。
- 旧版 `all-run-checks.json` 的 `speed_above_1mps_share_ge_0_80` 在 0.397 / 0.662 时仍为 true，是因为它
  判的是另一个字段；该键已从输出中移除，不再存在。

## 4.5 非交错对照的标注

下面两处**只作行为/机制证据，不作性能结论**，因为它们不是同一时间窗内的交错对照：

- **120 s 闭环对**：loop-base-01 与 loop-opt-01 相隔 **42 分钟**（相对本轮首次测量 +05:24 与 +47:04，
  本机 02:19:15 与 03:00:55），RTF 0.506 对 0.522。期间外部负载与 GPU 频率态都变了（GPU 750 对 810 MHz），
  两者差 3% 完全落在该漂移之内；这一对只用来说明"两臂跑完同一条 377 m 路线、终点一致"。
  此外两次都开着 `LANE_CHANGE_TRACE_PATH`，trace 本身使 RTF 降约 15%，更不能与无 trace 的正式测量并列。
- **30 s 门槛对**：gate-opt-01（0.5515）低于 gate-base-01（0.6006），相差 1m45s。20 s 的测量区间里
  启动与首次推理的固定开销占主导（区间只覆盖 sim 8–28 s，而模型加载、CUDA 预热都在这之前或刚过），
  该差值与臂无关，同样不用于 RTF。

## 4.6 test-mode 验收结果（issue-21 normal_F_left，两臂）

`LANE_CHANGE_TEST_MODE=1` 下用正式验收入口跑 normal_F_left（60 s 预算），两臂各一次，证据在
`docs/perf-evidence/20261104-acceptance/`（BASE 80f671d，wall 256.5 s；OPT a3883f5，wall 242.8 s；均 exit 0、
未超时、无已跟踪文件改动）。对照由 `scripts/perf/summarize_acceptance_arms.py` 从原始 trace / publisher 日志重算：

| 指标 | BASE | OPT | 判定 |
| --- | --- | --- | --- |
| publisher packets | 6000 | 6000 | — |
| publisher.observed_hz | **100.000** | **100.000** | 均 = 100 ✓ |
| sequence range | 0..5999，连续 | 0..5999，连续 | 连续 ✓ |
| duplicate timestamps / sequences | 0 / 0 | 0 / 0 | ✓ |
| packet_age median / p95 / max | 0.0100 / 0.0100 / **0.0100 s** | 0.0100 / 0.0100 / **0.0100 s** | ≤ 0.15 s ✓ |
| packet_age 样本数 | 1056 | 1056 | — |
| 换道受理 | **7.700 s**（planner_accepted_exact_edge） | **7.700 s**（同） | Δ = 0 ≤ 1 步 ✓ |
| 换道完成 | **12.570 s** | **12.570 s** | Δ = 0 ≤ 1 步 ✓ |
| gate 阶段序列 | not_requested → denied(did_not_take_over) → denied(outside_permission_interval) → accepted → maintained → completed → not_requested ×2 | 完全相同 | ✓ |
| assertions | 3/3 PASS | 3/3 PASS | ✓ |
| adapter / analysis status | FINAL_PASS / PASS | FINAL_PASS / PASS | ✓ |
| moved / ego_speed_max | 80.230 m / 4.920 m/s | 80.230 m / 4.920 m/s | 一致 ✓ |

结论：P1 改变了 Supervisor 的会合周期（50 ms），但在验收模式下两臂的发布节奏（100 Hz、序号连续、
无重复时间戳）、包龄（0.010 s，远低于 0.15 s 契约）、换道受理/完成时刻与 gate 结论**逐位一致**。
这也把 §4 原先的"包龄无实测"缺口补上了。

可复现性：OPT 的验收跑了两遍（第一遍在 9e694bb、第二遍在 a3883f5 的干净树上），两遍的 ego_trace 逐行比较
**6000/6000 相同**，唯一不同的是每次随机的 `run_id` 与 `packet_session_id`；上文表格用的是第二遍（干净树）。
工作树说明：OPT 那一遍的 `scenario_manifest.json.git.status` 只列出两个未跟踪路径（正在写入的证据目录
与随后的分析脚本），`git diff` 为空，controllers/src/worlds 与 a3883f5 完全一致。

**production cadence（P1 的正面证据）**：生产模式（不设 `LANE_CHANGE_TEST_MODE`）由 `run_city_arm.py`
记录，从 `profile_lane_change_truth_steps` 的 `truth.emit` 计数复算，两臂发布节奏一致——1400 包 / ≈70 s。
base 用 7000 个 10 ms 步、每 5 步发一包；opt 用 1400 个 50 ms 唤醒、每次发一包。按 "1400/span" 计为
**20.00 Hz（base）/ 20.01 Hz（opt）**，0.01 Hz 的差来自末包对齐，不是节奏变化。

**证据边界**：上面的 test-mode 验收跑的是 10 ms 步长 + 逐帧发布，与 base 的路径逐字相同，**无法检出
P1 的回归**——它能证明的是"test mode 未受影响"，不是"50 ms 路径正确"。P1 的生产路径证据只有上一条的
发布节奏；生产路线（377 m）没有换道边、truth 包没有消费者，所以 production packet age 只有算术上界
（发布周期 50 ms + 一个控制步 10 ms ≤ 60 ms < 0.15 s），无法实测。

## 5. P5：FP16 验证与建议

- **数值等价（12 帧 640×360 城市场景实录，scripts/perf/check_lane_amp_parity.py）**

| 指标 | 最大差 | 阈值 | 判定 |
| --- | --- | --- | --- |
| 概率图 max abs | **0.010466** | ≤ 0.01 | ✗ 超出 4.7%（12 帧里仅 1 帧：0.01047；其余 ≤ 0.0070） |
| confidence | 1.59e-4 | ≤ 0.02 | ✓ |
| 横向偏移 | 1.81e-4 m | ≤ 0.05 m | ✓ |
| 中心线 | 0.0189 px | ≤ 2 px | ✓ |

- **参考臂 RTF（安静主机，OPT + GROUP2_LANE_AMP=1，3 次）**：0.8816 / 0.8891 / 0.8875（中位 0.8875，GPU 1035–1042）对同时间段 FP32 0.8726 / 0.8798（中位 0.8726，GPU 1080–1110）→ **+1.7%**，且 FP16 的 GPU 时钟还略低，等时钟下大约 +2~3%。行为完全一致（里程 377.3258 m，到终点停稳，0 急停）。
- **建议：本轮不翻转默认值**。理由：几何量与下游决策几乎不受影响，但"概率图 max abs ≤ 0.01"这条历史验收线严格判定不通过（0.01047）；而 RTF 只多 1.7%，不值得为此改默认。若将来把概率图阈值放宽到 0.011 或改为只看几何量，可以再评估。
- 采样口径：parity 使用 640×360 的实录帧（与既有回放集一致），而 city world 的相机是 1280×720。
  P5 不改变默认值，因此该分辨率差异不影响本 PR 的结论；若将来启用 FP16，需在生产分辨率上复验。

## 6. 未兑现 / 与历史证据不一致的项

1. **P1 没有复现历史量级**（历史：driver.step 7.9 → 3.0 ms）。本基线 BASE 的 driver.step 已经是 3.1–3.4 ms，说明 upstream #42 已经把 Supervisor 的每步成本降下来了；P1 仍稳定有效，但只剩 +3.2%。这不是移植错误，是基线变了。
2. **production 路线本身没有包龄读数**：到 EXIT_G_V_B_4_5 的路线不含换道边，truth 包在 production
   模式下没有消费者，所以 31 次 RTF 运行的 `packet_age_s` 全为 null。该缺口由 §4.6 的 test-mode 验收补上
   （两臂 packet_age max 均为 0.010 s）；但"production 模式下包龄"仍只有发布节奏等价 + 理论上界的论证。
3. **issue-21 验收矩阵只跑了一个 case**（normal_F_left，两臂各一次，均 FINAL_PASS，见 §4.6）。
   issue-22 的全矩阵（故障注入、动态 actor、publisher pause 等）本轮**未跑**；P1 在 test mode 下不改变
   步长与发布分支，但没有端到端覆盖那 20+ 个场景。
4. **A 组只有 1.060**：外部 Python 作业（另一会话的 release 评估，~9 核）在 A 组全程运行，已记录、未杀；B 组在其结束后进行，满足 §1 前置条件。

## 7. 残余风险

1. **收益强烈依赖主机功耗/负载状态**：同一份代码，安静主机 1.48，外部重负载 1.06。报告同时给出两组，主判据取满足前置条件的 B 组。
2. **P2 是主导项，且是本机（24 逻辑核、CPU/GPU 共享功耗预算）现象**：它的收益机制依赖共享功耗预算
   （GPU SM 时钟 840–855 → 1080 MHz），换到桌面机、功耗预算独立的机器或不同散热条件下**必须复验**；
   预期收益会回落到历史量级（~9%），但不应为负。
3. **P2 的机制证据**：连纯 CPU 的 planner.plan 都降 39%，说明是进程内线程池争用而不是 GPU 加速本身；这也解释了 GPU 时钟的提升（让出功耗预算）。
4. **P1 会合步长 50 ms 对"每步都读 truth"的旧用例不再适用**——这类用例必须走 LANE_CHANGE_TEST_MODE=1（保持 10 ms）。已在控制器里按 test mode 分支硬隔离。
5. **测量开销**：开启 `LANE_CHANGE_TRACE_PATH` 时 RTF 约降 15%（loop 组 0.506/0.522 对无 trace 的 0.59/0.88），因此**任何 RTF 数字都没有开启该 trace**；trace 只用于行为/包龄取证。
6. 工作树里仍有大量历史未跟踪文件（不属于本分支），`ruff check .` 的干净门禁在干净检出上验证（见 §8）。

## 8. 门禁

在**干净检出**（`git worktree add --detach <tmp> perf/city-rtf-port-20261104`）上：

- `pytest -q`：**2772 passed, 0 failed**（61.6 s），包含本分支新增/扩展的 3 个测试文件：
  - `tests/unit/test_webots_inference_threads.py`（默认值、显式覆盖、非法值、CUDA 不可用 no-op、启动失败路径）
  - `tests/unit/test_multitask_road.py`（_sorted_quantile 7 长度 × 6 分位对 np.quantile 的 1 ulp 上界 + 一个已知差 1 ulp 的实测反例；uint8 掩码零拷贝；单头 vs 三头几何完全一致；None 语义；未知/空 head 拒绝）
  - `examples/webots_demo/tests/test_lane_change_truth_cadence.py`（两种模式的步长选择 + 0.15 s 新鲜度上界 + 非法输入）
- `ruff check .`：**All checks passed**。

说明：当前工作目录里还有大量本轮之前就存在的**未跟踪**文件（历史证据、训练/发布脚本、用户 WIP），其中 4 个未跟踪测试在当前工作目录里失败（training/release 流水线 3 个 + 用户 WIP 的 signal 几何 1 个），它们不属于本分支；干净检出上全绿。

## 9. 逐项 revert

```
git revert 68f6de1   # P4 predict_heads + 只回传 ego_corridor
git revert cdbcf45   # P3 车道后处理等价改写
git revert 9abfd1c   # P2 torch CPU 线程池上限
git revert b226f4a   # P1 Supervisor 步进与发布周期对齐
```

单项效果（安静主机，相对 BASE 中位数）：P1 +3.2%，P2 +42.2%，P3+P4 +4.3%（相对 P2）。若只想保留最大收益，可只 revert P1/P3/P4。

## 10. 复现

```
# 一臂（分支决定 BASE/OPT）
python scripts/perf/run_city_arm.py --repo <repo> --arm OPT \
    --run-dir <repo>/docs/perf-evidence/<date>/runs/<run> \
    --sim-seconds 70 --rtf-start-s 8 --rtf-stop-s 68

# 汇总（生成 runs.json / ab-summary.md）
python scripts/perf/summarize_city_ab.py --evidence <evidence-dir>

# FP16 与 FP32 的数值等价
python scripts/perf/check_lane_amp_parity.py --frames <frames> --count 12 --output parity.json
```

复制一份 harness 到仓库外再跑两臂，可避免"切分支时脚本本身也在变"的歧义（本轮就是这么做的）。

## 11. 证据清单

- `runs.json`：31 次运行的区间 RTF、sim/wall 跨度、GPU 时钟、里程/车速/急停、问题列表（按 cohort 分组）。
- `ab-summary.md`：按 cohort 的 arm 统计表（median/mean/p10/p90/min/max + 比值）。
- `all-run-checks.json`：31 次运行的门槛逐项判定（由 `scripts/perf/check_city_arms.py` 生成，
  每项含 actual / threshold / passed；`speed_above_1mps_share` 只作为 reference）。
- `../20261104-acceptance/`：test-mode 验收（§4.6）。`base/`、`opt/` 各一次 normal_F_left 运行，
  `comparison.json` / `comparison.md` 是 `scripts/perf/summarize_acceptance_arms.py` 的重算结果，
  `compression.json` 记录四个大 JSONL 的原始/压缩字节数（ego_trace 与 publisher_packets 以 .gz 存储）。
- `host-contention-20261104T0251.json`：A 组期间外部负载的现场记录。
- `lane-amp/parity.json` + `lane-amp/frames/`（12 帧）+ `lane-amp/` 参考臂运行。
- `runs/<run>/meta.json`、`run.json`、`route_summary.json`、`profile_*.jsonl.gz`（每窗口 sim 区间 + wall 时长，压缩存储）。
- 原始 per-step trace / ego telemetry 已按 15.7 MB 上限裁剪删除（数据已汇总进 run.json）。
