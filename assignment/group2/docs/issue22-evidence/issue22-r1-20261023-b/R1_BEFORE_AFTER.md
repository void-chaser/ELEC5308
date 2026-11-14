# R1 修复前后对照（fake Supervisor，同一场景）

来源：`r1_fake_scenario_table.py` → `r1_fake_scenario_table.json`。

模型：Physics-backed Solid，指令 15.000 m/s；`setVelocity` 之后同一步的 `getVelocity` 返回指令值回声，
下一次 `step()` 的物理速度为 0.98× 指令（14.700 m/s），与 C2-b 实测的 15.000 → 14.70 一致。
verifier 的 `_actor_motion_oracle` 容差为 **1e-4 m/s**（`verify_issue22_scenario.py:553-554`）。

| t (s) | 指令 (m/s) | 旧顺序：包内 / motion (m/s) | 旧差值 | 新顺序：包内 / motion (m/s) | 新差值 |
|---|---|---|---|---|---|
| 0.06 | 15.000 | 15.000 / 14.700 | 0.300000 | 14.700 / 14.700 | 0.000000000 |
| 0.12 | 15.000 | 15.000 / 14.700 | 0.300000 | 14.700 / 14.700 | 0.000000000 |
| 0.18 | 15.000 | 15.000 / 14.700 | 0.300000 | 14.700 / 14.700 | 0.000000000 |
| 0.24 | 15.000 | 15.000 / 14.700 | 0.300000 | 14.700 / 14.700 | 0.000000000 |

- 旧顺序相关样本：**0/4**（差值 0.3 > 1e-4，每个样本都判 `no unique time-aligned packet actor`）；
- 新顺序相关样本：**4/4**（差值 0，`<= 1e-4`）。

复现（不启动 Webots）：

```powershell
$py='C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
& $py docs/issue22-evidence/issue22-r1-20261023-b/r1_fake_scenario_table.py
```

单测：`examples/webots_demo/tests/test_lane_change_truth_publish_order.py`
（`test_truth_packet_publishes_the_measured_actor_sample_not_the_command`；
负对照 `test_commanding_before_the_packet_is_the_negative_control`；
回归 `test_stationary_and_parked_actors_never_receive_velocity_commands`）。
