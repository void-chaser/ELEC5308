# Issue #24 Phase A — freshness clock chain (H1)

Run: `issue24-r1-20261024-a`  
Baseline: `3787198` (#23 squash merge)  
Evidence: `docs/issue24-evidence/issue24-r1-20261024-a/`  
Reproduction: `scripts/a2_freshness.py` → `artifacts/freshness_chain.json`

## 1. Every clock in one planning cycle

| Clock | Where it is produced | What it means |
|---|---|---|
| `driver.getTime()` | `src/group2_autonomy/adapters/webots/adapter.py:577` (also `:294`, `:321`, `:464`) | Webots simulation time of the current control step. |
| `VehicleState.timestamp` | `adapter.py:577,604-610` | Copied from `driver.getTime()` in the same call that reads GPS/gyro/IMU. |
| GPS / IMU sample time | not exposed | Devices are enabled at the basic timestep (`adapter.py:252-254`), so the value read is the latest sample of the current step. |
| Truth packet timestamp | `examples/webots_demo/controllers/lane_change_truth/lane_change_truth.py:353` | `supervisor.getTime()` at publish time; parsed once and never restamped (`lane_change_observation.py:367-387`). |
| Camera frame timestamp | `adapter.py:298-304,396` | Most recent camera sampling boundary, intentionally older than the control step. |
| Perception timestamp | `examples/webots_demo/controllers/group2_demo/perception_bridge.py:105` | The camera frame timestamp behind the detections. |

## 2. Which clock each layer treats as "now"

| Layer | "Now" used | Code |
|---|---|---|
| Observation builder | `float(state.timestamp)` | `examples/webots_demo/controllers/group2_demo/group2_demo.py:1534` |
| Builder pose skew guard | compares `now_s` with `state.timestamp` | `lane_change_observation.py:1193` |
| Builder truth age | `now_s - snapshot.timestamp_s` | `lane_change_observation.py:1382-1385` |
| Bridge gate | `vehicle_state.timestamp` | `navigation_planner_bridge.py:407` |
| BasicPlanner start | `float(vehicle_state.timestamp)` | `src/group2_autonomy/planning/basic_planner.py:564` |
| BasicPlanner HOLD | `float(state.timestamp)` | `basic_planner.py:811` |

One cycle is: `driver.step()` → `adapter.read_vehicle_state()` (stamps `getTime()`) → perception → observation factory → bridge/planner. `run_autonomy_step` reads the state once per cycle (`demo_pipeline.py:93`) and passes that same object to the factory and the planner.

## 3. Offline reproduction

The script builds the shipped builder fixture at `NOW = 10.0` and varies the three clocks independently. "Expected" was fixed before running.

| Case | now_s | state.timestamp | packet timestamp | packet age | result | expected |
|---|---:|---:|---:|---:|---|---|
| baseline, all clocks equal | 10.00 | 10.00 | 10.00 | 0.000 | qualified | qualified |
| state frozen, truth +0.10 | 10.00 | 10.00 | 10.10 | −0.100 | `truth_snapshot_stale` | `truth_snapshot_stale` |
| state frozen, truth +0.02 (tolerance boundary) | 10.00 | 10.00 | 10.02 | −0.020 | qualified | qualified |
| both frozen | 10.00 | 10.00 | 10.00 | 0.000 | qualified | qualified |
| state advances, truth frozen | 10.20 | 10.20 | 10.00 | 0.200 | `truth_snapshot_stale` | `truth_snapshot_stale` |
| state frozen, now is real time +0.20 | 10.20 | 10.00 | 10.00 | 0.200 | `vehicle_pose_stale` | `vehicle_pose_stale` |

Planner clock on the same observation (`observation_timestamp_s = 10.0`):

| `current_time_s` | result |
|---:|---|
| 10.00 | accepted |
| 10.10 | accepted |
| 10.16 | `observation_stale` |
| 10.20 | `observation_stale` |
| 9.90 | `observation_from_future` |

All six builder cases and all five planner cases matched the pre-declared expectation (`ALL_EXPECTATIONS_MATCH`, exit 0).

## 4. Answers

**Can the current code reject within 0.15 s if GPS or state stops updating?**

- If the **truth stream keeps advancing** while the state freezes: yes, but for a different reason than the skew guard. The packet becomes newer than `now_s`; once the negative age passes the 0.02 s future tolerance the builder returns `truth_snapshot_stale` (`lane_change_observation.py:1383`). With a 50 ms truth period that is the second packet, well inside 0.15 s.
- If **both** the state and the truth stream freeze: no. Every timestamp in the chain freezes together and the observation stays "fresh" forever. This is unavoidable without an independent clock.
- In the **shipped controller** the second case cannot arise from normal wiring: `run_autonomy_step` rebuilds `VehicleState` from `driver.getTime()` every cycle, and Webots does not advance time inside a controller step.
- **Residual gap (confirmed, not exploitable in normal operation):** `VehicleState` carries no sensor acquisition timestamp, so a GPS/IMU device that stops refreshing while `driver.getTime()` advances is invisible. The adapter re-reads the device every cycle and validates finiteness, but cannot distinguish a repeated sample from a new one.

**H1 verdict:** partially confirmed. The skew check at `lane_change_observation.py:1193` is a tautology in production because the only caller passes `now_s = state.timestamp`. It is still a useful unit-level guard, and the production state is not stale, so this round does **not** justify changing the controller clock. Phase B should add the missing four-site freshness tests rather than alter the clock; a sensor-acquisition timestamp would be an API change for a device-fault mode that Webots does not exercise.

## 5. Why no B1 code change is proposed

1. The three observation freshness checks are already anchored to the planning clock, not the camera clock (`navigation_planner_bridge.py:402-409`, regression test `test_lane_change_gate_uses_planning_time_not_camera_time`).
2. Passing `driver.getTime()` instead of `state.timestamp` at `group2_demo.py:1534` would be a no-op in the same cycle: both are the same `getTime()` value.
3. A meaningful state-age check needs a second clock in `VehicleState`; that is a core API change, not an issue-#24 observation-contract fix. It is recorded as a residual limitation for #20 follow-up.
