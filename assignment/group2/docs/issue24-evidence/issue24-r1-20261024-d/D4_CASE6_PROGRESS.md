# D4 — case 6: what "0 planner progress" can and cannot mean

Case: `publisher_pause_during_execution_B_left` (run `issue24-r1-20261024-c1`)
Reproduction: `case6_hold_progress.py` -> `case6_hold_progress.json`

## A. What "advance" could mean, and what the trace carries

| candidate definition | trace fields | measurable? | result during HOLD |
|---|---|---|---|
| vehicle physical displacement | `ego_position_xy_m` | yes | **0.0839 m** straight line, 0.0926 m along the path |
| route edge / cursor advance | `edge_key`, `route_epoch`, `from/to_waypoint_id` | yes | **0 changes** (1 distinct value each) |
| lane-change projectile advance | `frozen_world_path_m`, `active_lane_change_identity`, `execution_start_source_road_s_m` | yes | **0 changes**; the frozen path hash is identical to the pre-fault hash |
| path index / trajectory time parameter | — | **no such field** | not recorded |
| commanded target speed | `target_speed_mps`, `brake`, `emergency_stop` | yes | 53/53 rows: 0.0 m/s, brake 1.0, emergency stop |
| lateral progress from the manoeuvre start | not recorded directly; `lateral_offset_m` is the lane-normal offset | partial | 3.499786 -> 3.499560 m (**-0.23 mm**) |
| planner state machine | `lane_change_phase`, `lane_change_recovery_count` | yes | phase stays `HOLD`; the recovery counter advances 0 -> 1 -> 2 |

The planner has no stored progress counter to read. `BasicPlanner` derives
progress from the current pose against the frozen start pose
(`_lane_change_lateral_progress`, `basic_planner.py:875-883`), so "progress" is
a function of where the car physically is, not an independent step count.

## B. Measured facts

| quantity | value |
|---|---|
| HOLD rows | 53 |
| HOLD window | 10.17 – 10.69 s (0.52 s) |
| planner state during HOLD | `EXECUTING` (unchanged) |
| lane-change phase during HOLD | `HOLD` (1 distinct value) |
| active identity during HOLD | 1 distinct value, identical before/during/after |
| frozen world path | 1 distinct value; identical to the pre-fault path hash |
| `planned_local_path_m` | 53 distinct values — re-expressed in the current ego frame every cycle, so it is **not** a progress signal |
| commanded target speed | 0.0 m/s in 53/53 rows |
| brake / emergency stop | 1.0 / true in 53/53 rows |
| authorised rows | 0 |
| physical displacement | 0.0839 m straight, 0.0926 m along the path |
| travel along the source road | 0.0879 m (`observed_source_road_s_m` 61.2985 -> 61.2146, road_s decreases in the B direction) |
| recovery counter | 0 -> 1 -> 2 inside the HOLD window |
| first ACTIVE row after the hold | 10.70 s |
| trace end | 11.40 s (0.70 s after recovery) |
| `completion_feedback` after recovery | `null` in every row |

Two independent tools agree on the path:
* the analyzer's null/freshness checks do not look at the path at all;
* the verifier's fault oracle records exactly **one** `active_path_sha256_values`
  entry, `path_preserved_during_fault: true` and
  `same_execution_resumed_after_recovery: true` (`acceptance_summary.json`).

## C. The claim the evidence supports

The phase-C report said "the planner commanded zero speed throughout, so there
was **0 planner progress**". Zero commanded speed is a control output, not a
count of planning advances, and the trace has no field that counts them. The
supported statement is:

> During HOLD (10.17–10.69 s, 53 rows) the planner commanded zero target speed,
> full brake and emergency stop in every row; the frozen path, route edge,
> route epoch and lane-change identity were unchanged, and no row was
> authorised. The vehicle physically slid **0.0839 m** (0.0879 m along the
> road). The trace does not record a planning-progress counter, so it cannot
> directly show "0 advances"; what it shows is that the plan was frozen and the
> commanded motion was zero.

The distinction matters because the 0.0839 m is real: the ego's own station and
the manoeuvre's lateral progress both moved, by an amount consistent with a
braking slide, while the plan did not.

## D. Implementation evidence that HOLD freezes the plan

This is **unit-test** evidence about the planner, not a count from this Webots
run, and it must be cited as such:

* `tests/unit/test_lane_change_evidence_loss.py::test_hold_never_replans_or_moves_the_frozen_path`
  drives six consecutive HOLD cycles and asserts, each cycle, that
  `_lane_change_world_path`, `_lane_change_target_world` and
  `_lane_change_start_position` are unchanged and the state stays
  `EXECUTING`.
* `tests/unit/test_lane_change_freshness_contract.py::test_basic_planner_active_hold_rejects_each_freshness_failure`
  asserts the frozen path is unchanged while each freshness failure holds.
* `tests/unit/test_lane_change_evidence_loss.py::test_invalid_truth_coverage_never_drives_in_any_branch`
  asserts `target_speed_mps == 0.0`, `emergency_stop` and an unchanged frozen
  path for six cycles of invalid truth coverage.

Together they support "a HOLD cycle does not advance or replace the plan". They
are not a measurement of this run.

## E. Recovery is not completion

The original case-6 acceptance target (node-2 prompt line 66) is: HOLD start and
end times, no advance during HOLD, recovery on the same identity, and an honest
statement of whether the HOLD offset is null or finite. **It does not require
the manoeuvre to complete after recovery.**

What is proven for this run:

| claim | status | evidence |
|---|---|---|
| HOLD entered and left | proven | 10.17 s / 10.70 s, phase HOLD -> ACTIVE |
| same identity resumed | proven | trace identity identical; verifier `same_execution_resumed_after_recovery: true` |
| frozen path preserved | proven | one path hash; verifier `path_preserved_during_fault: true` |
| manoeuvre completed | **not proven, and not a requirement** | `completion_feedback` null in every row; verifier `lane_change_completion_oracle.complete: false` |

The verifier PASS for this case is a **fault-recovery** PASS. It explicitly
records `complete: false` in the same summary, so it cannot be read as
"completed after recovery". The four open-lane runs (and case 5, which resumes
and completes at 10.57 s) are the evidence for normal convergence; they are not
evidence for "completes after an execution-phase fault".

Because the original acceptance does not require completion after recovery,
**no additional Webots run is proposed**. If the planner decides that
"recovery then completion" should be part of the acceptance for this case, that
is a scope change and needs a new run — flagged here, not decided.

## F. Limits

* The HOLD window is defined by `lane_change_phase == "HOLD"`; the 53 rows are
  contiguous, and the surrounding ACTIVE rows are what show the entry and exit.
* "Physical displacement" is difference of successive recorded poses; it is not
  an independent odometry measurement.
* `planned_local_path_m` changing every cycle is expected and is not evidence
  of re-planning; the frozen path field is the one that would change if the
  plan were replaced.
