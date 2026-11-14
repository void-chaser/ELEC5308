# Issue #31: what is resolved, what this PR fixes, what is only recorded

Branch `fix/issue31-range-channel-followups` (fork `void-chaser`), cut from
`upstream/main` = `5a901d1`. Evidence: `docs/issue31-evidence/issue31-r1-20261024-a1/`.

## Per item

| # | item | status | where |
|---|---|---|---|
| 1a | adjacent actor 20 m behind, source lane, `parked_proto`, 15.6225 m gap >= 9.4 m | **already resolved**, re-verified | `PHASE0_RESOLVED.md` section 1 |
| 1b | per-class budgets deny 10/120, complete 60/420, fault 30/240 | **already resolved**, re-verified | `PHASE0_RESOLVED.md` section 2 |
| 2 | completion row labelled `completed`; `wait_before_boundary` samples only `denied` | **already resolved**, re-verified | `PHASE0_RESOLVED.md` section 3 |
| 3 | camera channel: 1.13 m lateral compression, +1.94 m median range bias, 7.373 m saturation / 5.59 m floor, YOLO loss below a 1 m gap | **recorded only**, no behaviour change | `docs/known-limitations/range-and-camera-channels.md` section 1 |
| 4 | pitch goes into the trace | **fixed by this PR** (shadow field `imu_pitch_rad`) | `PHASE3_IMU_PITCH.md` |
| 5 | stop line / stop sign distance semantics | **recorded only**, decision moved to a new issue | `NEW_ISSUE_stop_line_semantics.md` |
| 6 | degenerate path made every cluster an obstacle | **fixed by this PR** | `PHASE1_CORRIDOR_FALLBACK.md` |
| (A) | the envelope acts on fail-closed camera detections | **recorded**, diagnostics added so it can be decided; new issue | `NEW_ISSUE_envelope_on_path_only.md`, `PHASE2_OVERLAP_REASON.md` |
| (B) | no closed-loop 8 m/s approach evidence | **recorded only**, new issue | `NEW_ISSUE_straight_high_speed_approach.md` |
| (C) | #22 verifier failure was the 180 s wall clock | **already resolved**, re-verified | `PHASE0_RESOLVED.md` section 4 |

## What actually changed in the code

1. **Degenerate-path corridor (item 6).** A path with fewer than two usable
   points now falls back to a straight corridor along the ego +x axis
   (`fallback_corridor_path`, `corridor_source = "ego_heading_fallback"`) instead
   of marking every cluster in-corridor. The half width is unchanged at
   1.75 + 0.35 m. Both channels use it: the range extractor and
   `_obstacle_overlaps_path` (which still fails closed for missing bounds and for
   anything beyond the fallback horizon). `BasicPlanner` gains
   `degraded_path_speed_cap_mps` (default `None`, i.e. no change); the demo passes
   `DEGRADED_PATH_SPEED_CAP_MPS = 2.0`. An empty path still forces 0 m/s.

2. **Overlap reason (item A's diagnostics, no behaviour change).** Every overlap
   decision now carries one of `corridor_confirmed`, `path_projection`,
   `lane_filter`, `fail_closed_no_bounds`, `fail_closed_short_path`,
   `fail_closed_beyond_path_end`, exposed as
   `last_obstacle_nearest["overlap_reason"]` and
   `last_speed_limit_sources["fail_closed_overlap_count"]`. A parametrised test
   asserts the target speed is bit-identical to a verbatim copy of the pre-#31
   predicate.

3. **IMU pitch in the trace (item 4).** `imu_pitch_rad` is recorded per cycle,
   shadow only (`rg imu_pitch_rad` shows no reader in the planner, the gate, the
   analyzer or the verifier). `VehicleState` is untouched. This is the only reason
   one existing test changed (`test_issue29_completion_label.py`, which enumerates
   the trace fields the builder adds).

## Measurement: the round-3 N2 replay

`phase1_n2_replay.py` replays the N2 trace with the pre-change module loaded from
git (`5a901d1:...` , blob `6795e48`) and with this branch, rebuilding each scan
from the recorded `range_mm`:

| cycles | path points | recorded `emergency_stop` | before: in-corridor | before: `obstacles_mps` | after: in-corridor | after: `obstacles_mps` | `final_target_after` |
|---|---|---|---|---|---|---|---|
| 196 | 0 | 196/196 | 3-5 | 0.0 | 0 | 25.0 | 0.0 |
| 77 | 1 | 77/77 | 4 | 0.0 | 0 | 25.0 | 0.0 |

The before pass matches the recording in **273/273** cycles
(`replay_mismatches_against_recorded = 0`), so the after column is comparable. The
only clusters in those scans sit at lateral 2.53-4.36 m (a car parked in the
adjacent lane); the corridor edge is 2.10 m, so nothing was ever in the ego's
way.

**Consequence: the obstacle channel changes, the vehicle does not.** Every one of
these cycles already recorded `emergency_stop = True`, from downstream of the
planner:

* the 77 one-point cycles are overridden by the navigation bridge's infeasible
  approach stop (`navigation_planner_bridge.py:583`) - the planner's own three
  conditions are all false (`lane_change_hold = False`, `perception_stale =
  False`, `not waypoints` false for one point);
* the 196 zero-point cycles come from `_empty_path()` while navigation is not
  active (`navigation_planner_bridge.py:484`).

So `final_target_after` is 0.0 in 273/273 cycles, 77/77 in the one-point stratum
(`final_target_check.passed = true`). **N2's vehicle behaviour is expected to be
unchanged.** The 2.0 m/s cap only acts on a degenerate-path cycle whose planner
output is not overridden downstream, and no such cycle has been recorded yet.

> Correction: an earlier version of this comment said the ego would creep at
> 2.0 m/s and that N2 should be re-run. That conclusion was wrong; the
> obstacle-channel numbers were not.

## Not changed, on purpose

Stop / hysteresis / missed-frame rules, the envelope formula,
`_range_scan_skip_reason`, the fusion drop conditions, and every lane-change gate
decision. The two regression files
(`tests/unit/test_issue29_range_fusion_hardening.py`, `tests/unit/test_basic_planner.py`)
are byte-identical to `upstream/main`.

## Follow-ups filed as drafts (not opened by this PR)

* `NEW_ISSUE_envelope_on_path_only.md`
* `NEW_ISSUE_straight_high_speed_approach.md`
* `NEW_ISSUE_stop_line_semantics.md`
