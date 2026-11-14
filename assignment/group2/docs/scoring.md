# Group 2 driving scorecard (waypoint v1)

This is a **team-defined internal benchmark**, not a course marking rubric. It
evaluates the complete navigation → BasicPlanner → BasicController pipeline as
observed, without changing any driving decision. Weights are fixed at 60 points
for module evidence and 40 points for closed-loop Webots performance. Navigation
uses six of the module points; waypoint following, correct turns and arrival use
eight of the closed-loop points. The complete list of metrics, thresholds and
weights is in `group2_autonomy.scoring.RUBRIC` and is included in every report.

For a metric with zero threshold `z`, full threshold `f`, measured value `x`, and
weight `w`, points are `w × clamp((x − z)/(f − z), 0, 1)`. This also works for
error metrics where `f < z`. There is no score optimization or control feedback.

## Evidence and final verdict

Run the existing labelled perception evaluation first, then provide independent
Webots ground-truth summaries and any remaining measured module metrics:

```powershell
python scripts/score_autonomy.py --perception-report results/perception/report.json --runs results/webots/runs.jsonl --measurements results/other_metrics.json --output results/scorecard.json
```

Add `--trace results/webots/drive_01.jsonl --step-ms 10` to derive speed error,
steering-rate, compute-time, lateral-acceleration and jerk measurements from a
Webots trace. Repeat `--trace` for multiple episodes; use the actual Webots basic
step duration. Do not supply the same metric in both a trace, a run summary and
the manual JSON; duplicate evidence is rejected rather than overwritten.

For the fixed PR #11 city-map right turn, add
`--waypoint-case examples/webots_demo/scoring_cases/city_exit_b_right_turn.json`
beside its matching `--trace`. The case has independent world-space entry/exit
checkpoints, a destination stop box, heading checks, and a fixed map reference
path. It derives `checkpoint_pass_rate`, `correct_turn_rate`, `arrival_rate`,
and `lateral_error_p95_m` from the actual ego trajectory. The case must be
frozen before the drive; the planner's `current_route.json` is **not** accepted
as ground truth. Repeat `--waypoint-case` once per trace in matching order for
multiple scenarios. The supplied case assumes the city world starts near
(-301.68, -148.2) m and the requested destination is `EXIT_G_V_B_1_2`.
It is usable after the navigation PR and scoring trace hook are both present
in the tester's branch.

Every submitted measurement has `value` and a non-empty `evidence_source`.
Missing evidence is **pending**, never a pass or a zero: `verified_score` is the
points demonstrated so far, `pending_weight` is the untested portion, and
`final_score` stays `null` until all 100 points and the safety gate are
documented. A completed result passes only with at least 80 points, no
pedestrian or serious collision, and no red-light violation. The raw score and
pass/fail gate are reported separately.

`--measurements` has this shape (use the keys in `RUBRIC`; omit unmeasured keys):

```json
{
  "rubric_version": "group2-waypoint-v1",
  "metrics": {
    "route_validity_rate": {
      "value": 0.91,
      "evidence_source": "results/routes/cases.json"
    },
    "lane_error_p95_m": {
      "value": 0.48,
      "evidence_source": "results/lanes/labelled_geometry.json"
    }
  },
  "safety_events": {
    "pedestrian_collisions": 0,
    "serious_collisions": 0,
    "red_light_violations": 0
  }
}
```

The perception report can automatically supply pedestrian/vehicle F1 and
hazard precision/recall **only if labelled frames exist**. It cannot establish
lane geometry, near-object recall, sign/light-specific F1, distance error, or
physical driving safety from unlabelled video. Generate those metrics from
separately annotated frames or simulator truth, and provide them as measurements.
Keep object matching at IoU ≥ 0.5 and a fixed detector confidence threshold
throughout comparisons. For stop lines, a detection is correct only if it is in
the ego lane and within 1 m of the labelled line. Traffic `unknown` on a known
red/green ground-truth frame counts as a miss. Track continuity requires
ground-truth object identities over time.

The manually supplied module metrics use these fixed definitions. All rates are
between zero and one; calculate per scenario and average scenarios equally.

| Keys | Measurement protocol |
| --- | --- |
| `near_object_recall` | Recall of labelled pedestrians and vehicles within 30 m, using IoU ≥ 0.5. |
| `lane_error_p95_m`, `lane_availability` | Compare predicted centreline with simulator/annotated centreline at 5–20 m ahead. Error is P95 on valid outputs; availability is the fraction of all labelled frames with a valid centreline within 1 m. |
| `drivable_iou` | Intersection-over-union of predicted ego drivable region and labelled region. |
| `distance_median_error_m` | Median absolute range error for matched road users within 30 m. |
| `light_state_f1`, `sign_f1` | Macro F1 over supported true classes; unknown output on a known class is a false negative. |
| `stop_line_f1` | Ego-lane marking within ±1 m is a true positive; extra markings are false positives. |
| `tracking_continuity` | Fraction of consecutive matched ground-truth object observations retaining the same predicted ID. |
| `route_validity_rate` | Fraction of reachable/unreachable destination cases correctly classified, with each returned route following legal directed graph edges. |
| `current_pose_start_rate` | Fraction of mid-route respawn cases whose route starts on the vehicle's current legal road segment and moves forward toward the goal. |
| `waypoint_geometry_rate` | Fraction of returned routes whose waypoint sequence remains on legal drivable geometry, in forward order, without wrong-way jumps. |
| `navigation_bridge_rate` | Fraction of scripted GO, STOP, ARRIVED, invalid-route and off-route steps that pass the expected route or stop request to the existing planner/controller chain. |
| `curve_speed_compliance` | Fraction of known-curvature cases where planned speed obeys the configured lateral-acceleration limit. |
| `hazard_signal_response` | Fraction of injected pedestrian, vehicle, red-light and stop cases where the planned speed or stop request is timely and safe. |
| `lane_change_decision` | Lower of safe-gap acceptance rate and unsafe-gap rejection rate; include front and rear traffic. |
| `lateral_error_p95_m` | P95 distance of actual ego pose from the scenario's fixed reference path. Do not measure against a path regenerated from the current ego pose. |

An unimplemented or untested feature is pending while developing; it cannot be
reported as a final scored capability. Do not turn lack of labels into a high
score. Freeze the metrics, thresholds, scenarios and code revision before the
held-out evaluation.

## Webots truth file

`--runs` is JSONL, one *independently judged* episode per line. A complete run
entry can look like this; the numbers below describe the input format and are
not project results:

```json
{"scenario_id":"left_turn_01","seed":1,"collision_count":0,"pedestrian_collisions":0,"serious_collisions":0,"near_miss_count":0,"distance_m":140,"onroad_distance_m":140,"checkpoints_passed":3,"checkpoints_total":3,"turns_correct":1,"turns_total":1,"arrived":true,"red_light_events":1,"red_light_violations":0,"stop_sign_events":0,"stop_sign_violations":0,"speed_limit_events":1,"speed_limit_violations":0,"lateral_accel_mps2":[0.3,2.1],"longitudinal_jerk_mps3":[0.5,2.4],"cycle_time_ratios":[0.7,0.9],"duration_s":68,"reference_duration_s":60,"program_completed":true}
```

Each present `pedestrian_collisions`, `serious_collisions`, and
`red_light_violations` value must be a non-negative JSON integer in **every**
run. The CLI validates individual runs before adding their counts, so invalid
values cannot cancel out. If any run omits a safety-event field, the safety
gate remains pending.

Ground truth should come from a Webots supervisor, contact sensor, map geometry
or a separately checked annotation. `collision_count` is the count of material
contacts; a near miss means time-to-collision under 1.5 s while closing on a
traffic participant. `onroad_distance_m` and `distance_m` come from the ego
trajectory against the map, not the perceived lane. `arrived` means reaching
the scenario goal within 3 m within the time limit. Checkpoints are specified
in the scenario *before* driving, entered in order within 3 m on the correct
lane and heading; algorithm-generated waypoint density cannot earn extra points.
For a blocked route, stopping safely preserves safety points but does not earn
arrival points. `duration_s/reference_duration_s` compares with a reference
drive that obeys the same traffic rules. `cycle_time_ratios` are measured
pipeline computation time divided by the actual Webots step duration.
If a run did not arrive, its efficiency ratio is at least 2.0; ending early
cannot earn an efficiency bonus.

Exclude normal tyre/road contact from collisions. Count any contact with a
pedestrian as `pedestrian_collisions`; count a contact with another road user at
relative speed above 1 m/s as `serious_collisions`. A red-light violation is
the front bumper crossing the associated stop line while the signal is red.
A stop-sign event is compliant only after speed stays at or below 0.2 m/s for
at least 0.5 s before the line. A speed-limit event is compliant when speed
stays no more than 0.5 m/s above the scenario's limit after a one-second
transition. Specify the relevant line, zone and allowed direction in each
scenario before running the model.

The scorer averages run-level rates equally; runs with no red-light, stop-sign,
speed-limit, turn or checkpoint opportunity are excluded from that specific
rate. At least one applicable event must exist or its metric stays pending.
Use a frozen test set containing straight road, tight and wide left/right
turns, multi-junction routes, hazards, signals, lane changes and blocked paths.
Repeat each scenario with multiple seeds and keep separate development and
held-out sets. Record the exact test set, model version and rubric version.

## Passive trace

Set `ELEC5308_SCORING_TRACE` to a **new** JSONL path before starting the Webots
demo. Each cycle records vehicle state, the selected local path, target speed,
issued control command and pipeline duration. This is observation only. It does
not label collisions, road boundaries or correct turns; those require the
independent truth above. The file is never silently overwritten. If optional
trace writing fails during a run, driving continues and the missing evidence
must be reported. When PR #11 is merged, its advisor/bridge can feed the same
trace and rubric without changing this scorer's control-independent contract.
Speed error is evaluated only after target speed has remained within 0.5 m/s
for at least one second. Lateral acceleration uses ego speed and yaw rate; jerk
uses successive speed samples. Review sparse or irregular timestamps before
accepting these measurements.
