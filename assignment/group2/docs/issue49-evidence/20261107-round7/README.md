# Round 7: single-echo safety boundary, visual stop contract, UI smoke

Candidate: `626de28`. **The full 22-run matrix was not re-run**, as requested;
the round-6 matrix at `f71ffe5` stays the regression baseline and is not
relabelled.  Driving this round: 4 directed runs plus 2 UI sessions.

## 1. Single in-lane LiDAR echo: final judgment and rule

The source of the original D8 point was **not determined**.  The pose probe and
repeats show no static world object at the recorded pose, but that does not
prove the point was sensor noise, and the earlier "sensor outlier" wording was
too strong: a partially occluded vehicle can also return a single echo.  The
rule therefore does not decide from the point's width.

Current contract (`junction_policy.py`):

* a conflict needs a **spatially related cluster**: at least two returns linked
  within 0.75 m in the lane frame; two arbitrary points are not a cluster;
* a lane with returns but no cluster is **unknown**
  (`isolated_return_unconfirmed`), never clear, and the echo is reported in
  `isolated_returns`;
* only a **NEW scan** (changed scan timestamp) changes that: a new scan without
  the echo clears the lane; the same echo within 0.75 m on a new scan increments
  a counter, and three consecutive new scans with it make a conflict
  (`isolated_return_persistent`, a real sparse obstruction);
* reused scans add no evidence and do not reset the count or the wait budget;
* coverage below 0.70, a stale scan, or an invalid scan stays unknown;
* a metric camera detection still conflicts, including together with one echo;
* removing the target on a new scan clears the lane.

Tests: `examples/webots_demo/tests/test_issue49_merge_occupancy.py` (12 tests:
single echo unknown and reported, new-scan recovery, three-scan persistence,
reused scan no evidence, unrelated pair not a cluster, related pair conflict,
coverage, stale, camera conflict, camera-only conflict, cluster recovery).

Representative driving: `d8-r7-02` on the normal world reached PARKED in
141.39 s with the new rule active (the historical failure was a single echo;
the rule now makes one echo unknown for at most one scan interval, and a real
persistent echo conflicts).

**Occupant probe re-run failed to launch**: the copied probe world
(`group2_round7_merge_occupant.wbt`, a Solid box in the sibling lane) never
started the controller, so it produced no frames and is not counted.  The
round-6 occupant run (`d8-occupant-02`, a car in the sibling lane, bounded
`merge_wait_timeout`) still applies to the **cluster** branch, which this round
did not change; the new isolated-echo branch is covered by the unit tests, not
by a new world.

## 2. Visual stop distance contract

Measured on `path-contract-01` (candidate `3343b90`, before the contract
change; the same geometry is used by the tests):

| quantity | value |
| --- | --- |
| path first point in the vehicle frame | (7.326, 0.093) m |
| path last point | (22.604, 0.124) m |
| `_road_only_forward_length_m` (first to last) | 15.278 m |
| reference point to path end | 22.604 m |
| reference lead-in to the first point | 7.326 m |

So `usable_m` is **first point to last point**, not reference to end.  The
completed contract is:

    reference budget = usable - margin - max(front_extent - lead_in, 0)

* with a 7.3 m lead-in (larger than the 3.6775 m front extent) nothing changes:
  the accepted `usable - margin` curve and the speed range are preserved;
* with a path that starts at the reference the deficit is 3.6775 m, so the
  body front stops 2 m before the path end instead of crossing it by 1.6775 m;
* the body margin is `max(lead_in + margin - front_extent, margin)`;
* parking/map paths pass zero lead-in and zero front extent, so their declared
  terminal reference-point semantics are untouched;
* no lead-in length is credited as stopping distance, and the front offset is
  never subtracted twice.

Tests: `tests/unit/test_issue49_visual_stop_contract.py` (11 tests).  They use
plain `v*delay + v^2/(2a)` physics and fixed coordinates, not two planner
helpers checking each other: lead-in 0 / 1.6775 / 3 / 7.326 m, the zero-lead-in
case keeps exactly 2 m, the no-rule case crosses by `front_extent - margin`,
the large lead-in leaves the cap unchanged, and a short path yields zero.

**Correction of the round-6 report**: the earlier statement that the code was
"3.68 m more permissive" was wrong, because it ignored the 7.326 m lead-in.
The real defect was the small-lead-in case only, which this round fixes without
changing the accepted cruise.

## 3. Directed driving and vision loss

| run | scene | result |
| --- | --- | --- |
| path-contract-01 | normal north | PARKED, 144.19 s (contract measurement) |
| d8-r7-02 | normal D8 | PARKED, 141.39 s |
| vision-loss-r7-02 | road-only test, real model, injected vision loss at 9.0 s | overall **PASS**, all checks |

`vision-loss-r7-02` (candidate `626de28`, explicit test mode; the normal
launcher strips the injection):

* cruise 4.92 m/s for 5.67 s before the fault; the injection starts at 9.0 s;
* last valid model path end (-1.779, -243.428); last valid observation t=8.99;
* at rest (t=15.6, speed 0) the ego is (-1.774, -262.41), the body front is
  (-1.774, -258.733), and the front-to-end distance along the heading is
  **15.3045 m** (cross 0.006 m) — comfortably above the declared 2 m;
* stop displacement 3.13 m, hold 4.62 s, no restart; the route-end boundary is
  not the limiter (front remaining 60.73 m).

The stop is a real model failure (vision unavailable), not a route-end stop.

## 4. Normal entry and UI smoke

The real launcher environment was used with the real Robot Window page
(`http://localhost:1234/robot_windows/group2_navigation_map/...`) and Edge
through CDP; the GO/STOP buttons and the destination select were clicked, not
written as request files.  The frame trace was enabled for this GUI session so
the display could be compared with the control record.

* Park session: destination D1 `EXIT_G_V_B_1_2`, GO -> PREPARING -> DRIVING
  (three traffic waits) -> PARKING_APPROACH -> PARKING_CONFIRM ->
  PARKING_EXECUTE -> **PARKED**, detail "parked in the declared bay; restart
  requires a simulator reset".
* Display vs control at frame 728 (t=72.8): displayed current 20.1 km/h, target
  21.2 km/h, road limit 50 km/h, limit reason "Vision safety cap"; the control
  record has speed 5.592 m/s (20.13 km/h), final target 5.8778 m/s
  (21.16 km/h), confirmed limit 50 km/h, primary reason `vision_safety_cap`.
  They match.
* STOP session: GO accepted (`ui-1`, at 28.23 s), STOP accepted (`ui-2`,
  `operator_stop`, at 33.20 s), late GO refused (`ui-3`,
  `restart_requires_reset`, at 33.62 s); `stop_latched` true, final speed 0,
  brake 1.0, state STOPPED.

Screenshots and records: `ui-park/`, `ui-stop/`, `ui-park/control_frame.json`,
`ui-stop/control_requests.json`.

## 5. Candidate and artifacts

* source candidate: `626de281bb7d4e7453a02ad8ceb45a72114beeec`;
* normal world: `group2_vision_navigation_b4.wbt`, sha256
  `fb883c50bc45397aaa135982d7643d116435271c34e79f0a8b5341b07d64a084`;
* matcher layout: `traffic_light_positions_vision_navigation.json`, sha256
  `50cfe6afe051d11f05b12bd4e7e660b90bdde47dfb91305ff69cf22ad08854bd`;
* the model, graph, coverage matrix and speed-profile files are the same
  tracked files as the round-6 matrix; their hashes are in each run record and
  in `hashes.json`;
* dynamic speed range this round: target cap 5.88 m/s (21.2 km/h) on the
  measured open road, displayed 20.1/21.2 km/h; the `capped_5` profile is
  still 5.0 m/s.  The front-extent deficit does not change the cap when the
  path lead-in is larger than 3.6775 m, which is the normal case;
* the existing 22-run matrix belongs to candidate `f71ffe5` and was not
  re-run or relabelled.

## 6. Tests and checks

* merge occupancy: 12 passed; visual contract: 11 passed; affected planner,
  road-only and junction tests: 176 passed.
* full pytest at the candidate: **3418 passed, 1 skipped**.
* tracked files: Ruff clean (0 findings); 223 raw findings are all in untracked
  scratch/evidence helpers.
* world meta integrity PASS (13 records), normal world sha unchanged, derive
  check clean, `git diff --check` clean.
* docs: the tracked documentation did not change this round; the evidence
  markdown is not part of the mkdocs nav.  GitHub Ubuntu CI was not triggered
  (no PR, no push before the evidence commit).

## 7. Not done

* the full 22-run matrix was **not** re-run, per the user's instruction; the
  round-6 matrix remains the baseline at `f71ffe5`.
* the straight-lane preference remains deferred; no connector, target, model
  range or high-speed work was added.
* the occupant probe re-run did not launch (probe-world limitation); the
  round-6 occupant evidence is reused for the cluster branch.
* speed: sign state can rise and fall, but the actual speed is still limited by
  the visual safety cap (about 5.9 m/s target, 20-21 km/h displayed here); no
  claim of sign-limited high-speed driving.
