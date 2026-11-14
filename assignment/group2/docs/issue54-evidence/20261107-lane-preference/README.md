# Issue #54 - soft straight-lane preference on the B4 entry

Status: **PASS**. Targeted tests pass, every D1-D11 plan change is explained, one
B4 positive case really drives the planned through lane and ends PARKED, and the
full repository test and lint runs are clean. Round 2 fixed a lateral-shape
defect in the preference and re-verified the result; see *Round 2* below.

## Commits and inputs

| item | value |
| --- | --- |
| baseline commit | `e01e5ed` (main when the work started) |
| first candidate commit | `9f3b812` (branch `feat/issue54-straight-lane-preference`) |
| current candidate commit | `acfdadb` (adds the lateral-shape fix, its regression tests and the round-2 evidence) |
| evidence commit | the branch's second commit, `docs(issue54): lane-preference evidence ...` (tool report fields + this directory; no routing change) |
| graph | `examples/webots_demo/waypoints/group2_city_navigation_waypoints.json` |
| base graph sha256 | `95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb` |
| exit-selection config | `examples/webots_demo/config/junction_exit_selection_v2.json` |
| config sha256 | `c53df4fd037b572fac98692b1f2fd7d9b66669c85505651af2a028da1de0b2e9` (11 released connectors) |
| derived graph sha256 | `2dc9d502c04c9d56b2eed5e6ecbc10b71bbeb750928d0ae96874893fc64954b6` |
| cost model | `vision_route_time_v2`, road cap 5.0 m/s |
| start profile | `vision_default`, pose `(-1.75, -300.0, pi/2)`, lane `G_V_C_1_2:F0` |
| destinations | the eleven `destination_routes.main_exits()` entries (D1-D11) |

The graph is the one the normal demo entry loads: `junction_plan.load_graph(exit_selection=True)`,
i.e. the base graph plus the released exit-selection configuration. The route cost is the
shared physical time model; the lane preference never changes it.

## What the rule does

`vision_road_route.create_vision_road_route(..., lane_preference=True)`, requested by
`DestinationRouter.plan` (the B4 vision-road entry) and forwarded through
`junction_plan.build_plan`. Every other caller keeps the previous default.

1. The existing search still picks the legal, executable, minimum-time route.
2. Only then are the through lanes judged, and only where the route continues straight
   through the next junction. The last lane is never judged (the goal or the parking bay
   fixes it), a lane before a turn is never judged (the maneuver rule already fixes it),
   and the start lane is never judged (ordinary road lane changes are out of scope).
3. Candidates keep the same directed-road corridor, junction sequence, maneuvers and
   final lane; they only re-select connectors from the same legal edge set. A candidate
   is adopted when it prefers strictly more through lanes, adds no lateral reversal to
   any straight run of the route, and stays inside the 1.0 s ETA tolerance.
4. Preferred through lanes: four lanes -> indices 1 and 2; two lanes -> index 1 (the left
   through lane); three lanes -> index 1; wider roads -> the central lanes.

## Round 2: the lateral-shape defect and its fix

The first candidate scored the judged lanes and counted lateral reversals over
the *same* partial list. The judged list deliberately drops the last lane of a
straight run (a turn or the destination fixes it), so a route that walked out to
a middle lane and back inside one straight run looked like one calm move to that
lane. On a straight-corridor fixture with a fixed goal lane:

| route | connectors | ETA | judged lanes | preferred | reversal seen by the old check |
| --- | --- | --- | --- | --- | --- |
| baseline | `J1:C00001 J2:C00005` | 50.00 s | `MID:F0` | 0 | 0 |
| candidate | `J1:C99001 J2:C99002` | 50.06 s (+0.06 s) | `MID:F1` | 1 | 0 - **wrong** |

The old code adopted the candidate. The drive would have been
`W_IN:F0 -> MID:F1 -> E_OUT:F0`: one lateral move out and one back, a zig-zag
that buys a preferred middle lane.

The fix separates the two checks:

- `lane_preference_score` reports only the preference, over the judged lanes it
  may select: `preferred` and `index_changes`.
- `straight_run_lane_sequences` builds every straight run from its entry lane to
  its end lane, including the ends a turn or the goal fixes, and closes a run at
  a turn so the turn's exit lane opens the next run. Lateral direction is
  compared on the normalised lane position, so a lane-count change along the run
  does not invent or hide a move.
- `adds_a_lateral_reversal` compares the runs one by one; a candidate that adds
  a reversal to any corresponding run keeps the baseline.

Nothing else changed: connector legality, the same-corridor constraint, the
1.0 s tolerance, the physical ETA and the B4 entry wiring are untouched.

The regression test `test_a_shift_out_and_back_is_refused_even_though_it_prefers_a_middle_lane`
builds exactly that corridor (two junctions, three three-lane roads, the goal on
`E_OUT:F0`, one extra legal straight at each junction). It failed on the old code
(returned `['J1:C99001', 'J2:C99002']` instead of `['J1:C00001', 'J2:C00005']`)
and passes now: the candidate is reachable, inside the tolerance and preferred,
and the record says `adds_a_lateral_zig_zag`.

## D1-D11 planning before and after

Full record: `lane_preference_compare.json` / `lane_preference_compare.md`.
Round-2 re-run (same script, new directory): `round2/lane_preference_compare.json` /
`round2/lane_preference_compare.md`. Graph, config, connector sequences, lane
sequences, parking entries and physical ETAs are identical to the first run; only D11
changes, to `C00127 -> C00224` at +0.43 s.

| item | value |
| --- | --- |
| destinations planned | 11 |
| routes changed | **D11 only** |
| corridors or maneuver sequences changed | none |
| unapproved connectors selected | none |
| road lane-change edges added | none |
| routes that add a lateral reversal | none (every straight run stays at 0) |
| worst physical ETA increase | +0.43 s |

| D | connectors before | connectors after | length before / after (m) | ETA before / after (s) |
| --- | --- | --- | --- | --- |
| D11 | `G_C2:C00073 G_C3:C00101 G_C4:C00126 G_D4:C00222` | `G_C2:C00073 G_C3:C00101 G_C4:C00127 G_D4:C00224` | 682.0 / 685.2 | 148.16 / 148.59 |

D11 is `EXIT_G_H_4_D_E` (bay `PARK_G_H_4_D_E_L_04`). The only change is the right turn
at `G_C4`: the search took the kerb lane `G_H_4_C_D:F0` of the two-lane road, the
preference takes the left through lane `G_H_4_C_D:F1` and the straight at `G_D4`
(`C00224`) still reaches the one-lane exit and the same bay. The junctions, maneuvers,
goal lane and parking bay are identical.

### The three cases

- **Positive (D11).** Two legal same-corridor connectors exist at `G_C4`
  (`C00126` -> `F0`, `C00127` -> `F1`), both reach the bay, and `F1` is the preferred
  left through lane of the two-lane road. The record shows
  `selected_through_lanes.before = 0`, `after = 1`.
- **Constraint (D7, `EXIT_G_H_2_D_E`).** The right turn at `G_C2` can legally exit into
  the two middle lanes of the four-lane `G_H_2_C_D` (`C00075` -> `F1`, `C00076` -> `F2`),
  but the bay's approach lane is `G_H_2_D_E:F2`, which only the leftmost exit `F3`
  reaches. `blocked_choices` records both refused alternatives with
  `keeps_the_declared_route = false`; the baseline is kept.
- **Fallback (D3, `EXIT_G_V_C_4_5`).** Three consecutive straights with the only
  alternative at `G_C2` (`C00073` -> `F0`) that cannot reach the left bay; no candidate
  keeps the corridor, so the baseline route is returned unchanged.

## ETA tolerance

The candidate is deliberately allowed to be slightly slower than the search optimum,
because the corridor is fixed and only the connector's lateral geometry changes. Over
D1-D11 the measured worst case is **+0.43 s (D11)**, so
`LANE_PREFERENCE_ETA_TOLERANCE_S = 1.0`. The value is a guard, not a weight: it is
never added to `estimated_travel_time_s`, and the reported ETA is always the physical
sum of `RouteCostModel.edge_time_s` over the returned edges (asserted by
`test_the_reported_eta_is_the_physical_time_of_the_chosen_route`).

## Tests

`examples/webots_demo/tests/test_issue54_lane_preference.py` - 16 tests:

- the lane rule for one to six lanes, including both middle lanes of a four-lane road and
  the left through lane of a two-lane road (real B4 lanes);
- the goal lane and a turn lane are not judged; the continuity tie-break picks the lane
  the route already occupies when both middle lanes are suitable;
- the lateral-shape check runs over the whole straight run: `F1 -> F1 -> F1` is calm,
  `F1 -> F2 -> F1` is one reversal, and the run's entry and end lanes are included;
- a lane-count change does not hide a move: the same index on a three-lane and a
  four-lane road are different physical positions, and a run whose count shrinks and
  grows again is one reversal;
- **the counter-example**: on a two-junction straight corridor with a fixed goal lane,
  the candidate `F0 -> F1 -> F0` is legal, reachable, 0.06 s slower (inside the
  tolerance) and preferred, and is still refused as `adds_a_lateral_zig_zag`, so the
  baseline `F0 -> F0 -> F0` is kept;
- the real B4 entry moves D11 onto `G_H_4_C_D:F1` and keeps the bay;
- the parking approach lane (D7) and an upcoming left turn (D10) outrank the preference;
- no legal alternative (D3) and a candidate slower than the tolerance keep the baseline;
- over D1-D11 the preference never changes the corridor, the junction sequence or the
  maneuver sequence, never adds a lane-change edge, and only D11 changes;
- the default (no preference requested) still returns the previous route.

Results are in `checks.md`.

## Webots acceptance run

| item | value |
| --- | --- |
| run id | `issue54-d11-dynamic-p1` |
| scenario | `original_exit_d11_p1` (`EXIT_G_H_4_D_E`, normal GO at 4.0 s) |
| world | `examples/webots_demo/worlds/group2_vision_navigation_b4.wbt` (sha `fb883c50...`) |
| criteria | `examples/webots_demo/scenarios/vision_navigation_main11_dynamic.json` |
| candidate | `9f3b812`, tracked tree clean at launch, unchanged afterwards |
| Webots | R2025a, `--batch --mode=fast`, 10 ms step |
| result | **PASS** (5/5 checks), **PARKED** at 135.89 s, wall 138.8 s, no controller crash |
| connectors actually used | `G_C2:C00073 G_C3:C00101 G_C4:C00127 G_D4:C00224` |
| driven lanes (measured from poses) | `G_V_C_1_2:F0 G_V_C_2_3:F0 G_V_C_3_4:F0 G_H_4_C_D:F1 G_H_4_D_E:F0` |
| exit lane at `G_C4` | `G_H_4_C_D:F1` driven, 362/362 handover frames on that lane; `G_H_4_C_D:F0` never driven |
| parking bay | `PARK_G_H_4_D_E_L_04` |
| lateral deviation when the parking stage starts | **0.024 m** (takeover lateral offset, 0.075 deg heading offset) |
| final state | **PARKED**, phase `PARK_COMPLETE`, 0.0 m/s, no restart |

Files: `run-d11-dynamic-p1/` holds the run record, result, acceptance analysis and the
pose-measured `lane_coverage.json`. The 148 MB `frames.jsonl` stays next to the run
(`_issue54-scratch/run-d11-dynamic-p1/frames.jsonl`) and is not committed.

**The run belongs to commit `9f3b812`**, not to `af0cac2`: the run record's
`candidate_commit` and file hashes were taken then. It still describes this route,
because the round-2 fix does not change D11's decision: on the current checkout D11
plans the same connectors (`G_C2:C00073 G_C3:C00101 G_C4:C00127 G_D4:C00224`), the
same lane sequence, the same parking approach lane `G_H_4_D_E:F0`, the same route
length 685.2 m and the same physical ETA 148.59 s (see the round-2 comparison, which is
identical to the round-1 one), and nothing outside the planner reads the
`lane_preference` record at run time.

Why the b4 world rather than the promoted `group2_city_demo.wbt`: see *Limits*.

## Reproduce

```powershell
# planning comparison (no Webots)
python examples/webots_demo/tools/compare_lane_preference.py --out docs/issue54-evidence/20261107-lane-preference

# targeted tests
python -m pytest examples/webots_demo/tests/test_issue54_lane_preference.py -q

# one acceptance run (fresh output directory, clean tracked tree)
python examples/webots_demo/tools/run_vision_navigation_acceptance.py ^
  --scenario original_exit_d11_p1 --run-id issue54-d11-dynamic-p1 ^
  --output <fresh dir> ^
  --world examples/webots_demo/worlds/group2_vision_navigation_b4.wbt ^
  --criteria examples/webots_demo/scenarios/vision_navigation_main11_dynamic.json
python examples/webots_demo/tools/analyze_vision_navigation_run.py --run-dir <fresh dir> ^
  --criteria examples/webots_demo/scenarios/vision_navigation_main11_dynamic.json ^
  --out <fresh dir>/analysis.json --out-md <fresh dir>/analysis.md
```

## Limits and open points

- **No four-lane route change exists on D1-D11.** On every demo route the only reachable
  four-lane exit that sits in the two middle lanes is also the only exit that can reach
  the downstream turn or bay, so the preference has nothing to choose. The four-lane rule
  is therefore proven by rule tests on the real B4 lanes, not by a changed demo route.
- **The start lane of the demo cannot be preferred.** The vehicle starts in lane
  `G_V_C_1_2:F0`, the lane next to the centreline, of the two-lane road; the left
  through lane `F1` has no legal connector reachable from `F0` without an ordinary
  road lane change, which this round excludes.
- **The promoted native world is not usable by the batch acceptance harness.**
  `group2_city_demo.wbt` has no `.meta.json`, so `run_vision_navigation_acceptance.py`
  cannot read its start profile or matcher layout. The run above uses
  `group2_vision_navigation_b4.wbt`, which is the same scene, start pose, layout and
  graph; the promoted world differs from it only by the extra `demo` controller
  argument, whose effect (`vision_default`, dynamic speed, demo layout, four channels) is
  covered by `test_native_demo_entry.py`. Adding a meta for the promoted world would
  close this gap and is deliberately left out of this issue.
- **One criteria file is stale.** `vision_navigation_main11_formal.json` declares only
  three channels and fails `entry_and_channels` on the dynamic start profile; the run
  used `vision_navigation_main11_dynamic.json`, which declares the same b4 world and the
  speed-sign channel.
