## Round 8 (2026-11-05): frozen-criteria verification of the first three items

Candidate code: `2962851` (clean tracked tree at every launch). Documentation/evidence commit:
`721e9d0`. Criteria: `road_only_closed_loop_tolerances/v2`, SHA-256
`74BBE528811B9EFF4E03C481F82887CB118ACDE6B0FAC566B10A5A042441AD0`. The criteria file is committed
with the candidate; each run record stores its hash and the candidate commit before Webots starts.
The `written_before_any_run_result` boolean is not used as the proof of order.

| run | result | measurement |
| --- | --- | --- |
| run-centre-confirm | PASS | cruise 4.501-4.920 m/s for 16.25 s; boundary entry 19.58 s / front 11.8104 m / throttle 0.0367 / brake 0; first actual brake 19.64 s / 0.0024; target zero 1.9993 m; rest 1.9468 m; hold 6.67 s; heading 0.332 deg; lateral 0.133 m |
| run-offset-left (+0.5 m) | FAIL | entry 8.57 s, 0.1 m window 3.92 s, then 0.1249 m for 708 cycles; model/map 0.1694 m; heading 1.042 deg |
| run-offset-right (-0.5 m) | FAIL | entry 5.40 s, window 1.97 s (<3.0 s), then 0.1798 m; model/map 0.1477 m; heading 1.723 deg |
| run-vision-loss | PASS | injection 9.00 s at 4.92 m/s / front 63.8678 m; planner target 2.0 m/s; boundary never limiting; stop displacement 3.13 m (reference point); rest 14.80 s; hold 3.82 s; perception age <=0.09 s; front 15.30 m before the last valid path end |

**Offset result.** The initial pose was changed in the world, not the model centreline: with lane
heading +90 deg, vehicle left is world -x, so +0.5 m is x = -2.25 m and -0.5 m is x = -1.25 m. Both
sides fail. The right run fails the frozen sustained window outright (1.97 s < 3.0 s); both runs
leave the same 0.1 m band after their window and settle 0.12-0.18 m from the map centre. The
controller follows the model centreline, but the model centreline is 0.05-0.17 m from the map centre
and the centred run already settles 0.133 m from it. The right correction is stronger and
under-damped because the model estimates the right offset more accurately than the symmetric left
offset. Heading stays below 2 deg in every run, so this is not a pose-clock or heading bug. No
threshold was changed and no controller gain was retuned after seeing the result.

**Vision-loss result.** The injector is default-off and requires the authorised road-only mode. It
replaces only the lane result with an explicit unavailable one at the perception-consumer boundary
and preserves the observation timestamp; it never writes a target or a brake. The planner's own
vision-loss branch produced the path and target. The 2.0 m/s target is the existing
`DEGRADED_PATH_SPEED_CAP_MPS` for the empty path (the vision curve was about 5.95 m/s and the
deceleration limit 4.47 m/s, both higher), not an injected zero. No `test_end_*` reason or
boundary-limited cycle occurred; no map or straight-line fallback was used.

**Corrections to round 7.** (1) The controller hash `C7F46...` was captured from an uncommitted
working tree at 04:21:34 before the round-7 changes were committed; the exact text is in no git
object and cannot be recovered, and the old hash is not rewritten. (2) Boundary entry and actual
braking are separate: t = 19.58 s / front 11.8104 m / brake 0 is the boundary lowering the target;
first braking is t = 19.64 s / brake 0.0024. (3) The 5.0 m/s crossing is 11.833333 m, not 11.5448 m
(that is the 4.92 m/s crossing); the old "11.8104 <= 11.55, PASS" claim was arithmetically wrong.
(4) 1.90 m is a subsequent confirmation bound derived from the 1.9468 m exploration rest, not a
pre-registered standard, and it does not mean the vehicle always keeps 2.0 m.

**Checks.** `pytest` (full suite): 2946 passed. Every changed file passes `ruff check`. The tracked
project scope still has 6 pre-existing findings in the untouched
`examples/webots_demo/tests/test_shortest_invalid_vs_longer_valid.py`, and repo-wide `ruff check .`
also sees 760 pre-existing findings in untracked `runs/` and evidence scratch directories.

**Stage verdict.** The centred start / test-end stop confirmation and the explicit visual-loss stop
pass. Small-offset convergence fails. The first three items are therefore **not** all accepted;
Issue #49 stays OPEN. Items 4 and 5 (junction approach/traverse/reacquire, visual handover,
obstacles, traffic lights, parking, full city graph) have **not** been started.

Evidence and commands: `docs/issue49-evidence/20261105-verification/RESULTS.md`,
`CORRECTION_round7.md`, and the four `run-*` directories (run records, raw frames, analysis.json,
analysis.md). Analyzer: `examples/webots_demo/tools/analyze_road_only_run.py`.
