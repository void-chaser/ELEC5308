# Issue #47 evidence: one signal group, multiple physical heads

## Baseline and scope

- Baseline: upstream/main and main at cc1778f (verified before the branch).
- Branch: fix/issue47-multi-head-traffic-signals.
- Worktree: D:\Projects\ELEC5308_Assignment2\_issue47-multi-head.
- Scope: physical signal-head map ownership, matcher association, and the
  red-latch release on a sibling head of the same logical signal. This branch
  does not include #49 road-offset, vision-path or junction-handoff changes.
- The production Webots world, waypoint graph, lane-change policy and their
  CRLF hash chain are unchanged.
- Start commit for the same-frame round: d4cb843. Candidate: bce757a
  (6e6cba3 frame-idempotent fix, bce757a diagnostic trace). No layout, world
  or planner change was made in this round.

## Verified root cause

The world has 54 physical GRID_SIGNAL heads on 36 logical approaches, but
traffic_light_positions.json had one position per approach. For TL_D2_W the two
physical heads are:

- TL_D2_W at (127.962, -135.2573), on the left sidewalk and outside the camera
  frame at the issue stop pose;
- TL_D2_W(1) at (127.962, -149.897), on the road centreline and directly in view
  at the stop pose.

The matcher could only project the mapped head. At the issue stop pose the
visible secondary head therefore matched no map lamp, and the verified red
latch on 1026 could never receive a same-signal green. The earlier
traffic_light_positions.json values were also several metres away from every
committed world head, so the map geometry was not merely missing the duplicate;
it was stale. The layout is now derived from the committed world.

## Physical-head inventory

The tool examples/webots_demo/tools/extract_traffic_light_layout.py parses both
production worlds and verifies the checked-in layout. It reports:

- 36 logical signals;
- 54 physical heads;
- 18 extra heads on 17 approaches.

Approaches with more than one physical head (X, Y metres from the world node
translation):

| Junction | Signal | Arm | Physical heads |
| --- | --- | --- | --- |
| G_B2 | TL_B2_E | E | TL_B2_E (-127.962, -160.948)<br>TL_B2_E(1) (-127.962, -149.968) |
| G_B3 | TL_B3_N | N | TL_B3_N (-139.052, 22.038)<br>TL_B3_N(1) (-149.992, 22.038) |
| G_B3 | TL_B3_W | W | TL_B3_W (-172.038, 11.170)<br>TL_B3_W(1) (-172.038, 0.060) |
| G_B4 | TL_B4_S | S | TL_B4_S (-161.243, 127.962)<br>TL_B4_S(1) (-150.063, 127.962) |
| G_B4 | TL_B4_E | E | TL_B4_E (-127.962, 138.830)<br>TL_B4_E(1) (-127.962, 150.000) |
| G_C2 | TL_C2_N | N | TL_C2_N (11.243, -127.962)<br>TL_C2_N(1) (0.013, -127.962) |
| G_C2 | TL_C2_W | W | TL_C2_W (-22.038, -138.830)<br>TL_C2_W(1) (-22.038, -149.930) |
| G_C2 | TL_C2_E | E | TL_C2_E (22.038, -164.448)<br>TL_C2_E(1) (22.038, -149.958) |
| G_C3 | TL_C3_S | S | TL_C3_S (-10.948, -22.038)<br>TL_C3_S(1) (-10.948, -22.038)<br>TL_C3_S(2) (-0.088, -22.038) |
| G_C3 | TL_C3_N | N | TL_C3_N (14.448, 22.038)<br>TL_C3_N(1) (0.008, 22.038) |
| G_C4 | TL_C4_S | S | TL_C4_S (-14.448, 127.962)<br>TL_C4_S(1) (-0.108, 127.962) |
| G_C4 | TL_C4_W | W | TL_C4_W (-22.038, 161.170)<br>TL_C4_W(1) (-22.038, 150.070) |
| G_D2 | TL_D2_N | N | TL_D2_N (164.448, -127.962)<br>TL_D2_N(1) (150.028, -127.962) |
| G_D2 | TL_D2_W | W | TL_D2_W (127.962, -135.257)<br>TL_D2_W(1) (127.962, -149.897) |
| G_D3 | TL_D3_S | S | TL_D3_S (135.552, -22.038)<br>TL_D3_S(1) (149.942, -22.038) |
| G_D3 | TL_D3_N | N | TL_D3_N (160.948, 22.038)<br>TL_D3_N(1) (149.998, 22.038) |
| G_D4 | TL_D4_S | S | TL_D4_S (139.052, 127.962)<br>TL_D4_S(1) (149.962, 127.962) |

TL_C3_S has a coincident duplicated Webots node; it is retained as a physical
head and does not create a second logical signal.

## Identity model

- Logical site: one signals row, stable ID 1000 + index in layout order. Adding
  a head never changes this order or another approach's ID. TL_D2_W remains 1026.
- Physical head: heads[].head_id, equal to the world node name suffix
  (TL_D2_W, TL_D2_W(1)). node_name is the full Webots node name.
- Camera tracking ID: only a transient detector identity. It is never used as a
  map identity and is never allowed to migrate calibration between heads.
- position is the primary head and must equal heads[0].position. A layout
  without heads remains valid as a legacy single-head layout.
- TrafficCondition.signal_head_id is a backward-compatible optional field
  (default None). The matcher fills it on a matched condition with the physical
  head ID; the planner does not use it and keeps signal_track_id as the logical
  signal identity. Legacy/synthetic producers can omit it.

## Configuration source

The layout is generated from the committed world, not hand-written:

    python examples/webots_demo/tools/extract_traffic_light_layout.py
    python examples/webots_demo/tools/extract_traffic_light_layout.py --write

The check mode fails if either production world and the layout disagree, if a
logical signal has no world head, if a world head has no logical signal, or if
position is not the primary head. The regression test
tests/unit/test_issue47_multi_head_signals.py runs the same check.

## Regression evidence

Run from the branch worktree with the project interpreter:

    set PYTHONPATH=<worktree>\src;<worktree>
    python -m pytest tests/unit/test_issue47_frame_idempotency.py -q
    python -m pytest tests/unit/test_issue47_multi_head_signals.py -q
    python -m pytest -q
    python -m ruff check .

The explicit PYTHONPATH is required in this environment: the editable
install points at a different worktree, so an unqualified pytest run imports
that worktree's planner and fails on unrelated schema differences. The
project interpreter is C:/Users/ziyan/miniforge3/envs/elec5308/python.exe.

On the final code candidate dbf7105 the dedicated file has 64 passing tests,
the full repository suite has 2857 passing tests, and Ruff passes. The tests use
the real CityTrafficLightMatcher and public BasicPlanner.plan() and cover:

1. D2 primary red, then only the secondary head green at the issue stop pose.
2. Red on either head latches the same logical signal and stop line.
3. A secondary head green on another approach cannot release D2.
4. Two visible heads of one signal share one logical ID; same-site candidate
   count is not cross-site ambiguity.
5. A fresh same-signal red/green conflict keeps the latch.
6. An expired red record does not permanently block a later sibling green.
7. Tracker-ID reuse does not inherit the previous head's calibration or group.
8. Low confidence, stale, missing-camera and cross-lamp geometry cannot release.
9. Adding heads does not renumber logical IDs or stop lines.
10. A green release leaves an independent STOP sign active.
11. Legacy single-head layouts and the non-navigation matcher path still work.
12. Low-confidence green at 2.5 s, 45.9 s, 46.0 s, 46.2 s and 60 s never
    authorizes release; 0.29 stays blocked while 0.30 and 0.90 release.
13. Low-confidence green cannot contradict a verified red or accumulate
    competing/mapped-head votes; a low-confidence same-head green cannot
    disprove a red.
14. Verified and ambiguous same-distance red observations are order
    independent; every permutation of verified/ambiguous/identityless keeps
    the verified identity.
15. The a9 t=4.0 shape keeps 1026 in both orders; ambiguous candidates never
    become verified; conflicting verified identities clear identity; a moved
    anchor does not inherit the old identity; a distant red does not replace
    a nearer anchor identity.
16. Green release leaves an independent no-entry restriction active as well
    as the STOP-sign case.

The key D2 test is run twice: once with the real multi-head layout (release) and
once with the same layout reduced to the primary head (no release). The second
run is the discriminating check that the regression would fail on the old map.
The same green-gate and red-order tests were run against 013f8ab: the 46.2 s
and 60 s low-confidence cases, the low-confidence contradiction case, the
same-distance order case and the a9-shaped case fail there (5 failures).

At bce757a the new frame-idempotency file adds 14 tests, so the two issue47
files contain 78 passing tests; the full repository suite has 2871 passing
tests. The new round is described below.

## Webots acceptance (round dbf7105)

The Webots runs are kept outside the repository so that the run does not modify
tracked source. Each run records a meta.json with the world/layout/controller
hashes, the interpreter and the exact environment, plus telemetry and the route
accepted by the navigation advisor.

The candidate for this round is dbf7105. The runs a3, a5, a8 and a9 were
made at b5ea186 and are retained as the previous round's history; the new a18
and a19 runs were made at dbf7105. Each run reported a clean tracked tree, the
source world SHA-256
0d0abc9255e97af95217330c2698a9f9807b8c6a9cc6d15402823ca2816dc3a5 and the
fallbacks GROUP2_SIM_TIMED_GREEN_FALLBACK=0 and
GROUP2_SIM_LEFT_TURN_SIGNAL_EXEMPT=0. Webots R2025a was launched with the
project interpreter at C:/Users/ziyan/miniforge3/envs/elec5308/python.exe. The
per-step trace records the planner target and speed sources, red-latch state,
release record, and each TrafficCondition's state, track ID, physical head ID,
map verification and freshness. Compact extracted evidence is in
webots-summary.json; full traces stay in the run directories outside the
repository because of their size.

Full eastbound route (EXIT_G_H_2_D_E, default world start, 120 s simulated):

- a19 at dbf7105: B2 released at 21.5 s (1002, TL_B2_W); C2 released at
  35.5 s (1014, secondary TL_C2_W(1)); D2 released at 49.6 s (1026, both
  TL_D2_W(1) and TL_D2_W visible). The vehicle reached the east destination
  at 120.25 s, x=236.13 m, y=-137.79 m, with no long stop before the exit and
  no release of a different signal.
- a3 at b5ea186 (previous round): B2 released at 11.6 s and 21.5 s; C2
  released at 35.5 s from TL_C2_W(1); D2 released at 49.5 s from TL_D2_W.
  It reached the east destination at about 81.9 s.
- a5 at b5ea186 was stopped after 73.5 s for the next experiment, so it is a
  partial run; it still showed B2 at 35.9 s, C2 at 49.5 s and D2 at 63.6 s.

Fully stopped D2 and secondary-head release (a18 at dbf7105):

- The ego starts at x=100 m in the ego lane (y=-148.2 m) and the route is held
  until 9.5 s so D2 is approached on RED. At 0.3 s both physical heads are
  observed RED and map-verified: TL_D2_W confidence 0.795 and TL_D2_W(1)
  confidence 0.778. This is recorded as both heads visible, not as
  primary-only.
- The planner's verified identity on logical signal 1026 is established by
  12.3 s as the car approaches (first_verified_latch in the summary).
- The vehicle stops at x=110.945 m, y=-148.247 m from 18.61 s to 21.59 s
  before release: 2.98 s at <=0.05 m/s (max 0.049 m/s). During those 299
  pre-release stop frames the planner identity is 1026 and map_verified=True
  in all 299 frames.
- At that stop pose the primary TL_D2_W projects about -313 px (outside the
  left of the 1280-wide frame) and the secondary TL_D2_W(1) projects about
  766 px. The release frame has only the secondary GREEN observation:
  TL_D2_W(1), track 1026, map_verified=True, confidence 0.818.
- Release at 21.6 s: map_verified_same_signal_green, signal 1026, cached
  remaining 2.96 m. Target speed becomes 6.646 m/s and the vehicle moves,
  turns south at D2 and reaches the south destination. This satisfies the
  required full-stop sequence: red evidence including the primary head,
  2.98 s at <=0.05 m/s, identity 1026/map_verified throughout, primary out of
  view, only secondary green, map-verified release, and resumed motion.

Corrected a9 root cause

The previous report blamed the a9 identity loss on the lane change. The raw
a9 trace shows the actual reproduced mechanism is order-dependent red
identity binding at t=4.0 s:

- t=3.9 s: conditions are [verified 1026, ambiguous candidate 1026] at the
  same distance 76.44 m; identity remains 1026.
- t=4.0 s: conditions are [ambiguous candidate 1026, verified 1026] at the
  same distance 75.72 m; the old min-by-distance-error code takes the first
  item on the tie and clears identity to None.
- t=4.1 s: verified first again; identity returns to 1026.
- t=4.2 s: ambiguous first again; identity becomes None again.

The lane change may move the stop anchor later, but it is not required to
explain the t=4.0 s drop. The old a9 run is kept unchanged as raw evidence.
Its final release remains the conservative identityless path; it is not
presented as map-verified. The new deterministic binding fixes both orders,
and a18 is the new fully stopped map-verified run.

Green authorization gate

The old matcher applied MIN_GREEN_AUTHORIZATION_CONFIDENCE only inside the
branch where the 45 s red-history cache still existed. After expiry a
low-confidence green entered ordinary matching, acquired a map identity and
released the planner latch. The gate now lives in _green_authorized and is
applied at the common matching entrance and to the red-contradiction,
competing-green and paired-green auxiliary paths. The threshold remains 0.3;
freshness is required; low-confidence greens cannot map, vote, contradict a
verified red, or release. Tests cover 2.5 s, 45.9 s, 46.0 s, 46.2 s and 60 s,
both heads, 0.29/0.30/0.90 confidence, stale frames, auxiliary paths and legal
high-confidence recovery. The same tests fail on 013f8ab at 46.2 s and later.

Deterministic red identity binding

The old planner selected the minimum distance error and let list order break
ties, so an ambiguous candidate could erase a verified identity. The new
binding is deterministic at the current anchor: verified identities beat
ambiguous candidates in either order; candidate_id remains only a hint; a
previous verified identity survives ambiguous or untracked copies at the same
anchor; conflicting verified identities clear the identity; a moved anchor
does not inherit the old identity; and track-only identities keep the existing
same-track plus distance release semantics. Tests cover both orders, all
permutations of verified/ambiguous/identityless observations, the a9 t=4.0
shape, small within-tolerance distance differences, conflicting verified
signals, closer anchors, distant reds and green release with an independent
no-entry restriction. The order tests fail on 013f8ab.

No run released a red from a different signal. The a18/a19 release records
name only the latched signal (1026, plus 1002 and 1014 on the full route); no
cross-approach green appears as a release event. The simulator clock was not
used for driving permission; it was only inspected in diagnostics.

## Same-frame confirmation reset (round bce757a)

The demo queries the matcher for log evidence about every 1.5 s while a RED
latch is near the stop line. That query called matching_site_detail(), the
control-path association function. All five GREEN confirmation counters used
a "frame.timestamp <= last_time" branch, so a second access at the same
timestamp reset the count to one. Two detector trackers on one physical lamp
share the (site_id, head_id) counter and reset each other every frame. The
learned YELLOW pair counter had the opposite bug: it incremented on every
apply() call, so one frame could satisfy its two-frame gate.

Reproduced at d4cb843 with the real matcher and the public BasicPlanner (D2,
logical 1026, secondary head TL_D2_W(1)):

- A post-apply matching_site_detail() call on every frame kept the mapped-head
  count at 1 with first_time equal to the current timestamp; no release in six
  frames. Without the query the third fresh frame released.
- Two trackers (800/801) on the same physical head, one jittered detection
  each, also kept the count at 1 and never released.
- The same-track path (_visual_green_votes, red track 296, then green 296)
  behaved the same way: 1,1,1,... with diagnostics instead of 1,2,3.
- Three apply() calls at one yellow timestamp took _paired_approach_heads from
  1 to 3 at x=95 near D2, so one frame met the count >= 2 learned-pair gate.

The fix in traffic_light_map.py is deliberately local:

- _advance_confirmation() is now the only counter update for same-track green,
  mapped sibling head, learned pair, paired green and competing green:
  equal timestamp and identity returns the record unchanged; a changed
  identity, a rewound clock or a gap beyond that counter's window starts a new
  episode at one; a genuinely new frame inside the window increments by one.
- matching_site_detail(..., record=True) remains the control path and is
  idempotent for one frame. matching_site_detail(..., record=False), exposed as
  diagnose(), never writes state. The demo diagnostic now calls diagnose().
- control_state_snapshot() and green_confirmation_state() return copies. The
  scoring trace records green_confirmation each step and the last diagnostic's
  sim time, frame and whether the control-state snapshot was unchanged.
- Rewind is detected from an explicit _latest_frame_time in addition to the
  red-site check. Repeated apply() of one frame clears nothing.
- Nothing was weakened: still at least three frames, 0.10 s minimum span,
  0.30/0.40/0.50/0.65 s freshness windows, confidence 0.30, same-track
  authentication, freshness, cross-approach veto and fresh-RED conflict veto.

Regression file tests/unit/test_issue47_frame_idempotency.py (14 tests, real
matcher and BasicPlanner.plan()):

1. Diagnostic after every apply matches the undiagnosed sequence frame by
   frame: state, logical ID, map verification, count, first_time, latch and
   release record are identical.
2. Repeated apply() of one frame is one confirmation; only new timestamps
   advance it.
3. Repeated apply() does not inflate the learned YELLOW pair count.
4. Two trackers on one physical head provide one confirmation per frame, in
   either input order, and release on the third fresh frame.
5. The same-track GREEN confirmation survives three diagnostic queries after
   each apply and releases on the third fresh frame.
6. Two physical heads keep separate counters: two confirmations per frame
   cannot look like four and release one frame early.
7. A rewound clock clears the vote store; old counts cannot be borrowed, and a
   fresh RED plus three genuinely new GREEN frames are required.
8. A 0.6 s observation gap restarts the sibling counter at one.
9. A new matcher starts with no inherited votes or red history.
10. A repeated same-frame same-signal RED/GREEN conflict never releases and
    creates no GREEN vote; after the 1.25 s conflict window three fresh frames
    release.
11. diagnose() and both snapshots are read-only for votes, red history,
    physical identity, planner latch, release record and speed sources.
12. The snapshot returns copies, not live control records.
13. All five counters share the same advancement rule, including commit=False
    preview and identity change.
14. The existing low-confidence, freshness, cross-approach and independent STOP
    behaviour is unchanged (covered by the 64 dedicated and integration tests).

Discrimination against the old code:

- At d4cb843 these selected new tests fail: diagnostic-after-apply,
  pair-inflation, two-trackers in both orders, same-track-with-diagnostics and
  the restarted snapshot (the last because the read-only API is new).
  Two-head separation, gap, rewind and conflict tests pass there as guards.
- With the fixed code but the old same-timestamp reset restored, four tests
  fail again: diagnostic-after-apply, two-trackers in both orders and the
  same-track diagnostic sequence.
- At bce757a the file passes 14/14, the two issue47 files pass 78/78 and the
  full suite passes 2871/2871.

Local checks at bce757a (clean tracked tree):

    python -m pytest tests/unit/test_issue47_frame_idempotency.py -q  # 14 passed
    python -m pytest -q                                              # 2871 passed
    python -m ruff check .                                           # clean
    git diff --check                                                 # clean
    python examples/webots_demo/tools/extract_traffic_light_layout.py
        # OK: 36 logical signals, 54 physical heads, 18 extra heads

Docs: mkdocs build with the existing ci27-docs-env (mkdocs 1.6.1) succeeded.
The only message is the existing mkdocstrings "Black or Ruff" formatting hint.

## Webots acceptance (round bce757a)

Shared environment: Webots R2025a, controller python
C:/Users/ziyan/miniforge3/envs/elec5308/python.exe, clean tracked tree at
bce757a, GROUP2_SIM_TIMED_GREEN_FALLBACK=0,
GROUP2_SIM_LEFT_TURN_SIGNAL_EXEMPT=0, GROUP2_TRAFFIC_DEBUG=1. Hashes:

- world source 0d0abc9255e97af95217330c2698a9f9807b8c6a9cc6d15402823ca2816dc3a5;
- matcher 4a8f7bd141ac3825bc672f8aad0dcbc6ad3c3082e63e4837612826e9940a65b9;
- group2_demo fd1df96269eb7cf36f5e3ed72f075824703889aa43123b1ba26020c132d2141a;
- planner 23210ab76f04946db333caaf0fe9ed5555ae2f12678f117a267f189e18c86246;
- layout cc3f4a8dc6d4d679a1d067735053212d6e856789737ed1ce428724ed5c71757e;
- traffic-light config 0dd1f8e3805bddfc1299e68e35843e7ab53d8182bfd6b9c4651fa4bde6a547c7;
- regression file c5ad82b8909aa74cd5cf4102fa7a3a82ac79b3288aa3ba30683e1d9f87dfc863.

Camera and perception: the ego camera is a 1280x720 perspective camera with
fieldOfView 1.0 rad; camera_info is derived from the world node by
camera_geometry.py. Object detection uses GROUP2_OBJECT_IMAGE_SIZE=1280 (the
unchanged default). The runs use the production navigation wiring;
LANE_CHANGE_TEST_MODE and the other test switches are absent, and both
simulation green/turn bypasses are 0.

The yolo26n.pt weight remains unavailable exactly as in a18/a19 (the harness
prints "unavailable: FileNotFoundError"); the traffic-light path and its
weights are unchanged, so this is not a new gap. The runs were made serially
and no other Webots or #49 run was active; no runtime.ini or other task's
scene was touched. The per-run harness copies live outside the repository
(_issue47-webots-tools-a20 and -a21); the repository harness was not modified.

### a20: D2 full stop with the diagnostic enabled

Start 100.0, -148.2, heading 0.0; route held until 9.5 s; destination
EXIT_G_V_D_1_2; 60 s simulated; 6029 samples.

- 0.3 s: both heads RED and map-verified, TL_D2_W confidence 0.795 and
  TL_D2_W(1) confidence 0.778.
- First verified latch: 12.3 s, logical 1026, map_verified True.
- Full stop before release: 18.29 s to 21.48 s at x=110.945, y=-148.247;
  320 frames at or below 0.05 m/s, max 0.0479 m/s; all 320 carry 1026 with
  map_verified True. Primary TL_D2_W is last seen at 11.2 s, so it is out of
  view at the stop.
- Release 21.5 s: only the secondary GREEN TL_D2_W(1), track 1026,
  map_verified True, confidence 0.820, reason map_verified_same_signal_green,
  cached remaining 2.96 m; target speed 6.646 m/s; the vehicle moves, turns
  south and reaches EXIT_G_V_D_1_2 at (162.215, -236.125).
- Diagnostic: 7 queries (12.4, 13.9, 15.4, 16.9, 18.4, 19.9, 21.4 s), all
  recorded read_only=true. The 21.4 s query fell between the second and third
  GREEN confirmation frames; the same-track counter still went 1 (21.3) ->
  2 (21.4) -> 3 (21.5) and released. With the old reset this query would have
  set the count back to 1.

This reproduces the required D2 sequence at the new candidate, now with the
diagnostic enabled and with the confirmation counters in the trace.

### a21: north-south entry with a legal left turn

Start 162.25, -60.0, heading -pi/2 on lane G_V_D_2_3:B3 (the left-turn lane);
destination EXIT_G_H_2_D_E; 60 s simulated; 6029 samples. The route is the
existing navigation route, not a hand-made path:

- start G_V_D_2_3:B3:00012 -> goal PARK_G_H_2_D_E_L_04:016; 67 waypoints,
  20.15 s estimated; 39 follow, 11 left and 16 park edges; every left edge is
  from lane G_V_D_2_3:B3 to G_H_2_D_E:F2; one maneuver entry lane checked;
  no lane-change edge was used.
- The entry is TL_D2_N, logical 1025, with two physical heads. TL_D2_N was
  observed in 154 frames (all map-verified, track 1025) and TL_D2_N(1) in 37
  frames (all map-verified, track 1025); both map to the one logical signal.
- RED/YELLOW latch: 5.3 s to 14.49 s, logical 1025, map_verified True.
- Approach: the vehicle decelerated to 0.0582 m/s at 14.5 s, 426 frames at or
  below 0.3 m/s, but 0 frames at or below 0.05 m/s. The phase turned GREEN at
  the same frame, so this is a near-stop, not a full standstill. It must not be
  cited as a red-light full-stop release.
- Release 14.5 s: GREEN TL_D2_N, track 1025, map_verified True, confidence
  0.869, reason map_verified_same_signal_green, cached remaining 2.96 m. The
  14.4 s diagnostic query was read_only=true and the same-track counter still
  went 1 (14.3) -> 2 (14.4) -> 3 (14.5).
- The stop/near-stop pose is y=-110.939, 6.6 m before the TL_D2_N stop line at
  y=-117.58 (the vehicle front is about 4 m before the line).
- Left turn: heading goes from -1.571 rad to below 0.05 rad at 22.47 s and to
  0.054 rad by 24 s; x rises from 162 to 236. The destination is reached at
  (236.128, -137.785), heading 0.104 rad, speed 0.
- After the turn: 3529 frames at an east heading, 0 latched frames and 0 release
  events. The old signal 1025 does not re-latch or create a permanent stop.
- Cross-direction GREEN did not release the latch in this run; the module tests
  also keep the cross-approach veto and the fresh-RED conflict veto.

The reported a21 run is the north-south applicability check. It answers the
identity, entry, red-latch, green-release and left-turn questions, but it does
not answer "full standstill at a red light" for this approach.

### Tuning attempts a22-a25 (not used as evidence)

a22 (start y=-40), a23 (y=-95, 8 s hold), a24 (y=-95, 6 s hold) and a25
(y=-92, 6 s hold) all showed the same logical signal 1025, red latch, green
release and left turn. Each released while still creeping at 0.25 m/s; none
reached a full standstill, so a21 is the reported run. Their raw traces remain
in the run directories.

### What the two runs establish

- a20 establishes the required D2 full-stop sequence at bce757a and shows that
  the diagnostic queries are read-only in a real run.
- a21 establishes #47 applicability on a north-south entry with duplicate
  heads and a legal left turn: correct logical and physical head, red latch,
  green release, left turn and no post-turn re-latch.
- Neither run uses the map phase or the simulator clock as permission; the
  planner still releases only from the map-verified GREEN observation.

## Online CI and review status

- The course organisation's GitHub Actions quota is unavailable this round.
  No online CI run was executed. Everything above is a local Windows check and
  must not be described as a Linux CI pass.
- Per the user's decision, no teammate reviewer was requested for this round.
  It is not counted as a blocking defect and no review approval is claimed.
- PR #50 is updated in place; no new branch or duplicate PR was created. main
  was not modified and nothing was pushed to upstream.
- Checklist items that require online CI or an independent review remain
  unchecked.

## Raw evidence and reproduction

- Run directories (outside the repository): _issue47-webots-a20 and
  _issue47-webots-a21. Each contains meta.json, run.json, ego_telemetry.jsonl,
  the profile JSONL files, navigation/current_route.json, the private world
  copy and the controller hashes. Tuning runs a22-a25 are alongside.
- Analysers and the summary generator (outside the repository):
  _issue47-evidence-frame-idempotency/ (analyze_a20.py, analyze_a21.py,
  a20_numbers.py, a21_details.py, make_frame_summary.py and the saved
  pre-fix/old-reset outputs).
- Machine-readable summary: docs/issue47-evidence/webots-summary.json, keys
  round_bce757a.a20_d2_full_stop_secondary_release and
  round_bce757a.a21_north_south_left_turn; the previous round stays under
  round_dbf7105.
- Compact pre-fix / old-reset / candidate check log:
  docs/issue47-evidence/frame-idempotency.txt.
- Reproduce the runs: copy _issue47-webots-tools-a20 or -a21 outside the
  repository, then run run_city_east.py with --run-dir <dir> --repo <worktree>
  --sim-seconds 60. The harness writes the request after the configured hold
  and records the clean-tree and hash evidence.
- Reproduce the tests with the explicit PYTHONPATH from the regression section;
  do not rely on the editable install in this environment.

## Interface boundary with #49

This branch keeps the camera extrinsics (camera_geometry.py), the matcher's
TrafficCondition contract and the planner's public API unchanged. The only new
geometry is the heads list in the existing signal layout. #49 can keep its
road-offset and vision-path work independent; when it rebuilds a world or
changes signal pole geometry it must re-run the extraction tool and update the
layout, and it must not reuse these head coordinates for a different world.
