# Correction: junction-connection audit (v1 -> v2)

This note corrects the connection audit published in
`docs/issue49-evidence/20261106-route-audit/`. The raw runs, the 22-run matrix
and the old report are kept unchanged; this document states what was wrong and
what replaces it.

## 1. What v1 did inconsistently

v1 used `candidate_conflict()` for absent candidates only. It measured the
minimum distance between two connector centrelines after trimming 8 m from the
end, and treated `< 1.73 m` as `conflicts_with_a_permitted_path`.

The same function applied to the graph's own connectors gives:

| pair | lanes | centreline distance | kept in the graph |
| --- | --- | --- | --- |
| G_C4:C00128 / C00129 | G_V_C_3_4:F1 -> G_V_C_4_5:F1 and F2 -> F1 | 0.351 m | yes |

Two connectors that merge into one exit lane necessarily touch at the lane
mouth. v1 therefore used a measurement to reject a new candidate that it never
explained for an existing connector. The C2 review candidate was quoted as
"0.351 m" without that context.

## 2. What v2 measures instead

* Present connectors and absent candidates go through the **same** relation
  function (`audit_junction_connections.relation`).
* The relation vocabulary is explicit: `mutually_exclusive` (same entry),
  `merge` (same exit lane), `controlled_crossing` (different approaches cross
  inside the signalised junction), `conflict` (same approach: the candidate
  crosses an adjacent lane's centreline before the mouth, or its path crosses
  the other connector's path away from the endpoints), `none`.
* `min_clearance_m` is renamed `min_centerline_distance_m` and documented as a
  centreline indicator, **not** a body clearance. It is never a verdict on its
  own. No candidate is classified by distance alone.
* A lane change inside the junction is evidenced by the path crossing an
  adjacent lane's centreline before the lane mouth. The lane-index delta is kept
  as a label only; a 1-lane index change with no crossing is not called a lane
  change.

## 3. Result on the current graph

**Present connectors (228):** 372 merge pairs, 2254 controlled crossings, 480
mutually exclusive pairs, 2570 none, and **0 conflict pairs**. No existing
connector crosses an adjacent lane's centreline.

**Absent candidates (232):**

| verdict | count |
| --- | --- |
| `geometry_failure` | 0 |
| `potential_conflict` | 91 |
| `policy_excluded` | 141 |
| `undetermined` (geometry/conflict) | 0 |
| `no_objection` | 0 |

The 141 `policy_excluded` candidates have no geometry failure and no measured
conflict; they are excluded only by the project lane rule (exit not the straight
mapping, or left exit not the leftmost lane).

The C2 candidate `G_V_C_1_2:F0 -> G_V_C_2_3:F2` is a `potential_conflict`:
7.0 m measured lateral offset, crossing the `G_V_C_1_2:F1` centreline 23.26 m
before the exit, with exactly one conflicting present connector
(`G_C2:C00078`, the F1 -> F2 through movement).

## 4. v1 statements this supersedes

| v1 statement | corrected statement |
| --- | --- |
| "232/232 candidates are rejected" (implying one reason class) | 91 are potential conflicts, 141 are excluded only by a project rule; 0 fail geometry |
| "every non-present candidate violates at least one documented rule" | true but vacuous: the project lane rule alone excludes 141 of them, so this does not prove anything about legality |
| "the long routes are not the product of a missing legal connection either" | **withdrawn**. The audit shows no geometry failure and no measured same-approach conflict for 141 candidates; whether any of them is a legal, executable connection on a real road is undetermined. It only shows they are not approved under the project's current rules |
| "the policy filter removes nothing" | retained: this is about the 228 generated connectors only |
| C2 "minimum clearance 0.351 m" as the conflict basis | the distance is an indicator; the conflict basis is the measured adjacent-lane crossing. The same 0.351 m appears on the kept G_C4 merge pair |

## 5. What stays undetermined

* Real-world legality of any rejected candidate. The project rules are simulation
  simplifications, not road-authority permissions.
* Whether two permitted movements could occupy the junction at the same time.
  That is the signal controller's job, not this geometry audit.

No connector was added or removed by this correction, and no route changed.

## 6. Timing comparison correction

The old report said the estimate "is within about 15%", comparing the route
estimate with the whole mission clock. Those are different quantities: the
mission clock includes the pre-GO wait (4 s or 34 s), red-light and queueing
stops, and the parking phase.

The corrected comparison in \`time_analysis.md\` defines each quantity and
compares the route estimate with the **moving time** only (frames above
0.5 m/s, 0.01 s per frame):

| group | estimate - moving time | range |
| --- | --- | --- |
| phase A (request at 4 s) | median -7.7% | -9.8% .. -6.0% |
| phase B (request at 34 s) | median -6.8% | -8.0% .. -5.6% |

A negative value means the estimate is shorter than the measured moving time.
The residual is junction slowdowns and the end-of-route stop, which the estimate
does not model. The old "about 60% low" figure for the previous estimator also
belongs to the mission-clock comparison, not to moving time.

The route estimate includes the authored parking-lane traversal at 1.6 m/s up to
the bay stop; it excludes the parking phase (confirm, execute, completion hold).
