# D3 — case 5: the null-offset deviation, stated precisely

Case: `publisher_pause_before_edge_execution_F` (run `issue24-r1-20261024-c1`)
Reproduction: `case5_null_semantics.py` -> `case5_null_semantics.json`
Phase-E update: the semantic adjustment below is **accepted by the phase-E
planning review** (see §5). The original literal condition remains unmet.

## 1. Status in one line

The revised pre/post-projection null rule passes. The original **literal**
condition "the fault window is all null" is **not** met. Nothing in production
was changed to force it. The phase-E planning review **accepted the
pre-projection / post-projection semantic adjustment** as an explicit acceptance
clarification; this is not a maintainer merge approval and does not apply
retroactively to the literal condition.

## 2. Requirement against implementation

| item | original requirement (source) | actual implementation | this round's evidence | disposition |
|---|---|---|---|---|
| deny before projection | `lateral_offset = 0.0` default replaced by `math.nan`, so a rejection never looks "already arrived" (node-1 prompt line 43-44: "offset 只在投影成功后（1205 行）被赋成有限值") | default is `nan`; diagnostics and trace serialise it as `null` (B3) | `test_denied_observation_offset_is_nan_and_trace_serialises_null`; 0 rows with `offset == 0.0` in all six traces | met |
| deny after projection | not specified by B3; B3 constrains what may appear **before** a projection succeeds | truth/coverage checks return **after** the ego→lane projection, so the observation object keeps the real geometry while `observation_timestamp_s` stays `None` | 39 of the 60 window rows: `builder_denial_reason = truth_snapshot_stale_or_future`, finite offset 3.499999 m, station finite | accepted adjustment (phase E) |
| does offset mean "authorized"? | implicit: a rejected sample must not authorise a lane change | `final_gate_result` is decided by the planner gate, never by offset presence | 0 rows in 9,778 trace rows with a builder denial **and** `final_gate_result in {accepted, maintained}`; 0 authorised rows with a null offset | separated |
| authorisations in the fault window | **0** (node-2 prompt line 65) | 0 | window breakdown below | met |
| fault-window offsets | "该段 offset 全为 null" (node-2 prompt line 65) | 39 finite, 21 null | §3 | **not met literally**; accepted adjustment (phase E) |

## 3. What the window actually contains

Window `[1.8, 2.4)` s, 60 rows (0.01 s cadence):

| rows | time range | `observation_constructed` | `builder_denial_reason` | offset | `final_gate_result` / `reason` |
|---:|---|---|---|---|---|
| 21 | 1.80 – 2.00 s | `false` | `null` | `null` | `not_requested` / `navigation_not_active` |
| 39 | 2.01 – 2.39 s | `false` | `truth_snapshot_stale_or_future` | finite, 3.4999990 – 3.4999990 m | `denied` / `observation_timestamp_invalid` (39/39) |

* authorised rows in the window: **0**
* rows with `offset == 0.0`: **0**
* rows with `observation_timestamp_s != null`: **0** (all 39 are `None`)
* first denial: **2.01 s**; first authorised row after recovery: **2.41 s**

The 21 null rows are not a denial path at all: navigation is not active yet, no
observation is requested, and the gate result is `not_requested`. The 39 finite
rows are the actual fault.

### What `observation_constructed` actually means

It is **not** "an observation object was built" and it is **not** "the
observation was withheld from planning". The trace field is computed at
`group2_demo.py:388` as:

```
"observation_constructed": observation_diagnostics.get("observation_timestamp_s") is not None
```

i.e. "the diagnostics carry a resolved observation timestamp". `observed_at` is
assigned only at `lane_change_observation.py:1391`, after the truth-coverage and
truth-age returns at 1362-1389, so any denial on those paths necessarily has
`observation_constructed = false` even though the observation object exists and
still carries the projected geometry.

An earlier draft of this file read the flag as "the controller did not hand the
observation to planning". That was an inference from the field name and is
withdrawn. What the controller actually does (`group2_demo.py:1549-1562`): the
factory returns the observation object (only a `fault_config_*` error sets it to
`None`), and the denial travels next to it as `observation_denial`.

## 4. Answers to the five questions

**Which fields prove the projection ran?**
`observed_source_road_s_m` and `lateral_offset_m` themselves. In
`lane_change_observation.py` the ego pose is projected at lines 1200-1208
(`_project_polyline` for source and target); `observed_source_s` and
`lateral_offset` are captured there. The truth-coverage/staleness returns at
1362-1389 fire **after** that block, and `observed_at = min(state_time,
snapshot.timestamp_s)` is only assigned at line 1391. A post-projection denial
therefore returns an observation with a finite offset and a `None` timestamp.
That is exactly what the 39 rows show.

**Is that signal reliable on the rejection paths at issue?**
Within this dataset, yes, and the coupling is exact: across all six traces
(9,778 rows) there are **0** rows with a finite station and a null offset, and
**0** rows with a null station and a finite offset. Every one of the 39 case-5
rows has both. The ceiling on that claim: it is an inference from two fields
that happen to be written together, not a dedicated "projection ran" flag. The
analyzer's check 5 depends on it
(`projection_ran = _finite(row.get("observed_source_road_s_m"))`), so a future
refactor that writes the station earlier would weaken the check without failing
any test.

**Are "finite offset" and "valid observation" / "authorised" clearly separated?**
Yes, but the separation is shown by the gate fields, not by
`observation_constructed`:
* `final_gate_result = denied` on all 39 rows, with
  `final_gate_reason = observation_timestamp_invalid` on 39/39 — the gate
  decision is a separate field from the offset;
* that reason is only reachable with a non-null observation:
  `denial_reason(None)` returns `observation_missing`
  (`lane_change.py:207-208`), so the planner demonstrably received the
  observation and rejected it on the timestamp before reading the offset;
* the planner's own order is timestamp -> lane pair -> geometry -> offset
  finiteness -> sign -> boundary -> clearance (`lane_change.py:207-259`).

**Could a downstream consumer use the finite offset of a rejected observation
to authorise?** Not in the code paths exercised here, and not in the data:
0 of 9,778 rows pair a builder denial with an authorised gate result, and 0
authorised rows carry a null offset. The residual risk is structural rather
than observed: any new consumer of `lateral_offset_m` that skips the gate would
inherit the post-projection value. This round found no such consumer (the
controller reads the offset only in the builder and the trace writer), and
adding one is outside #24. **No business defect is reported here.**

**Do the original "all null" requirement and B3 conflict?**
No. An earlier draft of this file argued that they cannot both hold. That
argument was wrong and is withdrawn.

* B3 states a **necessary condition**: a finite offset may only appear after a
  successful projection. It does not say that a finite offset must be kept once
  it exists.
* Clearing the offset to `null` when a later validity or freshness check
  rejects the observation would therefore still satisfy B3.
* The phase-C run-book's "该段 offset 全为 null" is simply **stricter** than B3.
  The implementation does not satisfy it, and the difference is a deviation from
  that stricter wording — not a self-contradiction inside the requirements.

The deviation is real, the reason for it is understood (the projection has
already produced real geometry and the denial happens later), and it is now
dispositioned as an accepted acceptance clarification rather than as a
requirement defect.

## 5. Disposition

**What is accepted (phase E, decision E-A).** The planning review of this round
accepts the following semantics as the acceptance interpretation for this case:

* an offset that has not been computed before the projection is non-finite and
  serialises to `null` in diagnostics and trace;
* after a successful projection, an observation that is rejected by a later
  validity or freshness check **may keep its real finite offset**;
* a finite offset does **not** mean the observation is valid and does **not**
  authorise a lane change; authorisation remains decided by the complete gate.

**What is not claimed.**

* The original "fault window is all null" condition is **not satisfied**, and
  this disposition does not retroactively satisfy it.
* No production behaviour was changed to reach this point; no safety threshold
  was relaxed; nothing bypasses the timestamp, geometry, identity or clearance
  checks.
* The acceptance authority is this round's planning review, **not** a maintainer
  approval and **not** a GitHub merge approval. There is no public comment on
  issue #24 or PR #36 that records it; the published record is this file plus
  the phase-E handover comment that references it.

**Why keep the production behaviour.** Suppressing a known-good projection
result to satisfy the literal null condition would delete the only evidence that
the denial happened after projection, and would leave the HOLD classification in
`publisher_pause_during_execution_B_left` unable to distinguish "stale truth"
from "no geometry".

**Status: the revised pre/post-projection semantics check out; the original
"all null" condition is not met literally; the phase-E planning review accepts
the semantic adjustment described above.**
