## Issue #22 — final-world target-lane clearance validation

Refs #22 #20 #31

### Summary

This PR fixes the Webots truth/scenario harness and supplies real city-scene evidence for all five work items and three acceptance criteria in #22. Tier A (9 cases) and Tier B (6 cases) are covered on the final world; the #21/#29 normal lane-change adapter regression also passes. The original round-1 failures and blocked runs remain in the evidence history and are not presented as passes.

### Implementation

- **R1 measured velocity:** sample actor motion, build/publish the truth packet, then issue velocity commands. Packet and motion-oracle samples now use the same measured velocity, not a command echoed by Webots. Fake-Supervisor, old-order negative-control and AST call-order tests protect this.
- **Reachable scenarios:** dynamic rear F/left and B/right use 12 m/s, a [30,31] m trigger and 42 m initial gap; adjacent-lane geometry uses actual model overhangs; budgets are assigned by case class. The minimum-gap and TTC safety limits are unchanged.
- **T1 stability history:** retain enough motion history to span the full 0.5 s window despite sample quantisation; reject insufficient, discontinuous or unstable history.
- **T2 honest recovery:** declare the required IMPORTABLE EXTERNPROTO, then validate the re-imported actor DEF/type/pose before recording recovery. Failed restoration records fault_recovery_failed and exits instead of claiming success.
- **T3 fault timing:** schedule the pre-execution publisher pause so a stale observation is actually evaluated at the requested edge. Synchronise world/policy/navigation/matrix hashes and the world-derived permission fixture.
- No changes to src/, verifier, observation/gate implementation, or the 15 m gap / 3 s TTC / 0.15 s age / 12 degree heading limits. Simulator truth remains outside the reusable perception library.

### Final-world evidence (aa689ec12ebf…)

| Requirement | Evidence and result |
|---|---|
| W1 channel/registry/time/queue/fault behaviour | Seven fault cases PASS: actor removal, pre-edge pause, executing pause, wrong channel, unregistered actor, out-of-order sequence and conflicting duplicate sequence. |
| W2 target-lane assignment and gap signs, F/B | Both front_and_rear_far cases PASS: front 38.0014 m / rear 37.9986 m. Front B/right and rear F/right denials PASS at 10.0014 m / 9.9986 m. Open B/left and adjacent F/left PASS. |
| W3 moving rear vehicle and TTC | Dynamic F/left and B/right PASS: trigger 0.95 s; 77 TTC-denial rows spanning 0.76 s; stop gap 22.117 m; measured packet/motion correlation 32/32, maximum difference 0.0 m/s. |
| W4 truth/perception separation | Static src scan has no Webots imports or truth tags; no recorded authorization in the 16-run scan used a non-world-truth packet source. |
| W5 missing/stale/incomplete/conflicting coverage | Fault cases enter the expected fail-closed branches; executing-pause recovery retains the same execution identity and frozen path. |
| A1 five real behaviours | Clear lane, blocked front, approaching rear, missing actor and stale/missing packet all demonstrated by the cases above. |
| A2 original observation times | First gap denial: simulation 2.01 s / packet 2.0 s / observation 2.0 s; front/rear trace values agree with independent geometry. |
| A3 no invalid evidence authorisation | Final-world r2 (10 runs) + r3 (6 runs): 16 nonempty traces, all PASS, 0 recorded unsafe authorisations under the documented scanner definition. This bounded result is not a universal safety proof or a claim of synthetic-source injection in every run. |

The r2 manifests record 7e4d26c; r3 records 2567d936. Source/runtime/asset content is unchanged through 2eff156 and the documentation-only close-out commits. The old-world a9de04d7 round-1 runs are historical only and are not used for closure.

### Final normal_F_left regression

- Runner FINAL_PASS, analyzer PASS/PASS/0; 45 s simulation / 239.58 s wall time (300 s budget, no timeout).
- complete=true; identity completion at 33.67 s, unchanged from the #29 postmerge reference.
- Completion window: 201 cycles, emergency/HOLD 0/0; whole-run HOLD 0; zero cycles with obstacles_mps == 0; 335 dropped detections, 0 skipped fusion cycles.
- Slower than the #29 reference (191.73 s) but still within budget. No claim of a performance improvement.

### Verification and AI Journal

- Current-head local full suite: **1090 passed in 40.77 s** (Python 3.12); Ruff: **All checks passed**. The initial local lint attempt encountered only the newly created, untracked inspection scratch script; removing that scratch script restored a clean lint result, without changing project code.
- Final pushed-SHA GitHub checks must both pass before merge: **Lint and unit tests**, **Documentation (HTML)**. CI is headless and does not run real Webots scenarios.
- AI Journal: four supplied **root sessions only**, 16 interactions, 16 prompt and 38 response text blocks, 12 subsessions excluded. All 54 text blocks compared exactly with the ZIP source; retrospective ratings/reflections are explicitly distinguished from the verbatim text.
- Journal and provenance: [Journal](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue22-clearance-validation/docs/ai-journal/2026-10-23-issue22-pr32-sessions.json), [provenance](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue22-clearance-validation/docs/ai-journal/2026-10-23-issue22-pr32-sessions.provenance.json).

### Evidence index and merge plan

- [Final evidence table and r3 runs](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue22-clearance-validation/docs/issue22-evidence/issue22-r3-20261023-a/RUN_LOG.md#final-evidence-table--8-issue-22-clauses)
- [r2 runs](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue22-clearance-validation/docs/issue22-evidence/issue22-r2-20261023-a/RUN_LOG.md)
- [r3 scan](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue22-clearance-validation/docs/issue22-evidence/issue22-r3-20261023-a/unsafe_authorization_scan_r3.json)

The maintainer has now authorised completion and merge after the Journal and checks. Squash merge, preserve the evidence branch, then run normal_F_left and dynamic_rear_ttc_F_left serially at the actual merge SHA before manually closing #22. #20 stays open; #23/#24/#31 follow-ups are outside this PR. Process evidence/documentation is retained; the clean-up proposal was withdrawn.
