## Final-world close-out evidence for PR #32

All five work items and three acceptance criteria are mapped in the [final evidence table](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/blob/fix/issue22-clearance-validation/docs/issue22-evidence/issue22-r3-20261023-a/RUN_LOG.md#final-evidence-table--8-issue-22-clauses). This replaces the earlier Tier-A-pending status, not the historical logs themselves.

- Final world aa689ec12ebf…: r2 10 runs + r3 6 runs, all PASS; Tier A 9/9, Tier B 6/6 plus normal adapter regression. The old-world round-1 runs are historical only.
- F/B front/rear gaps: 38.0014 / 37.9986 m; front/rear blocked cases deny at 10.0014 / 9.9986 m with original observation times (simulation 2.01 / packet 2.0 / observation 2.0 s).
- Dynamic rear F/B: trigger 0.95 s, 77 TTC-denial rows / 0.76 s, minimum gap 22.117 m, measured packet/motion 32/32 with maximum 0.0 m/s difference.
- Executing-pause recovery: HOLD 10.17–10.69 s, same identity resumes at 10.64 s, frozen path preserved, 77 fresh packets. Missing actor, wrong channel, unregistered vehicle and sequence faults also PASS.
- normal_F_left: FINAL_PASS, analyzer PASS/PASS/0, complete=true at 33.67 s; completion-window emergency/HOLD 0/0 and no zero obstacle-speed limit cycles. 239.58 s wall time remains within the 300 s budget, although slower than the #29 reference.
- Strict close-out validation explicitly checked all 16 expected nonempty traces, parsed every JSONL line without skipping malformed data, matched row counts and recomputed authorization predicates: 0 recorded unsafe authorisations. This is bounded recorded-run evidence, not universal safety proof or synthetic-packet injection in all cases.
- Local full suite: 1090 passed in 40.77 s; Ruff passes. The Journal copies all 54 text blocks from four supplied root sessions exactly (16 interactions); all 12 subsessions excluded, source indexes/hashes and retrospective reflections included.

Safety thresholds, src/, verifier and observation/gate implementation are unchanged. Evidence and process documents are retained; no cleanup or history rewriting is being performed.

The maintainer has authorised the Journal submission and merge after green final-head CI. PR #32 is being updated to ready. #22 remains open until normal_F_left and dynamic_rear_ttc_F_left pass at the actual squash merge SHA; #20 stays open. The evidence branch will be preserved.
