# Trace pointer

Run: issue29-round2-20261022-b1 / adjacent_lane_actor_F_left negative control

The per-cycle ego trace of this run is **not committed**: it is a raw
Webots recording of 37.6 MB, far above the repository's 5 MB evidence
budget. The exact bytes stay on the workstation that produced the run and
are identified by the hash below; every number quoted in the committed
reports can be recomputed from this file.

| item | value |
|---|---|
| local path (repo-relative) | docs/issue29-evidence/issue29-round2-20261022-b1/neg-adjacent-lane-actor-F-left/ego_trace.jsonl |
| size | 37647065 bytes (37.65 MB) |
| lines | 4108 |
| sha256 | c3fa1785ebae5a13279d2da34b240405d0e6c207856d33383bf353c21a3d14c0 |

Reproduce by re-running the round-2 command recorded in ../commands.log
(same commit d3f60c7, same world sha256); the console log next to it is
neg-adjacent-lane-actor-F-left.console.log. One record is written per 10 ms control step.

