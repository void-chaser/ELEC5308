# Trace pointer

Run: issue29-round2-20261022-b1 / normal_F_left acceptance run

The per-cycle ego trace of this run is **not committed**: it is a raw
Webots recording of 34.6 MB, far above the repository's 5 MB evidence
budget. The exact bytes stay on the workstation that produced the run and
are identified by the hash below; every number quoted in the committed
reports can be recomputed from this file.

| item | value |
|---|---|
| local path (repo-relative) | docs/issue29-evidence/issue29-round2-20261022-b1/normal-F-left-run/webots/ego_trace.jsonl |
| size | 34615824 bytes (34.62 MB) |
| lines | 4500 |
| sha256 | 9f6513d1f6009bfaddb166d7ddd66b492e19566c1dd41a60bd7059f545d79617 |

Reproduce by re-running the round-2 command recorded in ../commands.log
(same commit d3f60c7, same world sha256); the console log next to it is
normal-F-left-run.console.log. One record is written per 10 ms control step.

