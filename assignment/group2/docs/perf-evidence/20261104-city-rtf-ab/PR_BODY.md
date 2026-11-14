# City scene: port the measured Supervisor / thread-pool / lane post-processing optimisations

## Result

On the city world only (`examples/webots_demo/worlds/group2_city_demo.wbt`), three interleaved BASE/OPT
pairs put the median interval RTF (simulated 8-68 s, one interval per run, never a mean of per-window
ratios) at **BASE 0.5930 → OPT 0.8798, i.e. 1.484×**. A repeat of the same protocol while another
session's release evaluation was saturating the host (~9 of 24 cores) gives **1.060×**, which is the
honest lower bound on a loaded machine. An A/A control (two consecutive BASE runs, 0.5896 / 0.5987,
1.5% apart) shows the BASE arm's slower state is intrinsic rather than an artefact of the A/B order.
Both arms drive the same 377 m route and end parked at the same coordinates.

## What each commit buys

Quiet host, same period, medians over 2-3 runs each; relative to the BASE median 0.593046.

| commit | change | ΔRTF | mechanism |
| --- | --- | --- | --- |
| `b226f4a` P1 | Supervisor rendezvous aligned to the publish period (50 ms instead of 10 ms) | **+3.2%** | `driver.step` 3.2 → 2.2 ms; the Supervisor no longer blocks the scene on the nine steps that publish nothing |
| `9abfd1c` P2 | torch CPU thread pool capped at 1 when inference runs on CUDA | **+42.2%** | every stage speeds up, including the torch-free `planner.plan` (2.64 → 1.61 ms), and the GPU settles at 1080 MHz instead of 840-855: the 24-thread OpenMP pools were competing with the same process's single-threaded work and eating the shared power budget |
| `cdbcf45` P3 + `68f6de1` P4 | corridor post-processing without the generic numpy quantile and full-frame copies; only the ego-corridor head is transferred | **+4.3% on top of P2** | `perception.lane` 33.8 → 23.6 ms/frame; unit tests pin the quantile agreement to one ulp (max ~1e-14) and identical geometry from one head versus three |

Whole-step wall time: 16.6-16.9 ms → 11.3-11.4 ms.

**P6 (skip unused segmentation / stop-line scans) is not in this series**: upstream already passes
`enable_segmentation=False, enable_stop_line=False` at the controller call site, and
`perception.segmenter` / `perception.stop_line` never appear in any of the 31 profiles. There is
nothing left to skip; measured benefit 0 ms.

**P5 (lane FP16) stays off by default.** On 12 recorded 640×360 frames the FP16 autocast keeps every
geometry output inside the acceptance band (confidence 1.6e-4, lateral offset 0.18 mm, centreline
0.019 px) but the probability map reaches **0.010466** against a 0.01 limit, and the reference arm
buys only **+1.7%** RTF. Not worth changing a default for.

## Behaviour

- **31/31 runs pass a reproducible gate** (`scripts/perf/check_city_arms.py`, every judgement carries
  its value and threshold): route accepted, moved ≥ 300 m (70 s/120 s) or ≥ 50 m (25-30 s gate),
  `driving_moving_share` = 1.000 (≥ 0.80), no hard stops, clean exit at the target simulated time.
  Mileage across all runs spans 377.3258-377.3319 m (0.0016%), and the 120 s arms end at the same
  coordinates.
- **Production cadence is unchanged** (the direct evidence for P1): the 70 s runs publish 1400 packets
  over ~70 s on both arms — 20.00 Hz (BASE, every fifth 10 ms step) and 20.01 Hz (OPT, every 50 ms
  wake-up), counted from `truth.emit` in the step profiles. The test-mode acceptance run keeps the
  10 ms step, so it cannot detect a regression in P1's 50 ms path; production packet age therefore
  stays an arithmetic bound (<= 60 ms), stated in REPORT §4.6.
- **test-mode acceptance (issue-21 `normal_F_left`, both arms, 60 s budget, formal entry point)**:
  publisher 6000 packets at **100.000 Hz**, sequence 0..5999 contiguous, **0 duplicate timestamps**,
  **packet age median/p95/max = 0.010 s** (contract 0.15 s), lane change **accepted at 7.700 s and
  completed at 12.570 s on both arms**, identical eight-phase gate sequence, 3/3 assertions PASS,
  `FINAL_PASS` on both. The OPT acceptance run was repeated on a clean tree and both traces are
  identical row for row (6000/6000) apart from the random `run_id` / `packet_session_id`.

## Risks

1. The gain depends on host state: 1.484 on a quiet host, 1.060 when an external job loads the CPU.
   Both sets are in the report.
2. P2's mechanism is the shared CPU/GPU power budget on this 24-thread laptop. On a desktop or a
   machine with an independent power budget the gain is expected to fall back to the historical ~9%,
   but it should not become negative. **Re-verify on the target machine before relying on the number.**
3. P1 makes the Supervisor wake every 50 ms. Any scenario that expects one truth packet per physics
   step must use `LANE_CHANGE_TEST_MODE=1`, which keeps the 10 ms step and is covered by the
   acceptance run above.

## Revert (each commit is independent)

```
git revert 68f6de1   # P4: single-head corridor request
git revert cdbcf45   # P3: corridor post-processing rewrite
git revert 9abfd1c   # P2: torch CPU thread cap
git revert b226f4a   # P1: Supervisor step alignment
```

Reverting P2 keeps the largest single gain; reverting P1/P3/P4 keeps P2 only.

## Not verified in this round

- **Other machines.** Every number above comes from one RTX 4060 Laptop / 24-thread host on AC power.
- **The issue-22 full matrix.** Only the issue-21 `normal_F_left` case was run end to end; the
  fault-injection, dynamic-actor and publisher-pause scenarios of the 21+ case matrix were not.
- **Long-run stability.** The longest run here is 120 s of simulated time; multi-hour sessions,
  memory growth across thousands of frames and thermal drift were not measured.
- **Production-mode packet age is bounded, not measured.** The 0.010 s figure comes from the
  test-mode acceptance run, where the Supervisor still steps every 10 ms. In production the
  Supervisor wakes every 50 ms, so the bound is one publish period plus one control step
  (<= 60 ms < 0.15 s); it is derived rather than instrumented because the 377 m route has no
  lane-change edge, so nothing consumes the truth packets to timestamp them.

## Evidence

`docs/perf-evidence/20261104-city-rtf-ab/` — `REPORT.md`, `runs.json`, `ab-summary.md`,
`all-run-checks.json`, per-run `meta.json` / `run.json` / compressed profile windows, plus the FP16
parity check. `docs/perf-evidence/20261104-acceptance/` — the two acceptance runs and their
`comparison.json` / `comparison.md`. Both directories are generated by the committed tools under
`scripts/perf/`, so every number can be recomputed from the artefacts.
