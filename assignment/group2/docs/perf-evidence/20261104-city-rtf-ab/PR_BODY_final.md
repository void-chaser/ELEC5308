## Summary

Four commits implementing three independent, individually revertable optimisations for the city Webots
demo, each ported from a
previously measured change and re-verified end to end on `examples/webots_demo/worlds/group2_city_demo.wbt`.
On a quiet host, three interleaved BASE/OPT pairs give a median interval RTF of **0.5930 → 0.8798, i.e.
1.484×** (one interval per run, never a mean of per-window ratios). The same protocol repeated while
another session's release evaluation saturated the host gives **1.060×**, which is the honest lower
bound on a loaded machine; an A/A control (two consecutive BASE runs at 0.5896 / 0.5987) shows the BASE
arm's slower state is intrinsic rather than an artefact of the A/B ordering. Both arms drive the same
377 m route and finish parked at the same coordinates, and the behaviour gate passes on all 31 measured
runs.

## Changes

| commit | change | ΔRTF (quiet host) |
| --- | --- | --- |
| `b226f4a` | **P1** — the truth Supervisor requests `basic_timestep × publish_stride` (50 ms) instead of 10 ms, and publishes on every wake-up. The packet cadence stays at 20 Hz; `LANE_CHANGE_TEST_MODE=1` keeps the 10 ms step and one packet per step. | +3.2% |
| `9abfd1c` | **P2** — `torch.set_num_threads(1)` when `torch.cuda.is_available()`, before any model loads; `GROUP2_INFERENCE_THREADS` overrides it, an illegal value fails the controller, and a CPU-only host is untouched. | +42.2% |
| `cdbcf45` | **P3** — corridor post-processing without the generic `np.quantile` (linear interpolation written out; agrees with numpy to within one ulp, max ~1e-14) and without two full-frame copies. | — |
| `68f6de1` | **P4** — `predict_heads()`; the corridor geometry requests only `ego_corridor`, an unrequested head is `None`, and `predict()` still returns all three. | +4.3% together with P3, on top of P2 |
| `9e694bb` … | measurement runner, evidence, and the report | — |

Whole-step wall time on the same pair: 16.6-16.9 ms → 11.3-11.4 ms.

**Not included on purpose**

- **P6 (skip unused segmentation / stop-line scans)** — upstream already passes
  `enable_segmentation=False, enable_stop_line=False` at the controller call site, and
  `perception.segmenter` / `perception.stop_line` never appear in any of the 31 profiles. Nothing to skip.
- **P5 (lane FP16)** — implemented upstream and left **off by default**. On 12 recorded frames every
  geometry output stays inside the acceptance band (confidence 1.6e-4, lateral offset 0.18 mm,
  centreline 0.019 px) but the probability map reaches **0.010466** against a 0.01 limit, and the
  reference arm buys only **+1.7%** RTF. Not worth flipping a default.

## Validation

```text
ruff check .                     -> All checks passed
pytest -q                        -> 2781 passed (2703 on the base commit 80f671d; the series adds 78 tests)
```

RTF, quiet host, 70 s runs, interval RTF over simulated 8-68 s:

| arm | runs | median | mean | min | max | GPU SM MHz |
| --- | --- | --- | --- | --- | --- | --- |
| BASE | 0.5924 / 0.5930 / 0.6018 | 0.5930 | 0.5957 | 0.5924 | 0.6018 | 840-855 |
| OPT | 0.8736 / 0.8798 / 0.8876 | 0.8798 | 0.8803 | 0.8736 | 0.8876 | 1080 |
| BASE (loaded-host repeat) | 0.5811 / 0.4780 / 0.4821 | 0.4821 | 0.5137 | 0.4780 | 0.5811 | 750-855 |
| OPT (loaded-host repeat) | 0.5813 / 0.5048 / 0.5108 | 0.5108 | 0.5323 | 0.5048 | 0.5813 | 810-915 |

Behaviour, 31 runs, reproducible gate (`scripts/perf/check_city_arms.py`): route accepted 31/31,
`driving_moving_share` 1.000 (>= 0.80), moved 377.3258-377.3319 m (0.0016% spread) with the 25-30 s gate
runs cut at 262.9 / 263.4 m by design, 0 hard stops, clean exit at the target simulated time. The
whole-recording `speed_above_1mps_share` (0.66 for a healthy 70 s run, 0.397 for the 120 s run) is
reported as a reference only, because it includes the parked tail after arrival. P1's direct evidence is
the production publish rate, which is unchanged at 1400 packets per ~70 s on both arms (20.00 Hz BASE,
20.01 Hz OPT, counted from `truth.emit` in the step profiles); the test-mode acceptance run keeps the
10 ms step and cannot detect a regression in the 50 ms path, so production packet age stays an
arithmetic bound (<= 60 ms).

test-mode acceptance (`issue21_runtime_adapter`, `normal_F_left`, 60 s, both arms):

| field | BASE 80f671d | OPT a3883f5 |
| --- | --- | --- |
| publisher | 6000 packets, **100.000 Hz**, sequence 0..5999 contiguous, 0 duplicate timestamps | same |
| packet age median / p95 / max | 0.0100 / 0.0100 / **0.0100 s** | same |
| lane change accepted / completed | **7.700 s** / **12.570 s** | same (Δ = 0) |
| gate phase sequence, assertions, status | 8 phases, 3/3 PASS, FINAL_PASS | identical |

Reproduce:

```text
python scripts/perf/check_city_arms.py --evidence docs/perf-evidence/20261104-city-rtf-ab
python scripts/perf/summarize_city_ab.py --evidence docs/perf-evidence/20261104-city-rtf-ab
python scripts/perf/summarize_acceptance_arms.py --base docs/perf-evidence/20261104-acceptance/base \
                                                --opt  docs/perf-evidence/20261104-acceptance/opt
```

Full detail, including the loaded-host sensitivity set and the FP16 parity check, is in
`docs/perf-evidence/20261104-city-rtf-ab/REPORT.md`.

## AI Disclosure

- AI-assisted: Yes
- Brief purpose, if applicable: the port, the measurement harness, the evidence tooling and the
  documentation were prepared with an AI coding agent and reviewed by the author.
- The commits already on the branch were deliberately **not** rebased or amended, so the revert commands and
  commit hashes cited in `REPORT.md` §9 and in the PR body stay valid; this declaration covers the
  whole series.

## Checklist

- [x] This PR contains one focused change. — one performance series for the city demo; each optimisation is an independently revertable commit.
- [ ] I reviewed my own changes.
- [x] Relevant tests were added or updated, or were not required. — cadence tests, thread-cap tests, corridor tests and the new gate tests (9 cases).
- [x] All applicable automated and manual checks pass. — `ruff check .`, `pytest -q` (2781), plus the A/B and acceptance runs above.
- [x] Documentation was updated where necessary. — `REPORT.md`, `PR_BODY.md`, `all-run-checks.json` and the acceptance evidence.
- [x] No secrets, datasets, generated files or large model weights were committed. — `yolo26n.pt` is git-ignored and absent; the evidence directories are generated by the committed tools under `scripts/perf/`, which is this repository's existing evidence convention (`docs/issue21-evidence/`, `docs/perf-evidence/`).
- [ ] Significant AI interactions are recorded in the AI Journal, and AI use is declared in the relevant commits. — the declaration lives in the newest commits (`cb54ed0` and later) and in this section; no AI Journal entry is added by this series.
- [ ] At least one teammate has been requested as a reviewer.

## Not verified in this round

- **Other machines.** Every number comes from one RTX 4060 Laptop / 24-thread host on AC power; P2's
  mechanism is the shared CPU/GPU power budget (GPU 840 → 1080 MHz) and must be re-verified elsewhere.
- **The issue-22 full matrix.** Only the issue-21 `normal_F_left` case was run end to end.
- **Long-run stability.** The longest run is 120 s of simulated time.
- **Production-mode packet age is bounded, not measured.** The 0.010 s figure comes from the test-mode
  run, where the Supervisor still steps every 10 ms; in production the bound is one publish period plus
  one control step (<= 60 ms < 0.15 s), derived rather than instrumented because the 377 m route has no
  lane-change edge, so nothing consumes the truth packets to timestamp them.
