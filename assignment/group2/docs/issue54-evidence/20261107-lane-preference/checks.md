# Check results - issue #54

All commands ran with Python 3.11.18 on this workstation.

## Round 2 - commit `acfdadb` (lateral-shape fix)

### Lint

```
python -m ruff check .          # clean worktree at af0cac2
All checks passed!
```

### Whitespace

```
git diff --check
exit 0
```

### Targeted tests

```
python -m pytest examples/webots_demo/tests/test_issue54_lane_preference.py -q
16 passed

python -m pytest examples/webots_demo/tests/test_issue54_lane_preference.py ^
  examples/webots_demo/tests/test_native_demo_entry.py ^
  examples/webots_demo/tests/test_vision_road_route.py ^
  examples/webots_demo/tests/test_junction_exit_selection.py ^
  examples/webots_demo/tests/test_route_cost_model.py ^
  examples/webots_demo/tests/test_original_destinations.py -q
99 passed in 13.69s
```

The counter-example failed on the old code and passes now: the candidate
NaNJ1:C99001 J2:C99002` (F0 -> F1 -> F0) is reachable, 0.06 s slower and preferred,
and the record refuses it as `adds_a_lateral_zig_zag` instead of adopting it.

### Full repository suite

```
$env:PYTHONPATH = "<checkout>\src"
python -m pytest -q
3451 passed, 1 skipped in 144.14s
```

## Round 1 - commit `9f3b812` (first candidate)

### Lint

```
python -m ruff check .          # clean worktree at 9f3b812
All checks passed!
```

### Targeted tests

```
python -m pytest examples/webots_demo/tests/test_issue54_lane_preference.py -q
13 passed in 2.16s

python -m pytest examples/webots_demo/tests/test_issue54_lane_preference.py ^
  examples/webots_demo/tests/test_vision_road_route.py ^
  examples/webots_demo/tests/test_junction_exit_selection.py ^
  examples/webots_demo/tests/test_route_cost_model.py ^
  examples/webots_demo/tests/test_original_destinations.py -q
80 passed in 11.75s
```

### Webots demo suite

```
python -m pytest examples/webots_demo/tests -q
1083 passed, 1 skipped in 129.79s
```

### Full repository suite

```
$env:PYTHONPATH = "<checkout>\src"
python -m pytest -q
3448 passed, 1 skipped in 143.08s
```

### Why `PYTHONPATH` is set

The shared interpreter (`_ci-py311-20261106`) has an editable
`elec5308-group2-autonomy` install that resolves `group2_autonomy` to
`_ci-snapshot-20261106\src`, a stale snapshot. Without `PYTHONPATH` the traffic-light
tests load that stale `core/types.py` and 161 of them fail with
`TypeError: TrafficCondition.__init__() got an unexpected keyword argument`
`'signal_stop_line_position_m'`.

That is an environment defect, not a code change:

| run | result |
| --- | --- |
| candidate `9f3b812`, no `PYTHONPATH` | 161 failed, 3287 passed, 1 skipped |
| baseline `e01e5ed`, no `PYTHONPATH` | 161 failed, 3274 passed, 1 skipped |
| failing test ids, baseline vs candidate | identical sets (161/161) |

The extra passes in the candidate run are this issue's new tests. With the checkout's
own `src` on `PYTHONPATH` (what CI sees after `pip install -e .`) the suite is green.

## Webots acceptance

```
run_vision_navigation_acceptance.py --scenario original_exit_d11_p1 ...
analyze_vision_navigation_run.py --run-dir <run> ...
overall: PASS (provenance, entry_and_channels, hold_before_go, control_ownership, parking)
```

See `run-d11-dynamic-p1/analysis.md` and `lane_coverage.json`.