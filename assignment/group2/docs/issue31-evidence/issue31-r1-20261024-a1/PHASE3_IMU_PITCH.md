# Issue #31 — Phase 3 (optional): the trace records the IMU pitch

## 1. What the task asked, and what the code said

Item 4 of the issue: the adapter already calls `self.imu.getRollPitchYaw()`, so
the question was whether pitch reaches `VehicleState`. It does not.
`adapter.py:571-598` validates the vector and uses only index 2:

```python
roll_pitch_yaw = self._validate_vector3(self.imu.getRollPitchYaw(), "IMU")
...
heading_rad = float(roll_pitch_yaw[2])
```

Roll and pitch are discarded, and `VehicleState` (`core/types.py:72-79`) has no
attitude field at all. So the pitch had to be read where it exists. Rather than
widen the public state (which the task forbids), the demo reads the device
directly: `WebotsAdapter.imu` is a public attribute (`adapter.py:247`), already
enabled in the constructor, so the controller can call
`getRollPitchYaw()[1]` on the same object the adapter uses.

## 2. The change: 30 lines, one signature line, no test-file edits beyond one line

`examples/webots_demo/controllers/group2_demo/group2_demo.py`:

| line | change |
|---|---|
| 153-172 | `_imu_pitch_rad(adapter)`: returns `None` when there is no IMU, when the device raises, when the reading is malformed, or when the value is not finite; otherwise the pitch as a float. Nothing else in the controller can see the failure. |
| 334 | `_lane_change_trace_record(..., imu_pitch_rad=None)` |
| 363-366 | `"imu_pitch_rad": _json_safe(imu_pitch_rad)` next to `simulation_time_s` |
| 1747 | `imu_pitch_rad=_imu_pitch_rad(adapter)` at the one call site |

`git diff --numstat 8564ed9 -- <the demo>` reports **30 added, 1 deleted** (the
deleted line is the builder signature, re-wrapped). That is well under the ~80
line budget of the optional phase.

`VehicleState`, the adapter and every decision path are untouched.

## 3. Proof that the field is shadow only

`rg -n "imu_pitch_rad"` over the whole repository, excluding this evidence
directory:

```
examples\webots_demo\controllers\group2_demo\group2_demo.py:153:def _imu_pitch_rad(adapter):
examples\webots_demo\controllers\group2_demo\group2_demo.py:334:                              imu_pitch_rad=None):
examples\webots_demo\controllers\group2_demo\group2_demo.py:366:        "imu_pitch_rad": _json_safe(imu_pitch_rad),
examples\webots_demo\controllers\group2_demo\group2_demo.py:1747:                    imu_pitch_rad=_imu_pitch_rad(adapter),
tests\unit\test_issue31_imu_pitch_trace.py:48-92  (new tests only)
tests\unit\test_issue29_completion_label.py:116-119  (key-set assertion below)
```

Every hit is either the demo's own definition / parameter / row field / call site
or a test. Nothing in `basic_planner.py`, the gate labeler, the fusion, the
analyzer (`analyze_lane_change_trace.py`) or the #22 verifier reads the value, so
it cannot influence a decision. It is written into the JSON row and left there.

## 4. The one old test this PR touches

`tests/unit/test_issue29_completion_label.py` pinned the exact set of trace keys
the builder adds to a row recorded by the fixture:

```python
assert set(rebuilt) - set(recorded) == {"lidar_scan", "visual_band_samples"}
```

The fixture row was recorded before this field existed, so the assertion must
list it. Lines 114-119 now read:

```python
# The fixture drops the two bulk fields (180-beam scan, visual band samples),
# and was recorded before #31 added the shadow-only imu_pitch_rad field.
assert set(rebuilt) - set(recorded) == {"lidar_scan", "visual_band_samples", "imu_pitch_rad"}
# Shadow field: absent from the recorded row, so it must not invent a value.
assert rebuilt["imu_pitch_rad"] is None or math.isfinite(rebuilt["imu_pitch_rad"])
```

plus the `import math` the file did not have. The `differing == set()` assertion
above it is untouched, so the row is still required to be unchanged in every
other field. The set stays exhaustive: adding a fourth field would still fail.

**This is the only existing test this PR modifies.** The two regression files the
task protects, `tests/unit/test_issue29_range_fusion_hardening.py` and
`tests/unit/test_basic_planner.py`, are byte-identical to `upstream/main`.

## 5. Tests

New file `tests/unit/test_issue31_imu_pitch_trace.py`, 7 tests:

* the row carries a finite pitch and does not coerce it;
* a missing pitch is `None`, not `0.0`;
* NaN and infinity are recorded as `None` (strict JSON);
* the reader takes the second IMU component;
* it returns `None` without an IMU, when the device raises, and for a malformed
  reading (too few components, or a non-numeric one).

## 6. Results

```
$ python -m ruff check .
All checks passed!

$ python -m pytest -q
2262 passed in 50.14s
```

The count moved from 2255 to 2262 with the 7 new tests; nothing else changed.
