# Issue #49 lateral-bias diagnosis (2026-11-05)

This note records the layer-by-layer investigation of the ~0.12 m same-side offset and the
right-offset overshoot. All measurements are from the real Webots world, the real camera and the
real committed road-perception checkpoint. The acceptance lane centre remains the declared map
lane at x = -1.75 m; nothing here moves the evaluation centre.

## 1. Camera mount and projection are correct

A diagnostic Supervisor measured the ego node and the camera node in the same simulation frame.
The camera translation in the ego frame was:

* forward 1.7200 m (configured 1.7200),
* left ~2.6e-16 m (configured 0),
* up 1.4000 m above the ego origin; camera world z 1.7362 m over a road at z 0.021 m, i.e.
  about 1.715 m above the road (configured 1.7178 m, a 2.6 mm static-suspension difference),
* camera rotation relative to the ego: identity; forward/left axis errors 0.000 deg.

Three coloured markers were placed at known world points on the declared lane geometry
(x = -3.5, -1.75, 0.0 at y = -292 m). Their image centroids were 313.1, 639.5 and 965.9 px;
the production pinhole projection predicts 314, 640 and 966 px. The projection error is at most
1 px. There is no camera lateral offset, yaw, pitch or principal-point error large enough to
explain 0.12 m. The full measurement is in `camera_mount_markers/camera_measurement.json`; the
marker frame is `camera_mount_markers/frame_00.png`.

## 2. The model output, not the projection, carries the bias

Nine static poses were captured: centre, left (+0.5 m) and right (-0.5 m) at y = -300 and
y = -280 m (six calibration poses), plus x = -2.0, -1.5 and centre at y = -260 m (three held-out
validation poses). Each pose has five fresh 1280x720 frames after a three-second settle, with the
vehicle braked.

For each pose the real corridor model was run offline and its nearest metric centre was compared
with the map lane at the same forward distance:

| pose | true lateral (map, +left) | model lateral | raw error |
| --- | --- | --- | --- |
| centre y=-300 | 0.000 | +0.0934 | +0.0934 |
| centre y=-280 | 0.000 | +0.0939 | +0.0939 |
| left y=-300 | -0.500 | -0.3770 | +0.1230 |
| left y=-280 | -0.500 | -0.3779 | +0.1221 |
| right y=-300 | +0.500 | +0.5807 | +0.0807 |
| right y=-280 | +0.500 | +0.5822 | +0.0822 |

The error is always positive (model left of map) and nearly constant. The model is not
sign-flipped and not unstable. A fit `model = 0.9589 * true + 0.0992` describes the six poses;
the residual after subtracting the constant 0.0992 m is at most 0.024 m.

The pixel-space comparison gives the same picture. The model pixel centre is about 14 px left of
the map-lane projection at the near rows; the per-point pixel error fits `-1 px - 137 px*m /
forward`, i.e. a lateral shift equivalent to about 0.117 m, not a constant pixel offset. The model
corridor is also slightly narrower than the 3.5 m lane, and its left boundary extends into the
left same-direction lane while its right boundary stops near the yellow centreline. The
`ego_corridor` head is a drivable-corridor head, not a lane-centre head on this multi-lane road.

A static overlay and the probability maps are in `camera_mount/` and `camera_mount_markers/`.

## 3. The controller is not the cause

A default-off diagnostic mode replaced the model lane with the exact declared map lane in the
current vehicle frame and ran the unchanged real planner/controller on the real vehicle. This is
a synthetic-reference diagnostic, not acceptance evidence.

| run | initial lateral | entry into +/-0.1 m | sustained | opposite peak | late median (15-17.5 s) |
| --- | --- | --- | --- | --- | --- |
| reference centre | 0.000 | 0.01 s | 17.5 s | 0.000 | 0.000 |
| reference left | +0.500 | 3.94 s | 14.86 s | -0.0487 m | -0.0001 m |
| reference right | -0.500 | 3.95 s | 15.25 s | +0.0487 m | 0.0000 m |

With an accurate reference the controller converges symmetrically, has about 4.9 cm of
overshoot and no steady-state bias. The controller and vehicle are not the cause of the closed-loop
offset. Details: `reference_isolation.json`; run records in `diag-ref-*`.

## 4. Root cause

The `ego_corridor` model output places the ego-lane centre about 0.10 m to the left of the
declared map lane. The bias is constant across three lateral positions and three longitudinal
positions and is already present in the pixel corridor. The camera mount and the pinhole
projection are independently correct, and the controller tracks an exact reference with no
steady-state error. The bias is therefore in the perception output (corridor definition / model),
not in the camera geometry, the projection, the pose clock or the controller.

## 5. Minimal fix

A fixed lateral calibration of **-0.0992 m** is applied to the road-only lane result (centreline
and both boundaries; the lane pose scalars are recomputed). It is derived only from the six
static calibration poses. The three held-out poses were not used in the fit:

| held-out pose | true | raw model | calibrated | calibrated error |
| --- | --- | --- | --- | --- |
| centre y=-260 | 0.000 | +0.0953 | -0.0039 | -0.0039 |
| x=-2.0 y=-260 | -0.250 | -0.1586 | -0.2578 | -0.0078 |
| x=-1.5 y=-260 | +0.250 | +0.3622 | +0.2630 | +0.0130 |

The worst held-out residual is 0.013 m. The fix is a perception-output calibration, not map
feedback: no map error enters steering, the evaluation centre is unchanged, and the calibration
is logged in every frame and run manifest. It is enabled only in the authorised road-only mode;
legacy modes are untouched. The value is not derived from the final closed-loop error.

The 4% scale nonlinearity of the model is left uncorrected because the constant offset already
explains the closed-loop bias and because a scale correction fitted on the six poses did not
improve the held-out residuals. The residual scale error is within the 0.1 m acceptance band.

## 6. What was ruled out

* Camera mount, lateral offset, yaw, pitch, height: measured; errors are millimetres or
  sub-pixel, and the marker projection error is <=1 px.
* Projection maths: the pinhole projection matches Webots' rendered markers at known points.
* Pose clock / anchoring: the reference isolation run uses the real planner and controller and
  has no steady-state bias.
* Controller gains / steering: the exact-reference run is symmetric and converges in 3.9 s with
  4.9 cm overshoot; no gain change was needed.
* Stop formula and test-end boundary: unchanged and still pass in all four acceptance runs.
* Map lane centre: unchanged; the evaluation was not moved.

## 7. Instrumentation bug found and corrected

The first post-fix acceptance attempt logged `lane_calibration.enabled = true` but the adapter was
not passed to `run_autonomy_step`: the condition only named the vision-loss and reference
injectors. The trajectory was byte-identical to the pre-fix run. The condition was corrected and a
structural regression test now checks that the calibration adapter is passed. Those first runs were
discarded and are not cited as acceptance evidence.

## 8. Evidence map

* `camera_mount_markers/camera_measurement.json`, `frame_00.png`: Supervisor mount + marker test.
* `static_*`: nine static poses; `static_analysis.json` is the full per-row model/map comparison.
* `calibration_validation.json`: fit and held-out residuals.
* `reference_isolation.json`, `diag-ref-*`: exact-reference controller isolation.
* `tools/`: world generation, probe runner, static analyzer, calibration validation.
