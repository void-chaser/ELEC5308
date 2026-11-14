# A2 perception confirmation

`BaselinePerceptionPipeline` retains YOLO -> DeepSORT -> distance estimation.
YOLO candidates default to confidence 0.30. The Webots demo already uses 0.30.
No Faster R-CNN runtime integration was added.

## Hazard relevance

`HazardFilter.filter(frame, detections, lane)` returns the control subset;
`PerceptionResult.detections` still contains all detections for visualisation.
`hazard_detections=()` means no relevant obstacles; `None` means a legacy
producer has not supplied a filtered subset. Traffic lights are excluded from
the perception hazard subset.

Planning code is outside this change's scope and remains unchanged. The planner
owner must explicitly consume `hazard_detections` instead of raw `detections`
for obstacle-speed decisions. Until that integration is made, the existing
planner still uses raw detections and side detections may still cause braking.

The filter reuses the lane detector's calibrated bottom-centre ground projection
and coordinate convention (forward metres, positive lateral left). Reliable
boundaries supply lane centre and half width, otherwise the centreline is used
with a default 1.75 m half width. Without reliable lane geometry the corridor
is straight ahead. Vehicle margin is 0.25 m; pedestrian margin is 1.5 m.
The minimum candidate confidence is 0.30. Pedestrians near the lane therefore
remain relevant even at low confidence. Geometry, rather than confidence alone
or track longevity, rejects distant wall candidates and side-lane vehicles.

These are configurable heuristics requiring simulator validation. The existing
projection accepts points only within 30 m forward and 8 m lateral, uses a flat
road and camera calibration, and cannot establish an object's true ground
contact from a false bounding box. Without perspective metadata the filter
conservatively admits road users; it cannot promise side-lane
rejection in that case. There is no motion prediction for crossing pedestrians.

## Sign confirmation

The single-frame `TrafficSignPipeline` and recognizer remain compatible raw
candidate processors. The combined perception pipeline applies an injectable
`TrafficSignTracker` before sign-distance estimation and planner consumption.
Consumers that use the raw processor directly must also apply this tracker.

Tracks associate by greedy descending IoU, independently of classification,
with one detection per track per update and an IoU threshold of 0.20. Each track
retains five observations including unknowns. Confirmation requires at least
three observations supporting the winning label, a majority fraction of 0.60,
and winning-label mean confidence of at least 0.60. Unknown observations count
against consistency but never win. Until confirmation, output is `unknown_sign`
with the current box retained for debugging and distance estimation. Outputs
use the current box and distance, never a stale detection.

Tracks expire after more than two missed processing calls. No conditions are
emitted for absent signs. `reset()` clears all track history; decreasing frame
timestamps reset the combined pipeline's tracker automatically. Explicitly
reset or recreate the pipeline for episodes whose timestamps do not decrease.
All thresholds are configurable through the injected tracker. Association is
not robust to very large frame-to-frame motion or overlapping nearby signs.

Planner speed-limit memory remains unchanged after signs leave view. Its
existing illustrative mapping is 30/50/60/80 -> 3/5/6/8 m/s, not km/h conversion.

## Runtime and operations

The shared runtime now adds traffic-light state recognition and YOLO sign-box reuse with colour fallback geometry validation.

## PR review corrections (2026-10-12)

Safety signs still trigger on the first observation at confidence >= 0.60.
The hold is renewed by each confident STOP/no-entry observation and released
following three fresh associated updates without such evidence. Unknown or
low-confidence observations also consume this bounded hold. Once released,
ordinary classifications require the existing three-of-five confirmation;
historical safety votes cannot reactivate the hold. Missing signs emit nothing
and existing track expiry still applies. This bounds a single false positive;
a consistently confident false prediction still requires classifier improvements.

Hazard projection failure now conservatively retains the road user. This covers
above-horizon, out-of-range and non-finite projections, and invalid calibration.
Unknown/non-finite ranges remain in the hazard subset with distance_m=None;
no distance is invented. Planning must explicitly handle unlocalized hazards.
This conservative fallback can admit side objects when geometry is unavailable.

TrafficCondition gains optional observed_at and is_fresh fields at the end of
its existing constructor. The combined pipeline stamps actual inference time.
Cached signs retain their stabilized state with is_fresh=False. Cached lights
are unknown with confidence zero and is_fresh=False, retaining the original
observed_at. Thus the current PerceptionResult timestamp cannot disguise an old
signal as a newly observed green/red. Cached observations add no tracker votes.

## Stop-line distance

PerceptionResult.stop_line_distance_m is an optional current-frame forward
metric distance from the camera ground origin to the near edge of a candidate
stop marking in the ego lane. It is separate from TrafficCondition.distance_m,
which denotes sign/object distance. Consumers must account for camera-to-front-
bumper offset when computing a stopping target. No particular traffic light or
junction is assigned to the marking; route/signal ownership and control remain
with the planning/navigation owners.

StopLineDetector is injected into BaselinePerceptionPipeline and runs on every
current RGB frame, including frames where object inference is cached. It uses
existing OpenCV and the existing flat-ground projection; no ML dependencies
or planner/controller changes are introduced. Recordings include the distance.

The conservative baseline requires perspective calibration and left/right lane
boundaries of confidence >= 0.30, with finite geometry covering the projected
forward distance. White pixels use HSV saturation <= 60 and value >= 180.
Candidates must be filled (>= 50% contour area), broad (>= 15% image width and
12 pixels), thin (width/height >= 6; height <= 8% image height), and unclipped.
They must span the lane centre and >= 60% of the lane width. Nearby centre-
crossing stripes spanning >= 30% of lane width within 4 m make the output
ambiguous (e.g. a crosswalk), so the detector returns None. These thresholds
reject small white objects, vertical lane markings and repeated road stripes;
they are heuristic defaults, not measured real-world accuracy.

Missing calibration, unreliable lanes, absent/clipped/out-of-range or ambiguous
markings return None; old distances are never carried forward. Projection is
limited to the existing 30 m forward/8 m lateral extent and assumes a flat road.
Worn/occluded/angled lines, crosswalks and other white road markings may cause
misses or false positives. Camera mounting/calibration and simulator images
still need validation by the integration owner. Webots closed-loop execution
is outside this perception patch; no end-to-end validation is claimed.

## Target-lane vehicle gaps for lane changes

`TargetLaneGapEstimator` is a perception-side interface for assigning vehicles
to a selected adjacent lane and reporting `nearest_front_gap_m` and
`nearest_rear_gap_m`. It deliberately does not create a
`TargetLaneObservation`: the lane/road owner must provide target-lane boundaries,
geometry validity, current ego-relative target-lane offset and crossing
permission; the planning/integration owner selects the target lane and combines
those values with the gaps.

Pass a `TargetLaneCorridor` with left and right metric boundaries in the
vehicle frame (origin at the ego vehicle, positive forward and positive left),
not the current ego-lane `LaneResult`. Every front detection's `distance_m` and
`lateral_bounds_m`, every rear observation, and both certified observation
ranges must use that same origin. Do not pass camera-relative detections to the
estimator. Pass all current **ego-frame** `PerceptionResult.detections`, not the
ego-lane-only `hazard_detections`.

The current Webots camera sits 1.72 m forward of the vehicle origin. Its
`GroundPlaneDistanceEstimator` reads `camera_forward_offset_m` from frame
metadata and adds it to camera ground depth before publishing `distance_m`.
For example, a contact projected 10 m ahead of that camera has
`distance_m=11.72` m in the vehicle frame. The target-lane corridor is checked
at **x=11.72 m**, and a 1 m `front_bumper_offset_m` gives a 10.72 m bumper
clearance if that vehicle is the nearest one. Do not add the camera offset a
second time in `TargetLaneGapEstimator`. A different producer must perform its
own camera-to-vehicle transform, including any lateral displacement, before
calling the estimator. The estimator uses each vehicle's forward position to
interpolate curved lane boundaries and choose the nearest associated vehicle.
Rear observations follow the same rule with a signed negative forward
coordinate. The monocular bounding-box contact point is only a proxy for the
other vehicle's physical edge; camera calibration and range error still need
validation in the target Webots scene.

`front_observed_to_m` and `rear_observed_to_m` must be certified observable
distances for the target lane, including current sensor validity and freshness.
A camera's nominal range or an empty detection list alone does not establish
free space. The returned finite value is the smaller of the nearest associated
vehicle distance and the observed range, after the bumper offset. Thus an
empty but genuinely observed 20 m corridor reports a 20 m clearance lower
bound, not infinity. Invalid target geometry, a missing observation range or
an unlocalised front vehicle yields `None` for the affected side.

The current Webots adapter supplies only a front camera. It does not supply
rear observations or certified rear coverage, so `nearest_rear_gap_m` must
remain `None` in that demo. A future rear/side sensor must transform vehicle
positions into the ego frame and report the nearest observed vehicle edge;
the simulator integration owner must supply and validate its coverage. The
existing lane-change planner rejects a missing rear gap. No live lane-change
integration or rear sensing is claimed by this module. The planner also uses
fixed distance thresholds and does not assess rear closing speed or time to
collision.
