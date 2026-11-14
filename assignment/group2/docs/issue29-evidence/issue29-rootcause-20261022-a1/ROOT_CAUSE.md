# Issue #29 — root cause of the false obstacle stop at the end of normal_F_left

Run id: **issue29-rootcause-20261022-a1**
Branch: `fix/issue29-lane-change-obstacle-stop` (base `upstream/main` = 2d4dfc5)
All numbers below come from this round's own artefacts (see *Reproduce*).

## 0. Answer first

The stop is **not** the lane-change gate and **not** the YOLO detector. It is a
**monocular range-model calibration error in decision space**:

1. the Webots adapter publishes `camera_height_m = 1.40`, but that number is the
   camera height **above the vehicle origin**, not above the road; the camera is
   **1.7178 m** above the asphalt;
2. `GroundPlaneDistanceEstimator.distance_m` is measured **from the camera**,
   while `BasicPlanner._obstacle_overlaps_path` indexes a path whose origin is
   **the vehicle origin** — a **1.72 m** forward bias that is never applied.

Both errors push `distance_m` **down**: 4.877 m is reported for an object that
is really **7.64 m** ahead of the vehicle origin. Because
`stop_distance_m = 5.0` (`basic_planner.py:59`, test at `basic_planner.py:1444`),
the reported 4.877 m ≤ 5.0 m ⇒ `_speed_from_obstacles` returns **0.0** ⇒
`target_speed_mps = 0` ⇒ the lane change can never finish.

**Fixing the camera height alone already removes the stop** (5.924 m > 5.0 m ⇒
4.619 m/s). Fixing height **and** the camera-to-origin offset gives the correct
**7.644 m** (truth 7.716 m, error −0.9 %) and a speed limit of **13.219 m/s**.

The corridor verdict (`_obstacle_overlaps_path`) stays **True** for this object
even after both fixes. That is a *second*, independent and much smaller defect:
the bounding-box lateral extent is projected at the *nearest* range, which for a
4.5 m long car seen along its side compresses the lateral interval by ~1.13 m
towards the ego axis. Section 4 quantifies it and section 6 states what it means
for the acceptance criteria.

## 1. Measurement (A1) — real camera extrinsics

Method: a one-shot Supervisor probe (`probe/issue29_camera_probe.py`, driven by
`probe/run_camera_probe.py`) ran the **committed** world with the ego frozen at
the exact r3c stop pose (`t = 32.37 s`: position `(-154.857394, -67.987546)`,
heading `1.723526697672968`). The committed world was **not** modified (source
sha256 `a9de04d7…` before and after, identical to the r3c run); a temporary copy
was created in `examples/webots_demo/worlds/` and deleted again
(`probe/run.json: temporary_world_removed = true,
temporary_controller_removed = true`, no leftover `webots*` process,
workstation lock released).

| quantity | measured | adapter publishes (`adapter.py:105-106`) | error |
|---|---|---|---|
| camera height above road (z = 0.021, `GRID_ASPHALT`) | **1.7178 m** (world z 1.7388) | 1.40 m | **−0.3178 m (−18.5 %), ratio 1.227** |
| camera pitch (optical axis vs ego x) | **0.0 rad** (|pitch| < 3e-19) | 0.0 rad | none |
| camera yaw vs ego x | 0.0 rad | 0.0 rad | none |
| camera forward offset from ego origin | **1.7200 m** | 0 (not modelled at all) | **−1.72 m in the path frame** |
| camera lateral offset | 2.6e-14 m | 0 | none |
| mount | `sensorsSlotTop` = `Pose { translation 1 0 1.45 }` (BmwX5.proto) + world `Camera { translation 0.72 0 -0.05 }` (`group2_city_demo.wbt:7425-7450`) | — | — |
| horizontal FOV / resolution | 1.0 rad / 320 × 180 (`camera.fov_rad`) | from `camera.getFov()` | none |
| focal length | 292.878 px (square pixels) | — | — |

The ego node origin is the **rear axle** (`BmwX5` collision union spans
x ∈ [−0.48, 3.68] around the node origin, half width 0.865 — the same 0.865 as
`BasicPlanner.VEHICLE_HALF_WIDTH_M`). So `distance_m` and the planned path do
not share an origin: they are 1.72 m apart along the heading.

### 1.1 The parked car, in the ego frame (A2)

`GRID_PARKED_006` = `TeslaModel3Simple` at world `(-158.75, -61.0, 0.4)`,
`rotation 0 0 1 1.5708` (`group2_city_demo.wbt:3259-3264`). Body/collision box
read statically from the proto
(`https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/vehicles/protos/tesla/TeslaModel3Simple.proto`,
boundingObject `Box { size 4.5 0.7 1.8 }` in `Pose { translation 1.37 0 0.21,
rotation 1 0 0 1.570796 }` ⇒ 4.5 m along the car axis, 1.8 m wide, underside at
z = 0.26):

| point | forward (ego) | left (ego) |
|---|---|---|
| node origin (= "centre" in the trace) | 7.498 | 2.784 |
| nearest footprint corner | **6.492** | **2.029** |
| far near-side corner | 6.766 | 3.808 |
| far front corner | 11.213 | 3.123 |

The car's ground extent is at **forward 6.49 … 11.21 m**, i.e. **it does not even
exist at the station the planner evaluates (4.877 m)**. The trace's 4.877 m is
the *range model* output, not the object's station.

## 2. The reproduction check

Running the production detector (`YOLOObjectDetector`, yolo26n.pt, conf 0.30,
iou 0.40, imgsz 1280 — `group2_demo.py:104-112`) on the probe frame gives
`bbox = [0.32, 101.09, 115.45, 174.93]`, conf 0.42, and the **production**
estimator turns that into `distance 4.828 m, lateral [0.734, 2.632]`.
The r3c trace recorded `4.877 / [0.740, 2.663]`; inverting the estimator on the
recorded values returns `y_max = 174.08 px, columns [0.05, 115.56]`.
**The probe frame reproduces the recorded measurement to ~1 px / 1 %**, so the
offline decomposition below is valid for the recorded event.
(`a3_decomposition.json → production_detections_on_probe_frame`,
`r3c_at_32_37_s.reconstructed_bbox_from_trace`.)

## 3. Error decomposition (A3)

Each row is applied on its own to the recorded detection; "distance" is the value
`_speed_from_obstacles` compares with `stop_distance_m`.

| # | item | calculation | effect on distance | effect on lateral inner edge | source |
|---|---|---|---|---|---|
| R1 | reference point | actor *centre* (node origin) vs nearest collision face | 7.498 → 6.492 m, i.e. **−1.006 m** of the "35 % short" claim is a reference-point artefact | nearest face is at left 2.029 m, not 2.784 m (−0.755 m) | proto + probe |
| R2 | camera → vehicle-origin offset | `distance` is camera range, path origin is the rear axle | **+1.720 m** (4.828 → 6.548) | none (0.000 m) | probe; `groups2_demo.py:1156` never sets it |
| R3 | camera height calibration | `d ∝ h`: 1.40 → **1.7178 m** (ratio 1.227) | **+1.096 m** (4.828 → 5.924) | 0.734 → **0.901 m** (inner edge) and 2.632 → 3.230 m (outer) | probe; `adapter.py:105` |
| R4 | bbox bottom edge (YOLO) | projected lowest silhouette row 180.94 (clipped at 180) vs detected `y_max = 174.93` → 6.01 px | **−0.391 m** (the detector reports the car nearer than its silhouette) | shifts both bounds inward proportionally | probe frame + YOLO |
| R5 | image truncation | true silhouette columns `[−61.02, 117.30]`, visible `[0.32, 115.45]` ⇒ **61 px clipped** on the left (horizontal half angle 28.65°) | none | outer (far) bound **under-estimated by ≥ 0.58 m**; visible-part centre column 57.9 vs full 28.1 → the whole interval is biased **toward the ego axis** | probe frame |
| R6 | corridor rule | `half_width 1.75 + margin 0.35 = 2.10 m`, station = `distance_m`, then `right >= y-2.1 and left <= y+2.1` (`basic_planner.py:1473-1512`) | — | at the *object's* station the corridor spans `[-2.867, +1.333]`; the true inner edge is 2.029 m ⇒ **0.70 m outside**, the estimated inner edge 0.901 m ⇒ **0.43 m inside** | code + trace |

R2 + R3 together: **4.828 → 7.644 m** (truth 7.716 m for the same visible point,
error −0.9 %).

### 3.1 Which item alone explains the stop

`stop_distance_m = 5.0`, so the *stop* is decided by "reported distance ≤ 5.0".

| variant | distance | > 5.0? | `_obstacle_overlaps_path` | `_speed_from_obstacles` | stop? |
|---|---|---|---|---|---|
| V0 recorded | 4.877 | no | True | **0.000** | **YES** |
| V1 R3 only (measured height) | 5.924 | **yes** | True | 4.619 | no |
| V2 R2 only (offset) | 6.548 | yes | True | 7.739 | no |
| V3 R2+R3 (both fixes) | **7.644** | yes | True | **13.219** | no |
| V4 truth footprint (perfect detector) | 6.492 | yes | True (fail-closed: 6.492 > path end 5.555) / **False** with the path extended along its final tangent | 7.459 / 25.0 | no |

Conclusions:

* **R3 (camera height) alone is sufficient to remove the false stop.** This is
  the calibration defect the issue predicted.
* R2 is a genuine 1.72 m frame error of the same family and must be fixed with it;
  together they give the correct distance to 0.9 %.
* **No calibration fix flips `_obstacle_overlaps_path` to False.** Only the
  truth footprint does, and only when the corridor is also defined beyond the end
  of the remaining lane-change path. The reason is R4+R5+R6: the billboard
  (constant-range) lateral projection is **1.13 m** pessimistic for a 4.5 m car
  seen along its side, and the remaining path (5.555 m) is shorter than the
  object's station.

## 4. Latency of the corridor verdict (why it is not part of the fix)

Interval the planner sees: `[0.901, 3.230]` at station 7.644 m.
Interval the object really occupies at that station: `[2.03, 3.81]`
(and `[2.03, 2.42]` at its nearest cross-section).
The 1.13 m gap on the near side is created by assigning the *front* of the car
(9.2 m away in camera depth) the depth of its *rear* contact point (6.0 m). A
bounding box cannot disambiguate this: the pixel column carries no depth. So the
current rule is *conservative*, not wrong-but-unsafe, and tightening it needs
bbox shape information (mask / bottom-edge geometry), which is out of scope here
and is a detector work item (B4 → new issue, not #29).

## 5. Negative control (A4) — a car that *is* in the target lane

Same pose, same camera model (fixed height + offset), a `TeslaModel3Simple`
placed on the target-lane centre line (`x = -155.25`) ahead of the ego,
projected into the camera, clipped to the image, then fed through the fixed
estimator and the **real** planner functions with the recorded path:

| control | node forward / left | measured bbox | fixed estimate | overlap | `obstacles_mps` |
|---|---|---|---|---|---|
| car 8 m ahead | 7.967 / −0.829 | [149.7, 133.7, 248.6, 172.8] (not clipped) | **7.794 m**, lateral [−1.837, 0.214] | **True** | 13.971 |
| car 6 m ahead | 5.990 / −0.525 | bottom clipped at row 180 | 7.310 m, lateral [−2.194, 0.788] | **True** | 11.551 |
| car 4 m ahead | 4.013 / −0.221 | bottom clipped at row 180 | 7.310 m, lateral [−3.054, 2.877] | **True** | 11.551 |

The control still overlaps and still reduces speed — but **it does not stop at
4 m either**. That is not a regression of this fix; it is the camera's near blind
zone: with the true height the lowest image row sees the ground at
`h / tan(vfov/2) = 1.7178 / 0.30730 = 5.59 m`. Any object closer than 5.59 m has
its ground contact **below the frame**, so the bbox bottom saturates and the
reported distance saturates at ~5.65 m. With the *wrong* height (1.40 m) the
saturation was 4.56 m — i.e. **below** `stop_distance_m = 5.0`, which is the only
reason the 5 m stop rule has ever been reachable in this world.

This is a real, pre-existing coupling that the calibration fix exposes, and it is
a decision the maintainers must make (see section 6). It is NOT silently patched:
no threshold in this repo was changed by the analysis.

## 6. Fix chosen, and the two open decisions

Chosen (phase B), in the order of the issue:

* **B1** — pass the measured extrinsics when the controller builds the adapter:
  `camera_height_m = 1.7178` (camera world z 1.7388346737849 − asphalt z 0.021)
  and `camera_pitch_rad = 0.0` (`group2_demo.py:1156`), with the provenance
  recorded next to the constants. No detector change, no Webots/Supervisor import
  in `src/`.
* **B2** — make `Detection.distance_m` an **ego-frame** quantity in exactly one
  place: the estimator gains an optional `camera_forward_offset_m` (default 0.0,
  so every other adapter is unchanged), the perception pipeline forwards
  `camera_info["camera_forward_offset_m"]`, the Webots adapter publishes the
  measured 1.72 m, and `core/types.py` documents the convention.

B3 (corridor geometry) is **not** applied: the issue authorises it only "if the
misjudgement persists after B1/B2", and the misjudgement (a 0 m/s speed target)
does not persist. B4 (truncation / billboard lateral bias) is recorded for a
separate issue.

Two numbers are **not** changed by this run and need an explicit decision,
because they are safety knobs, not calibration:

1. `stop_distance_m` (in the controller, default `basic_planner.py:59` = 5.0 m):
   with the corrected height the measurable minimum is 5.59 m, so a 5.0 m stop
   threshold is **unreachable** and a lead car would only ever be slowed. Either
   the threshold becomes > 5.59 m (a tightening), or bottom-clipped detections
   are given an explicit near-field semantics (e.g. "ground contact not visible ⇒
   unresolvable ⇒ inhibit"), or the camera is remounted/lower.
2. The ±2.10 m corridor against an ego body of ±0.865 m. The scenario's true
   clearance at this instant is **0.70 m** to the corridor edge and **1.74 m** to
   the ego body, so the current corridor is doing its job; narrowing it (B3)
   would trade a real safety margin for this single case.

Nothing in `src/` gains a Webots dependency; every measurement in this document
is offline or Supervisor-side, and the Supervisor is used only as the oracle.

## 7. Reproduce

```powershell
$py='C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
& $py docs/issue29-evidence/issue29-rootcause-20261022-a1/probe/run_camera_probe.py   # A1 + frame
& $py docs/issue29-evidence/issue29-rootcause-20261022-a1/analysis_a3.py             # A3 base
& $py docs/issue29-evidence/issue29-rootcause-20261022-a1/a3_a4_analysis.py          # A3 table + A4
```

Artefacts: `probe/probe_record.json`, `probe/camera_frame.png`,
`probe/run.json`, `a3_decomposition.json`, `a3_a4_analysis.json`,
`a3_a4_stdout.json`, `commands.log`.
