# Group 2 Webots Demo

This directory contains the Webots integration demonstration for the Group 2
autonomous perception and navigation library.

The [city demo](#city-demo-normal-entry) is the normal navigation entry. It runs
lane perception, object detection and tracking, path planning, and vehicle
control in a continuous closed loop through `WebotsAdapter`.

## Requirements

- [Webots R2025a](https://github.com/cyberbotics/webots/releases/tag/R2025a)
- Python 3.12 for the Windows Quick Start below
- A CUDA-capable GPU is recommended for the deep-learning lane backend

## Prepare a Windows checkout

In PowerShell, clone the repository and record the revision you are testing.
If you already have a checkout, run `git rev-parse --short HEAD` from its root.

```powershell
git clone https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2.git
Set-Location 26-S2-Assignment2-Group2
git rev-parse --short HEAD
```

If you downloaded a GitHub ZIP, extract it and open PowerShell in the extracted
folder before continuing with Python setup. Prefer a Git clone for the live
demo because Git applies the required line endings during checkout.

Use a dedicated Python 3.12 environment. With Conda available, run:

```powershell
conda create -n elec5308-a2 python=3.12 pip
conda activate elec5308-a2
python --version
python -c "import sys; print(sys.executable)"
```

If PowerShell reports `Run 'conda init' before 'conda activate'`, open a new
Conda-enabled shell and check that `python --version` reports 3.12 after
activation. You can also use a Python 3.12 virtual environment and invoke its
`python.exe` directly for the commands below.

From the repository root, install and check the runtime dependencies:

```powershell
python -m pip install -e ".[dev,ml]"
python -m pip check
python -c "import cv2, torch, torchvision, ultralytics, deep_sort_realtime; print('Webots runtime imports OK')"
```

The default lane checkpoint is tracked at
`checkpoints/road_perception/inference_fp32.pt`. For an offline launch, stage
the object model `yolo26n.pt` and the traffic-sign checkpoint
`data/gtsrb/traffic_sign_cnn.pt` in the checkout before opening the world.
See the [traffic-sign weights instructions](../../README.md#using-the-pretrained-traffic-sign-weights)
for the verified checkpoint. First-time Webots PROTO downloads also need
network access or a populated cache.

## Webots Python Configuration

Webots must use the same Python interpreter in which the project and its
dependencies are installed.

In Webots, open:

```text
Tools > Preferences > General > Python command
```

Set **Python command** to the full interpreter path printed by `sys.executable`
above. Copy the path from your own environment.

From the project root, verify the interpreter and the installed source path:

```powershell
python -c "import sys; import group2_autonomy.perception.runtime as runtime; from group2_autonomy.perception.runtime import build_integration_perception; print(sys.executable); print(runtime.__file__)"
```

The first path should match Webots' **Python command**. The second should
point to `src/group2_autonomy/perception/runtime.py` in the project folder
containing the world you plan to open. If it points to an older checkout,
re-run `python -m pip install -e ".[dev,ml]"` from the intended project folder
using the same interpreter, then restart Webots.

### Check CPU or GPU inference

The normal demo automatically uses CUDA for the supported perception models
when PyTorch detects a compatible GPU, with CPU fallback.

Before choosing a PyTorch build, run `nvidia-smi` in PowerShell to check the
NVIDIA GPU model, driver version and the CUDA version supported by that driver.
Choose a compatible CUDA build from the
[official PyTorch installation guide](https://pytorch.org/get-started/locally/).
Use a CPU build if the machine has no compatible NVIDIA GPU.

After installation, verify CUDA using the same Python interpreter configured
in Webots. For GPU inference, the check should report `CUDA available: True`.

```powershell
python -c "import torch; print('PyTorch:', torch.__version__); print('CUDA build:', torch.version.cuda); print('CUDA available:', torch.cuda.is_available()); print('Device:', torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU')"
```

## City Demo (normal entry)

1. Open the cloned repository or the folder extracted from the GitHub ZIP.
   In File Explorer, go to `examples` → `webots_demo` → `worlds` and
   double-click `group2_city_demo.wbt`. If Windows does not open it in Webots,
   start Webots R2025a and use **File > Open World...** to open the same file.
2. Press **Play** in Webots. Near the bottom of the left-hand scene tree,
   right-click **`DEF EGO_GROUP2_RED_CAR BmwX5`** and choose **Show Robot Window**.
3. When the Robot Window opens in your browser, wait for
   `WAITING_FOR_DESTINATION`. The BMW is stopped at the bottom centre of the map.
   Choose one of the 11 demo destinations from **Destination** or click its
   **D1–D11** marker on the map.
4. Click **GO · PLAN & DRIVE**. Follow the route and status in the Robot Window.
   The run is complete when it reports `PARKED` at the selected bay.
5. Click **STOP** to end the run early. To start another trip after parking or
   stopping, reset the simulation, press **Play**, and select a destination.

The world selects the normal entry itself with
`controllerArgs ["vision_navigation", "demo"]`; no launcher script and no
environment variable are needed. The native entry supplies the authorisation and
the object, LiDAR, traffic-light and speed-sign channels, the `vision_default`
start pose, the default `dynamic` road-limit profile and the B4 signal-head
layout. The authored grid map is preserved at
`worlds/group2_city_demo_baseline.wbt` for the
lane-change hash chain; see [CITY_DEMO_README.md](CITY_DEMO_README.md) for the
walkthrough and the optional compatibility launcher.

### Windows first-launch troubleshooting

If the console reports `Error downloading EXTERNPROTO` or `Skipped unknown
PROTO`, check that Webots can fetch its R2025a resources. On the lab machine,
PowerShell could reach the download even though Webots could not. As a fallback,
download the [official R2025a assets archive](https://github.com/cyberbotics/webots/releases/download/R2025a/assets-R2025a.zip),
close Webots, and extract the archive directly into
`%LOCALAPPDATA%\Cyberbotics\Webots\cache\assets`. Reopen the world and check
that the vehicles and road assets load.

If startup reports that the junction configuration was generated from a
different base graph, check the navigation graph's line endings from the
repository root:

```powershell
git ls-files --eol -- examples/webots_demo/waypoints/group2_city_navigation_waypoints.json
```

The working-tree column should show `w/crlf`. If it shows `w/lf`, or if you
opened the world from an extracted ZIP and get this error, use a clean Git
clone of the same revision. Keep the original folder for any local edits.
See [Issue #48](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/issues/48).

## Running the corridor and sign-loop smoke tests

1. Start Webots R2025a.
2. Open `examples/webots_demo/worlds/group2_corridor_single_lane_lr_demo.wbt`
   for the first closed-loop smoke test. Then use
   `examples/webots_demo/worlds/group2_demo.wbt` for the sign-loop scenario.
3. Confirm that the ego `BmwX5` uses the `group2_demo` controller.
4. Reset the simulation.
5. Press **Run**.
6. Observe the camera overlay, telemetry window, and controller diagnostics.

Both worlds use a 10 ms `basicTimeStep` and start the ego vehicle with the
`group2_demo` controller. Check the installed world's step setting before
scoring a recorded run.

To record a passive scoring trace on Windows, set an unused output path in the
terminal before launching Webots from that same terminal:

```powershell
$env:ELEC5308_SCORING_TRACE = 'C:\path\to\corridor_01.jsonl'
```

The controller writes one JSON record per completed control cycle. The trace
does not contain simulator ground truth for collisions, road departures, or
traffic-rule violations; those require separate test annotations. See
[`docs/scoring.md`](../../docs/scoring.md) for inputs and the scoring command.
For a step-by-step local testing guide, see
[`docs/scoring_quickstart.md`](../../docs/scoring_quickstart.md).

## Lane-Detection Backends

The demo supports three interchangeable lane-detection backends while preserving
the same `LaneResult`, Planner, and Controller interfaces.

### Multi-Task Ego-Corridor Backend (Default)

The default backend uses the three-head ResNet18-UNet road-perception model.
It derives the driving centreline from the predicted `ego_corridor`, rather
than requiring two visible lane markings or assuming a fixed lane width. This
is the recommended path for curves, missing road markings, and one-sided dashed
markings.

With the configuration variables unset, the demo:

- loads `checkpoints/road_perception/inference_fp32.pt`;
- automatically selects CUDA when available, otherwise CPU;
- extracts robust outer corridor boundaries and their centre trajectory;
- returns the same metric `LaneResult` expected by the existing planner.

Optional overrides may still be set before starting Webots:

```powershell
$env:GROUP2_LANE_DEVICE = "cuda"
$env:GROUP2_LANE_CHECKPOINT = "checkpoints/custom_lane.pt"
$env:GROUP2_LANE_FALLBACK_WIDTH_M = "3.5"
```

Start Webots from the same terminal when using environment-variable
overrides so that the controller inherits them.

Supported configuration variables are:

| Variable | Default | Meaning |
| --- | --- | --- |
| `GROUP2_LANE_BACKEND` | `multitask_corridor` | Select `multitask_corridor`, `deep_learning`, or `classical` |
| `GROUP2_LANE_CHECKPOINT` | `checkpoints/road_perception/inference_fp32.pt` | Selected model checkpoint |
| `GROUP2_LANE_DEVICE` | automatic | Select `cpu`, `cuda`, or automatic device selection |
| `GROUP2_LANE_FALLBACK_WIDTH_M` | `3.5` | Last-resort width for single-boundary reconstruction |

### Classical Backend (Optional)

The classical OpenCV detector remains available as a comparison, debugging,
and compatibility backend, but is no longer the standard Webots path.

Select it explicitly with:

```powershell
$env:GROUP2_LANE_BACKEND = "classical"
```

Restore the default deep-learning workflow with:

```powershell
Remove-Item Env:GROUP2_LANE_BACKEND -ErrorAction SilentlyContinue
Remove-Item Env:GROUP2_LANE_CHECKPOINT -ErrorAction SilentlyContinue
Remove-Item Env:GROUP2_LANE_DEVICE -ErrorAction SilentlyContinue
Remove-Item Env:GROUP2_LANE_FALLBACK_WIDTH_M -ErrorAction SilentlyContinue
```

## Lane Checkpoint

The expected default checkpoint is:

```text
checkpoints/road_perception/inference_fp32.pt
```

The checkpoint is an inference-only artifact exported by the separate
road-perception training repository. Checkpoints are ignored by this repository,
so copy the validated artifact into the path above before running Webots. If it
is missing or incompatible, the loader raises an explicit error instead of
silently falling back to another detector.

The validated checkpoint uses:

- architecture: ResNet18 encoder with U-Net decoder;
- heads: `lane_marking`, `ego_corridor`, and `road_edge`;
- output: independent one-channel sigmoid probability maps.

The checkpoint loader validates model metadata and loads the state dictionary
strictly. Selecting the deep backend with a missing or incompatible checkpoint
raises an explicit error instead of silently falling back to the classical
detector.

## Ego-Corridor Geometry

The neural network predicts an ego-driving corridor directly. It does not read
simulator road-width ground truth and does not require both painted boundaries.

The deep lane pipeline:

1. thresholds and closes small holes in the ego-corridor probability map;
2. selects the road component connected to the bottom of the camera image;
3. robustly fits its outer left and right boundaries;
4. computes the midpoint trajectory between those outer boundaries;
5. projects the trajectory onto the ground plane using camera metadata;
6. returns the existing vehicle-local `LaneResult`.

The previous single-head `deep_learning` backend remains selectable for A/B
comparison and still uses dynamic/recent width estimation when one marking is
missing.

Vehicle-local points use `(forward_m, lateral_m)` coordinates. Simulator
differences are isolated behind adapters that provide the shared camera
metadata contract.

## Closed-Loop Pipeline

The primary demonstration uses the following data flow:

```text
Webots camera and vehicle sensors
              |
              v
        WebotsAdapter
              |
              v
 BaselinePerceptionPipeline
     |                  |
     v                  v
Lane backend     Object detection/tracking
     |                  |
     +---------+--------+
               |
               v
          BasicPlanner
               |
               v
         BasicController
               |
               v
         WebotsAdapter
               |
               v
          Webots vehicle
```

`BaselinePerceptionPipeline` accepts either lane backend through dependency
injection. `BasicPlanner` and `BasicController` consume the same shared result
types regardless of which backend is selected.

`WebotsAdapter` remains the only component that imports or communicates with
Webots-specific APIs. Core perception, planning, and control modules remain
simulator-independent.

## Current Demo Configuration

The current controller source defines these defaults:

- cruise speed: `25.0 m/s`;
- minimum speed: `1.0 m/s`;
- fallback speed: `0.0 m/s`;
- radius speed floor: `15.0 m/s`;
- minimum reliable lane confidence: `0.30`;
- object confidence threshold: `0.30`;
- object-detection interval: `0.0 s`.

These are implementation defaults, not validated safety limits. Record the
actual values used for each scored run.

When reliable lane information is unavailable, `BasicPlanner` sets the target
speed to zero. The controller then removes throttle and applies braking.

The planner may also request a safe stop when a tracked object is sufficiently
close. A `SAFE STOP` indication with valid lane confidence can therefore be
correct obstacle-response behaviour rather than a lane-perception failure.

## Diagnostic Output

Diagnostics are printed approximately once per simulation second:

```text
Diagnostics: frame=... lane=... waypoints=... detections=... target_speed=... m/s speed=... m/s steering=... throttle=... brake=...
```

Tracked-object diagnostics may also include:

```text
object: vehicle ID=... conf=... distance=...m
```

These values confirm that lane perception, object perception, planning, speed
control, and steering are active during the same closed-loop run.

## Expected Vehicle Behaviour

A successful run should behave as follows:

1. the adapter reads the front camera and vehicle state;
2. the selected lane backend returns vehicle-local lane geometry;
3. object detection and tracking run at the configured interval;
4. the planner produces a local path and safe target speed;
5. the controller regulates steering, throttle, and braking;
6. the vehicle follows the intended lane;
7. lost lane information or a close obstacle produces a safe stop.

For final validation, run the demo continuously for at least 30 to 60 seconds,
confirm that the vehicle remains on the intended road segment without
collision, and record a short backup video.

## Adapter Smoke Test

`controllers/group2_demo/adapter_smoke_demo.py` is retained as a minimal
diagnostic fallback. It tests Webots camera and vehicle-state input together
with actuator output independently of the full perception-planning-control
pipeline.
