# Webots city runtime acceleration and profiling

The Windows Task Manager overall **CPU/GPU percentages are not a performance
target**. Webots physics/controllers are synchronized at every basic step;
a bottleneck on one CPU core or one controller can leave total usage under
30%. GPU 3D/rendering and CUDA/compute are different performance engines.

## Current implementation

* The physics/steering controller still runs every 10 ms.
* The camera/YOLO/road network run on new 50 ms frames (20 Hz).
* Visual overlays are shown at 10 Hz.
* The normal-mode truth Supervisor publishes at 50 ms intervals, and now
  caches per-actor *field handles* rather than scene positions. The current
  position, rotation, velocity, and DEF existence are still read each
  published sample; node replacement invalidates the field cache. Test/fault
  scenarios retain their original uncached read semantics.
* `GROUP2_ACCELERATOR=auto` (default) explicitly uses CUDA device 0 for
  YOLO and the DeepSORT MobileNet appearance embedder **if CUDA is available
  to the Python interpreter running the Webots controller**. The lane model
  already uses that interpreter's CUDA by default. This does **not** change
  model precision or YOLO 1280 input. `cpu` forces YOLO+DeepSORT to CPU for
  a controlled baseline; `cuda` fails at startup if PyTorch has no CUDA.

If CUDA is available, the GPU should receive more useful model work, but
**GPU utilization and speedup depend on the GPU, memory bandwidth and the
slowest Webots controller**. Transferring DeepSORT to CUDA can occasionally
be *slower* due to small-batch overhead. Compare both modes on the same
route before keeping GPU auto.

## Verify the actual GPU being used (PowerShell)

Run this from the same Python environment selected by the Webots controller:

```powershell
python -c "import torch; print('torch:', torch.__version__, 'cuda:', torch.cuda.is_available()); print(torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU ONLY')"
nvidia-smi --query-compute-apps=pid,process_name,used_gpu_memory --format=csv
```

The controller prints `[performance] YOLO device= ... DeepSORT GPU embeddings= ...`
at startup. GPU compute process can appear as `python.exe`, separate from
`webots.exe` (GPU rendering).

To test two acceleration modes: **close Webots first**, then in the PowerShell
window that launches Webots:

```powershell
$env:GROUP2_ACCELERATOR = "auto"
$env:GROUP2_PROFILE_STEPS = "1"
$env:GROUP2_PROFILE_DIR = "$PWD\webots_perf"
New-Item -ItemType Directory -Force $env:GROUP2_PROFILE_DIR | Out-Null
# launch Webots from this same shell, and run the city demo
```

After a fixed ~15-30 simulation seconds, stop the run. Repeat with
`$env:GROUP2_ACCELERATOR="cpu"`. Compare the two
`profile_group2_demo_steps.jsonl` files **and**
`profile_lane_change_truth_steps.jsonl` files, ideally using
`python docs/perf-evidence/analyze_step_profile.py --run-dir <your-run-dir>`.

Inspect in this order:

1. **`sim_per_wall`**, actual simulation seconds per wall second (the goal).
2. **`truth.actor_reads` / `truth.snapshot`**, whether Supervisor is
   gating the main controller.
3. **`driver.step`**, time spent waiting on Webots/other controllers.
4. **`perception.lane`, `perception.yolo`, `perception.tracker`**,
   including per-call mean and p95, not only mean per physics step.
5. CPU per-core utilization; GPU *CUDA/Compute* (not only 3D utilization).

The original 2026-10-22 baseline measured ~0.29x sim/wall **before later
improvements**. It is not a claimed speed for the current branch.

Do not reduce camera frequency or disable traffic-light, LiDAR or lane-change
safety checks merely to improve the utilization number. Increase Webots
simulation speed using Fast mode, reduce scene rendering quality where
appropriate, and close extra GPU-heavy apps only after identifying a
rendering bottleneck. Physical GPU utilization cannot be forced by adding
CPU workers to a synchronized simulation loop.



## One-time 58-car static parking snapshot (normal city only)

The generated city places the 58 `GRID_PARKED_001` to `058` Simple
vehicle PROTOs as fixed scenery, with no physics-based traffic script. To
remove 58 unnecessary getFromDef/getField/getVelocity calls on *every*
50 ms broadcast, the normal non-test Supervisor now reads all parked
poses and velocities **once at the first complete snapshot**, checks all
are stationary, and caches the five numeric fields for subsequent packets.
Each new packet still has a fresh publisher timestamp and sequence, and
still checks the scene vehicle registry through SceneInventoryCache.
This is **not** live motion sensing, only a fixed-scene optimization.

Automatic guardrails: this mode is enabled only for the exact 58 city
`GRID_PARKED` DEFs, disabled under `LANE_CHANGE_TEST_MODE=1`, and is
permanently disabled for the episode when root topology changes, the
registered inventory becomes incomplete, or simulation time goes backwards.
A moving car present *at first read* also prevents caching. Test/fault
scenarios continue to read actual current actor poses every physics step.

Important limitation: modifying the *position of an existing parked car*
without changing the scene topology will not automatically update its
cached pose. If you add live traffic, a moving parked car or runtime
repositioning, set `GROUP2_STATIC_PARKED_CACHE=0` in the PowerShell
that launches Webots. Restart the controller after editing the world.

Use the existing `GROUP2_PROFILE_STEPS=1` profiler to verify that
`truth.actor_reads` mostly disappears from normal-mode windows, while
`truth.static_actor_reuse` appears. The result depends on your machine.



## Amber permission tightened for the 2-second phase

The navigation-enabled Webots Demo now permits a *new* yellow/amber/orange
observation only if the **front-bumper-to-stop-line gap is <=4 m**, the car
will cross that line within **0.5 s** at its current speed, speed is at
least 3 m/s, and it is already too close for a comfortable stop. At >4 m,
the yellow latches the same stop as RED; existing stop latches are never
released by a yellow permission. This replaces the previous braking-distance-
only check, which could treat a yellow ~23 m away as permissive at 10 m/s.

These limits reduce but cannot guarantee zero red-light crossings: a colour
first detected in the final instant of yellow and real-world braking
dynamics still require a Webots timing/line-crossing test. Do not treat
this code-side change as a verified road-safety guarantee.



## 2026-10-31 measured runtime follow-up

The user measured 0.312x at YOLO 1280 and 0.253x at YOLO 960 in separate
runs. Per-inference YOLO timing was essentially unchanged (~24.5 ms vs
~24.7 ms); slower 960 overall was dominated by increased driver.step
synchronization wait, not by YOLO. Therefore default 1280 is retained,
pending perception-quality evaluation.

Static 58-parked-car city: `truth.inventory` caused occasional 347-418 ms
spikes while refreshing every 0.5 simulated seconds. The deep-inventory
scan now runs every **2.0 simulated seconds** only in fixed-city mode
(with static pose cache enabled and the exact 58 actor DEF registry).
Root child count is still checked on every publication; dynamic/fault
testing retains the original 0.5 s scans. For interactive scene edits or
nested dynamic spawns, set `GROUP2_STATIC_PARKED_CACHE=0`, or restore 0.5 s
with `GROUP2_STATIC_INVENTORY_AGE_S=0.5`.

Optional CUDA FP16 mixed-precision inference for the ResNet18-U-Net
corridor model can be enabled with `GROUP2_LANE_AMP=1` **only when CUDA is
available**. The default is 0 (original FP32 inference). Model weights
remain FP32 and only the forward pass runs under torch.autocast; the
probability maps handed to lane geometry are FP32. Compare lane accuracy
and safety behavior (especially turns and lane changes) under identical
Webots conditions, and restore 0 if it changes perception quality or causes
device errors. Speedup is **not yet measured**.


## Opt-in 25 ms city world: target 0.8–0.9x (experimental)

The original `group2_city_demo.wbt` intentionally remains at 10 ms (100 Hz).
An **opt-in** fast scene changes only the WorldInfo `basicTimeStep` to
25 ms (40 Hz). The camera and LiDAR still sample every 50 ms (20 Hz);
the 1280×720 camera and YOLO 1280 letterbox input are unchanged.

Run from the repository root:

```powershell
python examples/webots_demo/tools/make_fast_city_world.py
python -m pytest tests/unit/test_webots_fast_city_world.py -q
```

Open `examples/webots_demo/worlds/group2_city_fast_25ms.wbt` in Webots.
Do not commit the generated world or overwrite the original; regenerate after
edits using `--force`. The default 10 ms scene is the safety baseline.

Profile one identical route for 15–30 simulated seconds in each world.
**Launch Webots from the same PowerShell session** so the environment is
inherited:

```powershell
$env:GROUP2_ACCELERATOR = "auto"
$env:GROUP2_TRAFFIC_DEBUG = "0"
$env:GROUP2_DISPLAY_PERIOD_MS = "200"
$env:GROUP2_PROFILE_STEPS = "1"
$env:GROUP2_PROFILE_DIR = "$PWD\webots_perf_fast_25"
New-Item -ItemType Directory -Force $env:GROUP2_PROFILE_DIR | Out-Null
# Launch your installed webots executable from this PowerShell, then open the fast .wbt
```

After closing the simulation:

```powershell
python docs/perf-evidence/analyze_step_profile.py --run-dir "$env:GROUP2_PROFILE_DIR"
```

Compare `sim_per_wall` (actual run speed), `driver.step`, 
`perception.lane`, `perception.yolo`, `truth.inventory` and
`render.overlay`. 0.8–0.9x is a **target, not a measured result**.
Reducing the physics/control rate can change stopping distances and cornering:
do not merge the fast configuration into the default world unless the
red/amber/green, STOP, intersection, obstacle and lane-change closed-loop
tests all pass. If speed remains low, use the profile to determine the actual
bottleneck instead of blindly reducing detector resolution.
