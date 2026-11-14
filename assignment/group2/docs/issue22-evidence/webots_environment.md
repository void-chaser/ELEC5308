# Issue #22 Webots environment record

## Round 3 current result

The previous no-controller-progress result below is the Round 2 history. In
Round 3, a bounded resource-free M1 run used separate runner/controller
interpreter settings and succeeded: Webots R2025a started the Supervisor and
ego controllers under the existing `elec5308` Python 3.12.14 environment,
advanced to 1.2 s, returned actual camera/GPS/IMU samples, and exited under a
controlled Supervisor quit. See the unique
[T2 run directory](runs/t2-base-smoke-08918892c7ff49f0b4e47b04815fbe56/).
This does not establish that the city scene loads or that channel-42 data is
transmitted and received.
The earlier empty-log failure is not attributed to one specific setting,
because interpreter binding, controller-local runtime configuration, project
world layout, and launch profile were all corrected or made explicit before
this successful run. The new startup-stage records show Python launch,
controller import, device initialization, first step, sensor frames, and
controlled quit.

The current scanner searched only these roots: the installed
`projects` directory, the active Webots hash cache, and the project city
worlds folder. It found 8/9 direct PROTO roots in those scanned paths and 85
unique local dependency files (15,866,098 bytes), with 38 missing and 41
unresolved dependencies. The recursive closure is incomplete and its missing
size is unknown. These results do not claim that every cache location was
searched. Exact root/path results are in the [Round 3 preflight](runs/third-round-preflight-elevated-d9a74a1a96b5450286669324f210c53c/preflight.json).

The existing `elec5308` interpreter was actually used by both M1 controller
processes. Production import probes also passed in that environment, while the
configured `yolo26n.pt` was not found in the checked model locations. No model
initialization is claimed. No package or model was downloaded. The user's
stopped approximately 693 MB official asset archive was not resumed or
bypassed. See the [machine-readable execution matrix](round3_execution_matrix.json)
and [acceptance report](issue22_acceptance_report.md).

## Round 2 runtime and controller interpreter (historical)

- Installation: `C:\Users\ziyan\AppData\Local\Programs\Webots`
- Version: R2025a; `--version` returned exit code 0 and
  `Webots version: R2025a` in [webots_version.json](m1/webots_version.json).
- Hardware/rendering report: OpenGL 4.6, NVIDIA GeForce RTX 4060 Laptop GPU,
  Windows 11 26H2; see [webots_sysinfo.json](m1/webots_sysinfo.json).
- Runner interpreter: `C:\Users\ziyan\miniconda3\python.exe`, Python 3.14.7.
  NumPy 2.5.3 imports. The Webots R2025a `controller` SDK wrapper imports in
  this interpreter when `WEBOTS_HOME`, the SDK's `lib/controller/python`
  directory, and Webots' DLL directory are available. This confirms the SDK
  wrapper import only; the controller process did not progress in the smoke
  world.
- The same interpreter cannot import OpenCV (`cv2`), Pillow (`PIL`), PyTorch
  (`torch`), torchvision, Ultralytics, or `deep_sort_realtime`. Importing
  `group2_demo` stops at `ModuleNotFoundError: cv2`. The repo has its traffic
  sign checkpoint (2,759,573 bytes), lane checkpoint (57,059,653 bytes), and
  multitask checkpoint (57,061,953 bytes), but `yolo26n.pt` is absent. No
  model dependency was downloaded.

The exact Python module probe, file paths/sizes and tracebacks are in
[runs/round2-final-preflight-open-lane/preflight.json](runs/round2-final-preflight-open-lane/preflight.json).

## Local Webots resource closure

The checked-in city world is still bound to world SHA-256
`a9de04d73d5b25c28fe3ced5e4c550bcea432b9e21955a278774e3d63671cf93`, policy
SHA-256 `753648b7b36e66dd4aeb85ff6fe7e9f7adc2dd440f9fb1cc362fef4dcf3a4b84`,
and waypoint graph SHA-256
`e0165de2064c664d39ffd477e5afe8a185d37d1f2771cbefc0d19710d82ec065`. The
installation `projects` / `resources` directories and common Webots cache
locations were checked. None of the nine direct R2025a EXTERNPROTO sources is
present under the installation's `projects` directory:

| Missing direct dependency | Expected local path | Local bytes | Remote / recursive closure size |
|---|---|---:|---|
| `Road.proto` | `projects/objects/road/protos/Road.proto` | 0 | Not measured; source absent |
| `Crossroad.proto` | `projects/objects/road/protos/Crossroad.proto` | 0 | Not measured; source absent |
| `ToyotaPriusSimple.proto` | `projects/vehicles/protos/toyota/ToyotaPriusSimple.proto` | 0 | Not measured; source absent |
| `TeslaModel3Simple.proto` | `projects/vehicles/protos/tesla/TeslaModel3Simple.proto` | 0 | Not measured; source absent |
| `CitroenCZeroSimple.proto` | `projects/vehicles/protos/citroen/CitroenCZeroSimple.proto` | 0 | Not measured; source absent |
| `LincolnMKZSimple.proto` | `projects/vehicles/protos/lincoln/LincolnMKZSimple.proto` | 0 | Not measured; source absent |
| `RangeRoverSportSVRSimple.proto` | `projects/vehicles/protos/range_rover/RangeRoverSportSVRSimple.proto` | 0 | Not measured; source absent |
| `BmwX5.proto` | `projects/vehicles/protos/bmw/BmwX5.proto` | 0 | Not measured; source absent |
| `SickLms291.proto` | `projects/devices/sick/protos/SickLms291.proto` | 0 | Not measured; source absent |

The local recursive scanner found 0 dependency files / 0 bytes. Because every
PROTO source is absent, its transitive EXTERNPROTO, mesh, and texture closure
cannot be inspected or accurately sized from this machine. The minimum known
top-level set is the nine paths above; a local copy must also include their
same-tag recursive PROTO and mesh/image dependencies. Their source URIs point
to Cyberbotics Webots tag `R2025a`. The official offline asset ZIP was reported
as about 693 MB; the previous download was stopped around 138 MB. It was not
restarted, resumed, mirrored, or split into individual downloads in this round.
No Webots world was launched from the checker after it found these missing
resources, because Webots would otherwise attempt to resolve the external
URIs. The per-path scanner output is in the preflight JSON linked above.

## Round 2 bounded base Webots smoke (historical; superseded by Round 3 M1)

A resource-free [smoke world](m1/smoke_world.wbt) contains separate Supervisor
and ego controllers. The ego controller reads actual Camera, GPS, and
InertialUnit devices; the Supervisor records sim time and ego-node state. It
contains no EXTERNPROTO and does not download anything.

| Attempt | Result |
|---|---|
| Restricted `webots.exe` launch from the repository working directory | Immediate exit `3221225506` (`0xC0000022`); no controller rows |
| Elevated headless launch, 25 s limit | Timed out; own process tree terminated; 0 supervisor and sensor rows; stdout/stderr empty |
| Elevated rendered launch, 25 s limit | Timed out; own process tree terminated; 0 supervisor and sensor rows; stdout/stderr empty |
| Headless launch from the installation working directory with 1 s heartbeat, 25 s limit | Timed out; own process tree terminated; no heartbeat, controller rows, or sensor frames |

Commands, process exit codes and captured streams are preserved in the unique
`m1/base-smoke-*` directories. The executable works for `--version` and
`--sysinfo`, but neither rendering mode produced simulation progress. The
cause is unresolved; these results are separate from the missing city assets
and from the earlier city-fetch crash. No further identical smoke retries
were made.

## City and scenario status

The final check-only command was:

```powershell
python examples/webots_demo/tools/run_issue22_scenario.py `
  --scenario examples/webots_demo/scenarios/issue22_city_matrix.json `
  --case open_lane_F_left `
  --output docs/issue22-evidence/runs/round2-final-preflight-open-lane `
  --check-only
```

It returned `BLOCKED`, `runtime_result: NOT_RUN`. Scenario schema, the 58 DEF
IDs from the truth Supervisor's `controllerArgs`, and the permission-filtered
production route check succeeded. Webots CLI access, production Python
imports, `yolo26n.pt`, and the recursive city resource closure blocked a run.
Thus the city scene was not loaded in this round. M2 channel-42 communication,
M3 real empty-lane completion and dynamic rear TTC, and M4 runtime fault
matrix all remain NOT RUN/BLOCKED. The check-only mode cannot output a runtime
PASS.

Once the same-tag assets and a working controller interpreter are present,
run one case with a fresh output directory:

```powershell
& .\examples\webots_demo\tools\run_issue22_scenario.ps1 `
  -Scenario .\examples\webots_demo\scenarios\issue22_city_matrix.json `
  -Case open_lane_F_left `
  -Output .\docs\issue22-evidence\runs\open-lane-F-left-new-run
```
