# Driving scorecard: local tester quick start

This is a **team-defined internal benchmark**, not the course marking rubric. The scorer observes evidence and writes a JSON report; it does not change navigation, planning, or control decisions. The current rubric is `group2-waypoint-v1`, with 100 possible points. A result is final only when every metric and the safety gate have independent evidence.

## Set up Webots and record a trace

From the repository root in PowerShell, install the project and find the Python interpreter that Webots should use:

```powershell
python -m pip install -e ".[dev,ml]"
python -c "import sys; print(sys.executable)"
New-Item -ItemType Directory -Force .\results\webots | Out-Null
$env:ELEC5308_SCORING_TRACE = Join-Path (Resolve-Path .\results\webots).Path 'drive_01.jsonl'
```

Set **Tools > Preferences > General > Python command** in Webots to that interpreter. Start Webots **from the same PowerShell session** so its controller inherits `ELEC5308_SCORING_TRACE`. For a per-user Windows installation, this command opens the existing demo:

```powershell
& "$env:LOCALAPPDATA\Programs\Webots\msys64\mingw64\bin\webots.exe" '.\examples\webots_demo\worlds\group2_demo.wbt'
```

Use your actual `webots.exe` path if installed elsewhere. Reset and run the simulation. Choose a **new trace filename for every run**: the recorder refuses to overwrite an existing file. The current demo worlds use a 10 ms `basicTimeStep`; use the actual world setting if it changes.

Score the passive trace:

```powershell
python scripts/score_autonomy.py --trace .\results\webots\drive_01.jsonl --step-ms 10 --output .\results\webots\scorecard.json
```

The trace alone measures stable target-speed error, steering-rate, compute-time ratio, lateral acceleration, and longitudinal jerk. It cannot establish a correct turn, arrival, collision, rule compliance, or detection accuracy without an independent test case or other truth data.

## Score waypoint driving in the city world

Open the city world from the same PowerShell session, using a fresh trace path:

```powershell
$env:ELEC5308_SCORING_TRACE = Join-Path (Resolve-Path .\results\webots).Path 'city_right_01.jsonl'
& "$env:LOCALAPPDATA\Programs\Webots\msys64\mingw64\bin\webots.exe" '.\examples\webots_demo\worlds\group2_city_demo.wbt'
```

Reset the world, issue **GO `EXIT_G_V_B_1_2`**, and continue until arrival or the case's 100-second simulation deadline. Then run:

```powershell
python scripts/score_autonomy.py --trace .\results\webots\city_right_01.jsonl --step-ms 10 --waypoint-case .\examples\webots_demo\scoring_cases\city_exit_b_right_turn.json --output .\results\webots\city_right_score.json
```

The frozen case specifies the expected starting pose, ordered turn-entry and southbound-exit checkpoints, heading, destination stop area, and map reference path. The scorer judges the **actual vehicle trajectory**, not the route that the planner generated. It adds four independently measurable metrics: ordered checkpoints (4 points), correct turn (2), arrival (2), and lateral path error (5). Together with the passive trace's 10-point weight, this single command can measure 23 of the 100 points. It does **not** award the remaining points automatically.

For another route, create and freeze a separate case **before** testing. Do not use that run's `current_route.json` as ground truth. Run several frozen cases, including tight and wide left/right turns and multi-junction trips, before claiming general waypoint performance. Repeat `--trace` and `--waypoint-case` in matching order for multiple episodes.

## Read and extend the result

- `verified_score` is points demonstrated by measured metrics; `verified_weight` is the weight measured so far. For example, 3.5 points with a weight of 23 is **not** a final score of 3.5/100.
- `pending_weight` is the unmeasured weight. Missing evidence remains `pending`, never an assumed zero or full score. A measured failure can earn zero.
- `waypoint_cases` reports checkpoint pass times, correct-turn count, and arrival for each case. The `metrics` list shows each metric's value, evidence source, weight, and points.
- `final_score` and `passed` remain `null` until all 100 points and the safety gate are verified. A complete run passes at 80 points or more only if pedestrian collisions, serious collisions, and red-light violations are all independently verified as zero.

Use the optional `--runs`, `--perception-report`, and `--measurements` inputs only when their truth files exist. The [full scoring protocol](scoring.md) defines their JSON formats and the remaining metrics. In particular, collision and traffic-rule counts need a Webots Supervisor, contact sensor, map truth, or checked annotation; unlabelled video and a quiet controller log do not prove zero events. The same metric cannot appear in two inputs.

Keep the tested commit SHA, world file, scenario and seed, raw trace, truth inputs, and scorecard together so another teammate can reproduce the result.
