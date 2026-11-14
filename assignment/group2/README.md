<!-- documentation-entry:start -->
# ELEC5308 Assignment 2 - Group 2 Autonomy

A simulator-independent Python autonomy library with shared data structures,
perception, planning, control, and simulator adapters.

## Documentation

- [Documentation home](docs/guide/index.md)
- [Getting started](docs/guide/getting-started.md)
- [Worked planning and control example](docs/guide/worked-example.md)
- [API reference overview](docs/guide/api/core.md)

The Markdown files above are documentation sources.
Build the HTML site to browse the rendered API reference.

### Reproducible local build

Use Python 3.12. From the repository root in Windows PowerShell:

    python -m venv .venv-docs
    .\.venv-docs\Scripts\python.exe -m pip install -r requirements-docs.txt
    .\.venv-docs\Scripts\python.exe -m pip install --no-deps -e .
    .\.venv-docs\Scripts\python.exe examples/docs/planning_control.py
    .\.venv-docs\Scripts\python.exe scripts/generate_api_docs.py
    .\.venv-docs\Scripts\python.exe -m mkdocs build --strict
    .\.venv-docs\Scripts\python.exe scripts/check_docs_html.py

For Linux and macOS commands, see the Getting started guide.

`requirements-docs.txt` pins the documentation environment and example
dependencies. The `docs` extra in `pyproject.toml` declares the main
documentation tools.

### Browse locally

From the repository root:

    .\.venv-docs\Scripts\python.exe -m http.server 8765 --bind 127.0.0.1 --directory docs/_build/html

Open <http://127.0.0.1:8765/index.html>.
Keep the server running while browsing. Press Ctrl+C to stop it.

### Download generated HTML from CI

Open the repository's
[CI workflow runs](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/actions/workflows/ci.yml).

For a run where the documentation job succeeds:

1. Open the workflow run.
2. Find the Artifacts section.
3. Download `html-documentation` and extract the complete archive.
4. Follow the included `BROWSE.txt` instructions.

The artifact contains the generated HTML site; it is not the Markdown source.
Documentation references describe the current implementation and do not
establish completed simulator or closed-loop validation.

<!-- documentation-entry:end -->

## City demo (Webots, normal entry)

The city demo is a separate Webots application in examples/webots_demo.
Follow the [Windows setup and first-launch guide](examples/webots_demo/README.md#prepare-a-windows-checkout)
to install the runtime dependencies and configure the Webots Python interpreter.

For the live city demo, we recommend a CUDA-capable NVIDIA GPU for perception
inference. Use a CUDA-enabled PyTorch build in the Webots Python environment.
The demo selects CUDA automatically when available and falls back to CPU.
See [Check CPU or GPU inference](examples/webots_demo/README.md#check-cpu-or-gpu-inference).

### Run the city demo

Open `examples/webots_demo/worlds/group2_city_demo.wbt` in Webots R2025a and
press **Play**. Right-click `DEF EGO_GROUP2_RED_CAR BmwX5` in the scene tree and
choose **Show Robot Window**. With the BMW stopped and the window showing
`WAITING_FOR_DESTINATION`, pick **D1–D11** from the **Destination** list or
click its map marker, then click **GO · PLAN & DRIVE**. The BMW drives to the
selected bay and reports `PARKED` when parking is complete. Reset the simulation
to start another trip. The reference run uses **D3** (`EXIT_G_V_C_4_5`). See the
[demonstration walkthrough](examples/webots_demo/README.md#city-demo-normal-entry)
for setup, destination selection, and stopping or resetting the run.

No Python launcher script and no hand-set environment variable are involved.
The world declares

    controller "group2_demo"
    controllerArgs [
      "vision_navigation"
      "demo"
    ]

and that explicit pair is the whole native entry: `demo_entry.py` supplies the
authorisation and the four accepted channels, the `vision_default` start
profile, the default `dynamic` road-limit policy and the B4 signal-head layout.
The world itself is the B4 vision-navigation scene: the `vision_default` start
pose (-1.75, -300) on G_V_C_1_2:F0 and the accepted B4 F1 secondary head
`TL_B4_W(1)` at (-172.038, 150.0). The head shares the DEF and LED names of
`TL_B4_W`, so the real city_traffic_lights controller drives both heads on one
logical phase, and the matcher layout lists them as one site with two physical
heads. The car is braked until a GO; it is never teleported while driving, and
the runtime verifies the actual pose and start lane at GO.

The authored grid map is preserved byte-for-byte at
`examples/webots_demo/worlds/group2_city_demo_baseline.wbt`, with its sibling
`group2_city_demo_baseline.lane_change_policy.json`, so the lane-change policy,
the waypoint graphs, the issue22 matrix and the historical hash chains keep the
exact bytes they were recorded from. The promoted demo world is that B4 scene,
not a new map.

### Optional launcher and compatibility profiles

The launcher remains available for batch checks and for the historical profiles:

    python examples/webots_demo/tools/launch_vision_navigation.py

It opens the B4 world (`group2_vision_navigation_b4.wbt`) with the same
`demo_entry` configuration the direct open resolves, and binds the world's
declared layout. `--speed-profile capped_5` reproduces the accepted 5 m/s
baseline, and `--start-profile city_default` keeps the original city-demo pose as
a compatibility profile.

Requirements: Webots R2025a, the `elec5308` Python environment (torch,
ultralytics, opencv, deep-sort-realtime), `checkpoints/road_perception/inference_fp32.pt`,
the lane-segmentation checkpoint, `data/gtsrb/traffic_sign_cnn.pt` and
`yolo26n.pt` in the repository root. The Webots Python command must be the
interpreter with these dependencies (see examples/webots_demo/README.md).

### Speed limits (dynamic road rule)

The normal entry builds the speed-sign channel on purpose
(`GROUP2_INTEGRATION_SIGNS=1` is part of the launcher's normal environment, not a
test switch). A recognised sign becomes a road rule through the same chain for
every task:

- the detector/classifier produce a `speed_limit` observation with its class,
  confidence, range and frame timestamp;
- a sign is associated with the current road only when its range/bearing against
  the route lane places it inside the lane band (about 12 m) and ahead of the
  ego; the map supplies geometry only, never the value;
- a lower limit takes effect immediately; a higher limit is applied only after
  the sign has left the camera for 1.0 s, so its complete label history is
  known. A sign that ever produced two different supported limits is ambiguous
  and can only lower the road limit; a clean sign needs high confidence
  (>= 0.80) and a real distance interval (>= 4 m) to raise. Reused frames add
  no evidence, and a settled sign older than a later lower limit is ignored;
- the confirmed limit is remembered after the sign leaves the view and is
  cleared when a new GO starts a new route epoch;
- the final target is the minimum of the road limit, curvature, obstacles,
  signals, STOP, the junction approach/traverse cap, the route-end stopping
  curve and the usable visual stopping length.

Two speed profiles are declared. `dynamic` (default) keeps the geometric
route-end curve; `capped_5` reproduces the accepted low-speed baseline exactly
by keeping the frozen 5 m/s ceiling:

    python examples/webots_demo/tools/launch_vision_navigation.py --speed-profile capped_5

**Verified speed range.** The bound is perception, not the sign: the lane
model's usable visual length is 15-19 m (median about 15.3 m), so the accepted
stopping envelope (1.5 m/s², 0.3 s delay, 2.0 m margin) permits about
5.9-6.6 m/s (21-24 km/h). Measured on the long north route at the round-6
candidate: 6.43 m/s maximum, PARKED, and no 80 km/h limit was confirmed from a
sign that flipped between 60 and 80. The stopping distance from the front
bumper at that envelope is 27.65 m at 30 km/h, 70.47 m at 50 km/h and 99.59 m
at 60 km/h; the route-end contract adds the 3.6775 m front extent once
(31.33 / 74.14 / 103.26 m from the reference point). The visual cap uses the
executed path from the reference point and subtracts only the margin, so its
implied front-bumper budget is 3.68 m larger than the route-end contract; that
definition gap is reported, not silently changed. Every supported sign
(30/50/60/80 km/h = 8.3-22.2 m/s) is above the visual envelope, so a
recognised sign authorises a speed the vehicle cannot reach with its current
verified range. The per-cycle trace names the binding rule
(`vision_safety_cap`, `junction_action`, `red_light_wait`, `stopped`) and the
telemetry panel shows the confirmed limit, the current speed and that reason.
Raising the operating speed needs a longer verified visual range, not a
relaxed margin.

The main product surface is the fixed start **S** plus **11 destinations
D1-D11**:

- the 11 original EXIT ids `EXIT_G_V_B_1_2`, `EXIT_G_V_B_4_5`,
  `EXIT_G_V_C_4_5`, `EXIT_G_V_D_1_2`, `EXIT_G_V_D_4_5`,
  `EXIT_G_H_2_A_B`, `EXIT_G_H_2_D_E`, `EXIT_G_H_3_A_B`,
  `EXIT_G_H_3_D_E`, `EXIT_G_H_4_A_B`, `EXIT_G_H_4_D_E`;
- each is an alias for its real PARK bay and its own forward-in manoeuvre;
- `EXIT_G_V_C_1_2` remains in the underlying catalogue for regression but is
  not in the main menu;
- the four road goals and the mid-block bay
  `PARK_G_V_D_3_4_L_03` are a separate regression group.

Road and parking routes share one junction-exit rule: ordinary-road lane-change
edges are removed; a right turn enters from the rightmost lane and may select a
verified target exit; a left turn uses the leftmost entry/exit; a straight
movement uses the generator's relative lane, which keeps a left-turn lane
reachable without a lane change. The entry restrictions are the lane arrows the
world paints. Every selected connector is checked for identity, endpoints,
steering and swept body before the search; a connector that fails is removed
beforehand, and a rejected plan is retried with it banned. The matrix
(examples/webots_demo/waypoints/vision_navigation_coverage.json) is bound to the
graph and rule; all 11 main destinations are drive-verified. Manual input and
the dropdown use the same catalogue; unsupported combinations are refused.

Route cost (vision_route_time_v2) is seconds at the speeds the car actually
executes: min(road limit, 5 m/s) on lanes, each connector's own curvature cap,
plus the connector-exit visual reacquire. It replaces the map-speed estimate
that priced an 80 km/h road at 22.2 m/s on a 5 m/s vehicle. This shortens D10
(EXIT_G_H_4_A_B) from 944.6 m to 921.4 m; the other ten routes are unchanged.
Every absent junction connection the eleven routes could use is audited with its
rejection reason and the saving it would produce, so "shortest on the current
graph" is not used as a substitute for "the graph is right".

The G_C2 merge gate treats a cluster of at least two in-lane LiDAR returns as
occupancy. A single beam is narrower than any vehicle at the lidar's 1 deg
spacing and is reported as an isolated return instead of a conflict; the
bounded 8 s wait, the covered-sector unknown rule and the metric camera
detection are unchanged. A derived world with a real car in the sibling lane
still stops the approach with the bounded merge failure.

Continuous-straight lane preference (4 lanes -> middle two, 3 -> middle, 2 ->
left, 1 -> keep) is **not implemented**. The frozen exit-selection graph has
exactly one straight connector per entry lane and none reaches the preferred
lane; the ego starts in the right lane of a two-lane road and cannot change
lane on the open road, so the preference would need new verified junction
connectors. The eleven routes are unchanged by this preference.

Parking is a separate bounded phase: approach, bay confirmation, forward-in
manoeuvre and whole-body completion. The confirmation needs a fresh LiDAR scan
whose coverage actually contains the bay; a new perception-result timestamp does
not refresh an old scan. Missing, stale, invalid or uncovered observations wait
for at most 2 s and then stop; they never become "clear". An occupied bay stops
before entry; losing the observation during entry stops the car after a bounded
budget; once the ego is inside the bay the live planner obstacle channel takes
over. A latched red is released once the vehicle is unambiguously past the stop
line, preventing a junction deadlock. Road arrival and parking completion remain
separate (ARRIVED vs PARKED).

The 5 m/s 22-run formal matrix (11 destinations x two light conditions) is the
low-speed baseline and stays recorded in
docs/issue49-evidence/20261106-route-audit/README.md, together with the
connection audit and the baseline/optimised route table. It is not relabelled
for the dynamic-speed world. The dynamic-mode regression and the B4 F1 formal
integration are in docs/issue49-evidence/20261107-normal-speed/README.md: 21 of
22 reached PARKED at the first attempt, one G_C2 merge-wait timeout is recorded
with its reason, and its retry parked. The previous matrix and
the real Robot Window sessions are in
docs/issue49-evidence/20261105-parking/ROUND3.md; round 2's root-cause and
observation repair remain in ROUND2.md. See
docs/issue49-route-graph-design.md for the graph/lane/exit/cost rules,
examples/webots_demo/CITY_DEMO_README.md for the walkthrough, and
docs/issue49-parking-design.md for the phase bounds and bay geometry. The
navigation_guidance map is preserved at
`examples/webots_demo/worlds/group2_city_demo_baseline.wbt` for its own tests and
is not the recommended entry; `city_default` remains a compatibility profile and
is not part of the 11/11 main acceptance.

---

The original Assignment 1 planning guidance is preserved below as historical
course and project context.

# Getting Started with ELEC5308 Assignment 1

## Use AI as a Planner, Not as the Project Owner

Assignment 1 is a team engineering project with several interconnected requirements. Before producing substantial code, your team should develop a shared understanding of:

- what the project must achieve;
- what is explicitly required by the assignment;
- what remains for your team to decide;
- how the system could be divided into modules;
- what a credible minimum working system would look like;
- how team members will contribute, review and integrate their work.

GitHub Copilot or another University's approved AI tool can help facilitate this planning process. However, the AI should not make the project decisions on behalf of your team.

> **Use AI to ask questions, expose assumptions and organise your decisions. Your team remains responsible for the master plan.**

---

## Outcomes for This Activity

By the end of this activity, your team should have:

1. forked the group repository into each member's personal GitHub account;
2. reviewed the Assignment 1 specification;
3. used AI to investigate the scope of the project;
4. discussed the important project decisions as a team;
5. created an initial project master plan;
6. reviewed and agreed on the master plan;
7. added the agreed plan to the group repository;
8. identified initial contributions that team members can begin through their personal forks.

---

# Part 1: Fork the Group Repository

Each team member should begin by forking the Assignment 1 group repository into their personal GitHub account.

This gives every student:

- a personal copy of the repository for experimentation;
- a clear location for their individual contributions;
- an opportunity to work without directly changing the shared group repository;
- a visible record of commits and development activity;
- a pathway for sharing work through pull requests.

## Step 1: Create your personal fork

On GitHub:

1. Open the Assignment 1 group repository.
2. Select **Fork**.
3. Choose your personal GitHub account as the destination.
4. Keep the repository name unless your team has agreed on another convention.
5. Create the fork.

## Step 2: Clone your personal fork

Clone your fork to your computer and open it in Visual Studio Code.

```bash
git clone https://github.com/YOUR-USERNAME/GROUP-REPOSITORY.git
cd GROUP-REPOSITORY
code .
```

Replace the URL and repository name with those of your personal fork.

## Step 3: Add the group repository as `upstream`

Your personal fork is normally called `origin`. Add the group repository as `upstream` so that you can retrieve changes made by the team.

```bash
git remote add upstream https://github.com/GROUP-ORGANISATION/GROUP-REPOSITORY.git
git remote -v
```

You should see both:

- `origin`, which points to your personal fork;
- `upstream`, which points to the shared group repository.

## Step 4: Keep your fork current

Before beginning new work, retrieve the latest changes from the group repository.

```bash
git fetch upstream
git switch main
git merge upstream/main
git push origin main
```

If your repository uses a default branch name other than `main`, use that branch name instead.

> Tip: Do not develop every feature directly on `main`. Create a focused branch for each contribution.

For example:

```bash
git switch -c planning/project-masterplan
```

---

# Part 2: Use AI to Understand the Project Scope

Open the Assignment 1 specification and your repository in Visual Studio Code. Ensure that your AI Journal is recording significant interactions.

Start with planning. Do not ask AI to generate the complete assignment.

Avoid a broad request such as:

```text
Complete ELEC5308 Assignment 1 for us.
```

Instead, ask AI to help your team identify requirements, decisions, risks and unanswered questions.

## Suggested approach: AI as a senior AI engineer

Ask the AI to role-play as a senior AI engineer who is joining the initial project meeting. Its role is to interview the team, not to answer on your behalf.

Paste and adapt the following prompt:

```text
Act as a senior AI and autonomous-systems engineer facilitating the first
planning meeting for our ELEC5308 Assignment 1 team.

Read the Assignment 1 specification available in this workspace.

Your task is to interview us so that we can understand and define the scope of
our project.

Interview rules:

1. Ask one focused question at a time.
2. Wait for our response before continuing.
3. Do not answer questions on our behalf.
4. Challenge responses that are vague, contradictory, too broad or difficult
   to verify.
5. Distinguish explicit assignment requirements from team decisions and your
   own recommendations.
6. Ask follow-up questions when important assumptions are unclear.
7. Preserve disagreements and unresolved questions instead of silently making
   decisions for us.
8. Do not generate implementation code during this interview.
9. Do not select our simulator, architecture, algorithms or evaluation methods
   unless we explicitly make and justify those decisions.
10. After the interview, summarise our agreed decisions, provisional decisions,
    risks and unresolved questions.

The interview should cover:

- the purpose and intended demonstration of the project;
- the required perception and navigation capabilities;
- the minimum credible end-to-end baseline;
- simulator-independent architecture;
- possible modules and their responsibilities;
- interfaces and information exchanged between modules;
- simulator adapter responsibilities;
- testing and evaluation evidence;
- documentation and reproducibility;
- team workflow, code review and integration;
- responsible use of AI;
- major risks, dependencies and unresolved decisions.

Begin by explaining the process briefly, then ask the first question.
```

---

# Part 3: Discuss Before Responding

The educational value of this activity comes from the team discussion, not from the AI's final summary.

For every substantial question:

1. allow each member to express an opinion;
2. identify points of agreement and disagreement;
3. check the assignment specification before accepting claims about requirements;
4. give the AI the team's agreed response;
5. record unresolved matters when agreement has not yet been reached.

One group member may operate Copilot, but no single person should answer every question without consulting the team.

## Suggested rotating roles

- **Facilitator:** keeps the discussion focused on the current question.
- **Specification checker:** verifies claims against the assignment document.
- **Sceptic:** challenges assumptions and asks what evidence would be needed.
- **Recorder:** records agreements, disagreements and unresolved decisions.
- **Operator:** enters the team's agreed response into Copilot Chat.

Adapt the roles to your group size.

> Did you know that you can ask AI to keep track of the notes and writes them directly into a file? Search for it or ask AI how to do it!

---

# Alternative: Individual Interviews Followed by Comparison

Your team may also complete the AI interview individually before meeting as a group.

This approach can reveal different interpretations that might otherwise remain hidden.

## Individual phase

Each student should:

1. run the interview using their personal repository fork;
2. respond independently based on their understanding of the assignment;
3. ask the AI to summarise their proposed scope and priorities;
4. save the result in a temporary planning file or bring it to the group discussion;
5. record the interaction in their AI Journal.

## Group comparison phase

Compare the individual responses and identify:

- requirements that everyone interpreted consistently;
- different definitions of the minimum working system;
- alternative architectural ideas;
- different assumptions about module boundaries;
- disagreements about simulator choice or technical methods;
- risks noticed by only one team member;
- decisions that require evidence before the team commits to them.

Do not select an idea merely because AI described it confidently. Compare the reasoning, evidence, feasibility and alignment with the assignment.

A useful comparison prompt is:

```text
We will provide several individual interpretations of the Assignment 1 scope.

Compare them without choosing a winner.

Identify:

1. points of agreement;
2. important differences;
3. conflicting assumptions;
4. requirements that may have been misunderstood;
5. ideas that need evidence or a small experiment;
6. decisions the team must make together.

Do not merge the responses into a final plan until we discuss these issues.
```

---

# Part 4: Ask AI to Draft the Project Master Plan

After the interview and team discussion, ask AI to draft a master plan based on the team's responses.

The plan should be saved as:

```text
docs/project-masterplan.md
```

Use the following prompt:

```text
Using the Assignment 1 specification and our responses during the interview,
draft `docs/project-masterplan.md`.

The master plan must contain:

1. Project purpose
2. Explicit Assignment 1 requirements
3. Team interpretation of the project scope
4. Proposed minimum working end-to-end baseline
5. Proposed system architecture
6. Initial modules and their responsibilities
7. Proposed interfaces and shared data structures
8. Separation between the simulator-independent core and simulator adapters
9. Development phases and milestones
10. Testing and evaluation strategy
11. Documentation and reproducibility strategy
12. Team workflow and pull-request process
13. Responsible AI-use and review expectations
14. Known risks and dependencies
15. Agreed decisions
16. Provisional decisions
17. Unresolved questions
18. Immediate next actions

Label important statements as one of:

- ASSIGNMENT REQUIREMENT
- TEAM DECISION
- PROVISIONAL DECISION
- AI RECOMMENDATION
- UNRESOLVED

Do not invent team agreement.
Do not silently resolve disagreements.
Do not claim that code, tests, metrics or results already exist.
Do not generate implementation code.

Show us the complete draft before writing the file.
```

---

# Part 5: Review and Agree on the Master Plan

The generated master plan is a draft, not an approved team decision.

Every team member should read it before it is added to the group repository.

## Review questions

### Assignment alignment

- Does the plan include all mandatory Assignment 1 capabilities and deliverables?
- Has an AI recommendation been incorrectly presented as an assignment requirement?
- Has the plan added unnecessary requirements?

### Scope

- Is the proposed minimum baseline achievable?
- Is the plan too ambitious for the available time?
- Does it distinguish the first working baseline from later extensions?
- Are important dependencies visible?

### Architecture

- Is the core library independent of the simulator?
- Are module responsibilities clear?
- Are interfaces explicit enough to allow parallel work?
- Has the plan committed prematurely to an algorithm or data structure?

### Evidence

- Does the plan explain how each major capability will be tested?
- Are evaluation claims measurable or observable?
- Does it include failure cases and limitations?
- Can a new user reproduce the demonstration?

### Team agreement

- Which decisions have genuinely been agreed upon?
- Which decisions remain provisional?
- Which decisions require a small experiment?
- Has the AI hidden or resolved a disagreement?
- Can every team member explain the plan?

## Ask AI to critique its draft

```text
Critique the current project master plan as a senior engineering reviewer.

Identify:

1. missing Assignment 1 requirements;
2. areas where the scope is too broad or too vague;
3. unsupported assumptions;
4. hidden simulator coupling;
5. unclear module boundaries;
6. untestable success criteria;
7. recommendations presented as team decisions;
8. decisions that require team agreement or experimental evidence;
9. risks that the current plan does not address.

Do not revise the file yet. Ask us to resolve the three most important issues
one at a time.
```

Discuss the critique and revise the plan as a team.

## Record agreement

At the end of the master plan, include an approval section:

```markdown
## Team Review

- Review date: YYYY-MM-DD
- Team members who participated:
  - Name
  - Name
  - Name
- Status: Agreed initial master plan
- Unresolved matters:
  - Item 1
  - Item 2
- Next review point: Week X or project milestone
```

Agreement does not mean the plan can never change. It means that the current version accurately represents the team's shared starting point.

---

# Part 6: Share Contributions Through Personal Forks

Once the team agrees on the initial master plan, divide the next actions into focused contributions.

Possible initial contributions include:

- refining the package architecture;
- investigating simulator options;
- defining simulator-independent data structures;
- creating the package boilerplate;
- preparing testing and linting configuration;
- setting up documentation;
- investigating lane and drivable-area detection;
- identifying suitable evaluation data and evidence;
- preparing the initial CI workflow.

Each contribution should be small enough to review independently.

## Step 1: Synchronise your fork

```bash
git fetch upstream
git switch main
git merge upstream/main
git push origin main
```

## Step 2: Create a focused branch

```bash
git switch -c planning/refine-module-interfaces
```

Use a branch name that clearly describes the contribution.

## Step 3: Make and review your contribution

Before committing:

- inspect all changed files;
- run relevant checks;
- confirm that the contribution follows the agreed master plan;
- ensure that you can explain every submitted change;
- record significant AI interactions;
- distinguish your decisions from AI suggestions.

## Step 4: Commit and push to your fork

```bash
git add .
git commit -m "docs: propose initial module interfaces"
git push -u origin planning/refine-module-interfaces
```

If AI materially assisted the work, declare it in the commit body. For example:

```text
docs: propose initial module interfaces

Added an initial description of the information exchanged between perception,
planning and control components.

AI-assisted: GitHub Copilot helped compare interface alternatives and draft the
initial text. I reviewed the proposal against the team master plan and revised
the final decisions before committing.
```

## Step 5: Open a pull request to the group repository

Open a pull request from your branch in your personal fork to the appropriate branch in the shared group repository.

The pull request should explain:

- the purpose of the contribution;
- the relevant part of the master plan;
- the important decisions made;
- alternatives considered;
- testing or evidence provided;
- significant AI assistance;
- unresolved concerns for reviewers.

At least one other team member should review the contribution before it is merged.

> Sharing a contribution means more than sending files. It means giving teammates a reviewable change with a clear rationale and evidence.

---

# Part 7: Suggested Pull Request Template

```markdown
## Purpose

What part of the project master plan does this contribution address?

## Changes

What files, interfaces, documentation or configuration have changed?

## Engineering decisions

What decisions were made, and why?

## Alternatives considered

What other approaches were considered or rejected?

## Evidence and verification

What checks, tests, examples or references support this contribution?

## AI assistance

How was AI used? What was accepted, modified or rejected?

## Questions for reviewers

What should reviewers examine carefully?

## Unresolved matters

What remains incomplete or uncertain?
```

---

# Part 8: AI Journal Guidance

Your AI Journal should show the development of your thinking, not only the AI's final response.

---

# Completion Checklist

Before moving from planning to substantial implementation, confirm that:

- [ ] every team member has forked the group repository;
- [ ] every fork has the group repository configured as `upstream`;
- [ ] the team has reviewed the Assignment 1 specification;
- [ ] the AI interview has been completed as a group or individually;
- [ ] individual responses have been compared where applicable;
- [ ] the team has discussed the major project decisions;
- [ ] assignment requirements are separated from AI recommendations;
- [ ] the AI has drafted `docs/project-masterplan.md`;
- [ ] every team member has reviewed the master plan;
- [ ] disagreements and unresolved questions remain visible;
- [ ] the team has agreed on the current version of the plan;
- [ ] immediate next actions have been assigned;
- [ ] contributions will be made through focused branches and pull requests;
- [ ] significant AI interactions are recorded in the AI Journal;
- [ ] team members can explain the master plan and their own contributions.

---

# Final Reminder

The master plan is a living engineering document. Your team may revise it as you obtain new evidence, encounter technical constraints or improve your understanding of the assignment.

When changing the plan, record:

1. what changed;
2. why it changed;
3. who participated in the decision;
4. what evidence motivated the change;
5. which tasks, interfaces or modules are affected.

> **AI can facilitate the planning meeting and draft the master plan. Your team must interpret the assignment, negotiate the scope, approve the decisions and verify the resulting work.**

## Webots Demo

A modular Webots R2025a demonstration is available in:

`examples/webots_demo`

The demo currently connects:

```text
Webots
  -> WebotsAdapter
  -> Faster R-CNN object detection
  -> perception result
  -> temporary planning/control integration stubs
  -> Webots vehicle
```

For installation, Webots Python configuration, expected output and detailed
run instructions, see:

examples/webots_demo/README.md

## Traffic Sign Recognition

The traffic-sign perception component uses a lightweight two-stage pipeline:

1. HSV colour and contour filtering identifies red and blue traffic-sign candidates.
2. A lightweight PyTorch CNN classifies cropped candidates using GTSRB classes.

A small amount of padding is added around the colour-based candidate crop before
classification so that the CNN receives visual context closer to the GTSRB
training images. The original bounding box is preserved for visualisation and
distance estimation.

Supported MVP outputs include:

- speed limit 30
- speed limit 50
- speed limit 60
- speed limit 80
- STOP
- no entry
- mandatory straight
- mandatory keep right
- mandatory keep left

Unsupported or uncertain predictions are returned as `unknown_sign`.

Recognised signs are exposed through `TrafficCondition` with:

- `condition_type`
- `state`
- `confidence`
- `bounding_box`
- `distance_m` when valid perspective camera metadata is available

For example:

```text
condition_type=stop_sign
state=active
confidence=0.999
bounding_box=(12.0, 13.0, 87.0, 88.0)
distance_m=...
```

### Installation

Install the development and machine-learning dependencies:

```bash
python -m pip install -e ".[dev,ml]"
```

The `ml` extra includes the dependencies required by object detection,
tracking and traffic-sign recognition, including PyTorch, torchvision,
DeepSORT and OpenCV.

### Using the Pretrained Traffic-Sign Weights

Normal users do not need to retrain or manually download the traffic-sign CNN.

When traffic-sign recognition is started without a custom `--weights` path,
the project automatically checks for:

```text
data/gtsrb/traffic_sign_cnn.pt
```

If the model is not present, the verified project checkpoint is downloaded
automatically from the public model release:

```text
https://github.com/Tianyu-Lin1/elec5308-traffic-sign-model/releases/download/traffic-sign-model-v1/traffic_sign_cnn.pt
```

The downloaded file is verified with SHA256 before it is used.

The demonstration checkpoint is:

```text
Filename:
traffic_sign_cnn.pt

Size:
2,759,573 bytes

SHA256:
438A77CDCA42A4EDD5388D1803909FDA2580B1CF87586BFB38BA336A523810F1
```

Downloads are first written to a temporary `.part` file. The final
`traffic_sign_cnn.pt` file is only created after SHA256 verification succeeds,
so an interrupted or corrupted download is not treated as a valid model.

Once a valid local checkpoint exists, later runs reuse it and do not download
the model again.

A custom checkpoint can still be supplied explicitly with `--weights`.

The model weights and GTSRB dataset remain excluded from Git and should not be
committed to the project repository.

### Training From Scratch

Retraining is optional and is only required when reproducing or modifying the
model.

To download GTSRB and train a new classifier:

```bash
python scripts/train_traffic_sign.py
```

The training workflow uses:

- random seed `5308`
- an 80/20 split of the official GTSRB training set for training and validation
- validation accuracy for model selection
- the best validation checkpoint
- the official GTSRB test split only once after model selection
- 48x48 RGB CNN inputs

The resulting weights are saved to:

```text
data/gtsrb/traffic_sign_cnn.pt
```

### Evaluation

Evaluate the supported traffic-sign classes with:

```bash
python scripts/evaluate_traffic_sign_mvp.py
```

For the demonstration checkpoint listed above, evaluation on the supported
GTSRB test classes produced:

```text
Supported-class samples: 4350
Overall supported-class accuracy: 94.60%

STOP:
265 / 270
accuracy = 98.15%
```

Per-class performance varies. In particular, some supported classes perform
less reliably than others, so classification confidence and the
`unknown_sign` fallback should be preserved.

### Running the Pipeline

Run the traffic-sign pipeline with:

```bash
python scripts/run_traffic_sign_pipeline.py \
    --image path/to/road_image.jpg
```

On Windows PowerShell:

```powershell
python scripts/run_traffic_sign_pipeline.py --image ".\path\to\road_image.jpg"
```

The script automatically uses:

```text
data/gtsrb/traffic_sign_cnn.pt
```

A different checkpoint can still be supplied explicitly:

```bash
python scripts/run_traffic_sign_pipeline.py \
    --image path/to/road_image.jpg \
    --weights path/to/traffic_sign_cnn.pt
```

Example output:

```text
Detected traffic conditions: 1
Condition 1: type=stop_sign | state=active | confidence=0.999 | bbox=(12.0, 13.0, 87.0, 88.0)
```

Optional arguments include:

```text
--confidence-threshold
--min-area-px
--weights
```

The standalone image script reports classification and bounding-box results.

Traffic-sign distance estimation is performed by the shared
`BaselinePerceptionPipeline` when valid perspective camera metadata, including
`horizontal_fov_rad`, is available.

### Enabling and Disabling Traffic-Sign Perception

Traffic-sign perception is optional in `BaselinePerceptionPipeline`.

With traffic-sign perception disabled:

```python
perception = BaselinePerceptionPipeline()
```

No traffic-sign classifier or traffic-sign model weights are required in this
configuration, and `PerceptionResult.traffic_conditions` remains empty.

To enable traffic-sign perception, construct a traffic-sign processor and inject
it into the shared perception pipeline:

```python
perception = BaselinePerceptionPipeline(
    traffic_sign_pipeline=traffic_sign_pipeline,
)
```

Recognised signs are exposed through:

```text
PerceptionResult.traffic_conditions
```

Traffic-sign distance estimation uses perspective camera metadata from
`ImageFrame.camera_info`. The required metadata is:

```text
projection_model = "perspective"
horizontal_fov_rad
width
height
```

The simulator integration is responsible for providing valid camera metadata
and for constructing the real traffic-sign pipeline when the feature is enabled.

### Distance Estimation

Traffic-sign distance uses an apparent-size monocular estimate:

```text
focal_length_px =
    image_width_px / (2 * tan(horizontal_fov_rad / 2))

distance_m =
    focal_length_px * configured_sign_width_m / bounding_box_width_px
```

The default assumed traffic-sign width is configurable in the shared perception
pipeline.

The estimator safely rejects invalid field-of-view values, missing bounding
boxes and degenerate bounding boxes.

### Reproducibility Notes and Limitations

The classifier uses 48x48 RGB inputs.

Training fixes the Python, NumPy and PyTorch random seeds and uses a
deterministic train/validation split. Exact training results may still vary
slightly across different hardware and PyTorch backends.

The candidate detector uses colour-based segmentation. The classification crop
is expanded by 10% around the detected candidate before CNN inference because
tight colour-only crops can remove useful sign-border context. The original
candidate bounding box remains unchanged for visualisation and distance
estimation.

Known limitations include:

- domain shift between GTSRB and external or simulated road images
- assumed real-world traffic-sign size for monocular distance estimation
- sign orientation relative to the camera
- partial occlusion
- inaccurate colour-based candidate bounding boxes
- very small signs at long range
- lighting and colour changes that affect HSV candidate detection

This is a lightweight project baseline rather than a production traffic-sign
recognition system.