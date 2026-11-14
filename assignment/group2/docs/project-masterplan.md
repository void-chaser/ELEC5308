# Project Master Plan

## 1. Project Goal and Scope

开发一套可安装、模块化、与仿真器解耦的自动驾驶感知与导航 Python library，并在 Webots 中证明它能运行。

### Project Goal

The goal of this project is to design and implement an installable, modular and simulator-agnostic Python library for baseline autonomous perception and navigation. The library will provide reusable interfaces and implementations for perception, planning and control, and will serve as the technical foundation for further development in Assignment 2.

The system will be demonstrated through a Webots adapter, showing at least one integrated perception or navigation capability operating in real time.

### In Scope

- Lane and drivable-area detection.
- Object detection and tracking.
- Semantic segmentation.
- Traffic-condition perception, including traffic-sign recognition and distance estimation.
- Basic path following, steering and speed control.
- Shared data structures and interfaces connecting perception, planning, control and simulator adapters.
- A Webots adapter and reproducible live demonstration.
- An installable Python package with testing, CI and automatically generated API documentation.
- Basic evaluation of module correctness and real-time system performance.

### Out of Scope

- Production-grade or safety-critical autonomous-driving performance.
- Deployment on a physical vehicle.
- Advanced global route planning beyond the required basic path-following capability.
- CARLA integration as a required deliverable; it will be treated as an optional stretch goal if time permits.

## 2. Minimum Working Demonstration

如果时间有限，最少把哪些模块连起来、展示出什么实际效果，才能证明整个系统已经跑通。

The minimum working demonstration will show a vehicle operating in a predefined Webots road scenario without manual steering.

The demonstration will implement the following closed-loop pipeline:

1. The Webots adapter captures the front-camera image and vehicle state.
2. The perception module detects the lane or drivable area.
3. The planning module generates a local path based on the detected lane centre.
4. The control module calculates steering and speed commands.
5. The Webots adapter applies these commands to the simulated vehicle.
6. The vehicle follows the road in real time while the relevant perception and control outputs are displayed.

The minimum demonstration will be considered successful when:

- The simulator, adapter and core library run together without errors.
- Live camera frames are processed through the shared library interfaces.
- The vehicle follows a predefined road segment without manual steering.
- Steering and speed commands are produced and applied continuously.
- Key outputs, such as detected lanes, planned path, vehicle speed and steering command, are visible or recorded.

All five required baseline capabilities will be provided as callable library modules. However, the minimum real-time closed-loop demonstration will prioritise lane/drivable-area perception, path following, steering and speed control. Other perception capabilities may be demonstrated independently or added to the live pipeline if integration time permits.

## 3. Simulator Choice

Webots will be used as the primary simulator for Assignment 1.

Webots was selected because it:

- Provides camera, vehicle-state and vehicle-control interfaces.
- Supports the required real-time perception and navigation demonstration.
- Has lower setup and hardware requirements than CARLA.
- Is suitable for a reproducible demonstration on the team's available computers.
- Can be connected to Python through a dedicated simulator adapter.

The core perception, planning and control modules must remain simulator-agnostic and must not directly import Webots-specific libraries. All Webots-specific conversions and control calls will be isolated within the Webots adapter.

CARLA integration will be treated as an optional stretch goal. If implemented, it should require a new adapter rather than changes to the core library.

## 4. System Architecture

The system will follow a modular Perception–Planning–Control architecture connected to the simulator through an adapter.

```mermaid
flowchart TD
    S["Webots Simulator"] -->|"Camera and vehicle sensors"| A["Webots Adapter"]
    A -->|"ImageFrame"| P["Perception"]
    A -->|"VehicleState and optional goal"| L["Planning"]
    P -->|"PerceptionResult"| L
    L -->|"PlannedPath and target speed"| C["Control"]
    C -->|"ControlCommand"| A
    A -->|"Steering, throttle and brake"| S
```

The responsibilities of each layer are:

- **Simulator:** Provides raw camera images, vehicle state and the simulated environment.
- **Simulator Adapter:** Converts simulator-specific data into shared library data types and converts control commands back into simulator-specific actuation.
- **Perception:** Interprets camera images and produces lane, segmentation, object, tracking and traffic-condition results.
- **Planning:** Combines perception results, vehicle state and an optional navigation goal to generate a local path and target speed.
- **Control:** Converts the planned path and target speed into steering, throttle and brake commands.

Within this project, navigation is provided jointly by the planning and control modules. A separate navigation module is not required for the minimum demonstration. In the Webots MVP, the detected lane centre will provide the primary local path reference. A predefined waypoint or route may be supplied by the scenario or adapter if required.

## 5. Module Responsibilities

| Area | Main Inputs | Main Outputs | Minimum Responsibility |
|---|---|---|---|
| Architecture and engineering | Assignment requirements and module requirements | Shared interfaces, package structure, CI, tests and documentation framework | Ensure that all modules can be installed, tested and integrated consistently |
| Lane and road perception | `ImageFrame` | `LaneResult`, drivable-area mask and `SegmentationResult` | Detect lanes or drivable areas from test images |
| Object and traffic perception | `ImageFrame`, optional camera information | Detections, tracking IDs, traffic-sign classes and distance estimates | Produce lightweight object, tracking and traffic-condition results |
| Planning and control | `VehicleState`, `PerceptionResult`, optional `NavigationGoal` | `PlannedPath`, target speed and `ControlCommand` | Generate steering and speed control from perception results |
| Simulator adapter and demonstration | Webots sensor data and `ControlCommand` | Shared library inputs and Webots vehicle actuation | Run the integrated real-time Webots demonstration |

Each module owner is responsible for:

- Implementing the agreed public interface.
- Documenting public classes and functions.
- Adding meaningful unit tests for their module.
- Providing at least one example or evaluation result.
- Participating in the review of another team member's pull request.

## 6. Shared Inputs and Outputs

The following shared data structures are proposed as the initial interface contract. Exact fields will be finalised through team review before implementation.

| Data Structure | Purpose | Proposed Core Fields |
|---|---|---|
| `ImageFrame` | Simulator-independent camera input | Image, timestamp, frame ID and optional camera information |
| `VehicleState` | Current state of the vehicle | Speed, position, heading, yaw rate and timestamp |
| `LaneResult` | Lane and road geometry | Left boundary, right boundary, centreline, lateral offset, heading error and confidence |
| `SegmentationResult` | Pixel-level scene classification | Segmentation mask, class mapping and timestamp |
| `Detection` | One detected or tracked object | Bounding box, class, confidence, optional tracking ID and optional distance |
| `TrafficCondition` | Traffic-sign or road-condition result | Condition type, class/state, confidence and optional distance |
| `PerceptionResult` | Combined perception output | Lane result, segmentation result, detections and traffic conditions |
| `NavigationGoal` | Optional route or local destination goal | Position or ordered waypoints |
| `PlannedPath` | Local path generated by planning | Local waypoints, target speed and timestamp |
| `ControlCommand` | Simulator-independent vehicle command | Steering, throttle, brake and timestamp |

### Proposed Data Conventions

- Camera images will use RGB order with shape `(height, width, 3)`.
- Bounding boxes will use pixel coordinates in `(x_min, y_min, x_max, y_max)` format.
- Segmentation masks will have the same height and width as their corresponding input image.
- Physical quantities will use SI units, including metres, seconds, metres per second and radians.
- Local vehicle coordinates will use the positive x-axis forward and positive y-axis to the left.
- Steering commands will be normalised to `[-1, 1]`.
- Throttle and brake commands will be limited to `[0, 1]`.
- Missing detections will be represented by empty collections rather than errors.
- Simulator-specific coordinate systems and image formats must be converted by the adapter.

## 7. Repository and Package Structure

**Status:** Proposed engineering structure, subject to team review.

```text
26-S2-Assignment1-Group2/
├── .github/
│   ├── workflows/
│   │   └── ci.yml
│   └── pull_request_template.md
├── docs/
│   ├── project-masterplan.md
│   ├── getting-started.md
│   └── api/
├── examples/
│   └── webots_demo/
├── src/
│   └── group2_autonomy/
│       ├── __init__.py
│       ├── core/
│       │   ├── types.py
│       │   └── interfaces.py
│       ├── perception/
│       │   ├── lane.py
│       │   ├── segmentation.py
│       │   ├── detection.py
│       │   ├── tracking.py
│       │   └── traffic.py
│       ├── planning/
│       │   └── path_following.py
│       ├── control/
│       │   └── controller.py
│       └── adapters/
│           └── webots/
├── tests/
│   ├── unit/
│   └── integration/
├── .gitignore
├── pyproject.toml
└── README.md
```

The repository name and Python import-package name are separate. The team has confirmed `group2_autonomy` as the Python import-package name.

Core perception, planning and control modules must not import from the Webots adapter.

## 8. Python Version and Supported Systems

**Status:** Proposed engineering decision.

Python 3.11 is proposed as the primary development version because it provides broad compatibility with current scientific-computing, testing and documentation packages.

The initial support policy will be:

- Python 3.11 as the reference version.
- Windows as the primary Webots demonstration platform.
- Simulator-agnostic core modules should remain portable to Linux and macOS where dependencies permit.
- Continuous integration will run the core library without requiring Webots or a GPU.
- CUDA acceleration may be supported by individual perception modules but must remain optional.
- Importing the core package and running its unit tests must not require an NVIDIA GPU.

The final Python and dependency versions will be frozen only after the team verifies compatibility with Webots, PyTorch and the selected pretrained models.

## 9. Model Weights and Dependencies

Project dependencies will be declared through `pyproject.toml`. Development, documentation and optional machine-learning dependencies should be separated where practical.

Proposed dependency groups include:

- Core numerical and image-processing dependencies.
- Optional machine-learning dependencies.
- Optional simulator dependencies.
- Development dependencies for linting and testing.
- Documentation dependencies.

Large datasets and model weights must not be committed directly to the repository. Required weights should instead be:

- Downloaded through a documented script.
- Distributed through an approved release or external source.
- Identified by model name, version, source and licence.
- Verified using a checksum where practical.
- Cached in a Git-ignored local directory.

The repository must not contain API keys, credentials, private datasets or other secrets. The demonstration should provide a CPU-compatible fallback where practical.

## 10. Testing and Evaluation

### Testing Strategy

The project will use:

- Unit tests for individual core functions and data structures.
- Contract tests to verify that modules follow the shared input and output formats.
- Integration tests using small fixed or synthetic inputs.
- Manual simulator tests for the complete Webots demonstration.

The CI pipeline will run:

- Ruff or an equivalent linter.
- Pytest with at least five meaningful test cases.
- The documentation build with warnings treated as errors.
- Package installation and import checks.

Webots, large datasets, model training and large model downloads will not run inside the standard CI workflow.

Each module owner must contribute tests for their own implementation. The architecture and engineering owner will provide the shared testing framework and coordinate integration tests.

### Evaluation Evidence

| Capability | Proposed Evaluation Evidence |
|---|---|
| Lane/drivable-area detection | Detection success on representative images, lane-centre error or qualitative overlays |
| Semantic segmentation | IoU, Dice score or qualitative masks where labelled data are available |
| Object detection | Precision, recall or representative detection results |
| Tracking | Track continuity, ID switches or annotated sequences |
| Traffic-condition perception | Classification accuracy and distance-estimation error where ground truth is available |
| Planning and control | Road completion, lateral error, collisions and speed stability |
| Overall system | End-to-end latency, frame rate, setup time and successful live operation |

Where labelled ground truth is unavailable, the team will provide documented qualitative evidence using repeatable test scenarios.

## 11. Team Responsibilities

| Member | GitHub Handle | Primary Responsibility | Required Outputs | Minimum Deliverable |
|---|---|---|---|---|
| Ziyang Li | @void-chaser | Architecture & Engineering | Shared types, interfaces, package structure, CI, testing framework and documentation | Installable package, consistent interfaces and working CI |
| Zongxu Liu | @handle | Lane, Drivable Area and Semantic Segmentation | `LaneResult`, drivable-area mask and segmentation mask | Detect lanes or drivable areas on test images |
| Tianyu Lin | @handle | Object and Traffic Perception | Detections, tracking IDs, traffic-sign classes and distance estimates | Lightweight detection, tracking and traffic-condition results |
| Xuanting Fu | @handle | Navigation and Control | `PlannedPath`, target speed and `ControlCommand` | Generate steering and speed control from perception results |
| Long Jin | @handle | Simulator Adapter and Demonstration | Shared simulator inputs, Webots actuation and demo integration | Run the real-time Webots closed-loop demonstration |

## 12. Git, PR and Review Workflow

The official group repository will be the source of truth.

The development workflow will be:

1. Create an Issue in the official group repository for a focused task.
2. Assign the Issue to the responsible team member.
3. Synchronise the personal fork with the latest upstream `main`.
4. Create a focused feature branch in the personal fork.
5. Implement and test the task through clear, incremental commits.
6. Push the branch to the personal fork.
7. Open a pull request from the personal fork to the group repository.
8. Link the pull request to its Issue using `Closes #<issue-number>`.
9. Obtain at least one review from another team member.
10. Address review comments and merge only when checks pass.

Direct development on `main` and force-pushing shared history are not permitted. Each branch should address one focused Issue wherever practical.

Significant AI-assisted work must be recorded in the course AI Journal and disclosed in the relevant commit or pull-request description in accordance with the assignment requirements. Every contributor remains responsible for understanding and validating their submitted work.

## 13. Decision Log

| Date | Decision | Status |
|---|---|---|
| 2026-08-22 | Use Webots as the primary simulator | Agreed |
| 2026-08-22 | Treat CARLA integration as an optional stretch goal | Agreed |
| 2026-08-22 | Adopt the Perception–Planning–Control architecture with a simulator adapter | Agreed |
| 2026-08-22 | Assign the five responsibility areas listed in this plan | Agreed |
| 2026-08-22 | Use lane following and speed control as the minimum closed-loop demonstration | Proposed – team confirmation required |
| 2026-08-22 | Use Python 3.11 as the reference version | Proposed – compatibility testing required |
| 2026-08-22 | Use `group2_autonomy` as the import-package name | Confirmed by the team on 2026-08-23 |

## 14. Open Decisions

The following decisions must be confirmed before their related implementation begins:

- [x] Confirm the final Python import-package name.
- [ ] Confirm Python 3.11 after testing Webots and machine-learning dependencies.
- [ ] Confirm the exact fields and Python representations of the shared data structures.
- [ ] Confirm image, bounding-box and coordinate-frame conventions.
- [ ] Select the specific baseline algorithms or pretrained models for each perception capability.
- [ ] Decide how required model weights will be downloaded and versioned.
- [ ] Select the Webots world, vehicle and exact demonstration route.
- [ ] Define measurable success criteria for the live demonstration.
- [ ] Select the evaluation dataset or scenarios for each module.
- [ ] Confirm the documentation framework and CI operating-system matrix.
- [ ] Add the remaining team members' GitHub handles.
