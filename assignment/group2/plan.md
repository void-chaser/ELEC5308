# Group 2 Autonomous Driving Perception and Navigation Library

## Project Goal

Develop a modular Python library, `group2_autonomy`, that supports an end-to-end autonomous-driving demonstration in a simulator.

The minimum working pipeline will:

1. receive camera images and vehicle-state data from a simulator;
2. detect lanes, drivable areas, road objects and relevant traffic elements;
3. convert perception results into shared, simulator-independent data structures;
4. use the results to make basic planning and control decisions;
5. send steering, throttle and braking commands back to the simulator.

The initial demonstration will target Webots. Simulator-specific code must remain inside adapter modules so that another simulator, such as CARLA, can be supported without rewriting the perception, planning or control modules.

The library will be divided into the following components:

- `core`: shared data structures, interfaces and common utilities;
- `perception`: lane, drivable-area, object and traffic-element detection;
- `planning`: behaviour and path-planning logic;
- `control`: steering, throttle and braking control;
- `adapters`: conversion between simulator APIs and the shared core interfaces;
- `tests`: unit, interface-contract and integration tests;
- `docs`: installation, API and demonstration documentation.

The first priority is a small, reliable end-to-end baseline. More advanced models, additional simulators and performance improvements will be treated as extensions after the baseline works.

## Dataset


## Risks

| Risk | Possible impact | Mitigation |
|---|---|---|
| Inconsistent interfaces between modules | Components cannot be integrated reliably | Use shared types and abstract interfaces, supported by interface-contract tests |
| Simulator-specific logic leaking into the core library | Core modules become difficult to test or reuse | Keep all simulator API calls and data conversion inside adapter modules |
| Differences between simulated and public dataset images | Models may perform poorly during the final demonstration | Evaluate models on simulator frames early and document domain limitations |
| Low inference speed or excessive resource usage | The vehicle may not respond in real time | Establish a simple baseline first, measure latency and optimise only confirmed bottlenecks |
| Unstable simulator or dependency versions | The demonstration may not be reproducible | Document supported versions and pin important Python dependencies |
| Unclear ownership of overlapping tasks | Work may be duplicated or omitted | Assign a primary owner for each module and record cross-module dependencies |
| Frequent merge conflicts | Integration may be delayed or valid changes may be lost | Use focused branches, synchronise with `main` regularly and keep pull requests small |
| Changes to shared interfaces | Multiple modules and tests may break simultaneously | Require team review for interface changes and update affected tests and documentation together |
| Scope becoming too ambitious | The end-to-end system may remain incomplete | Prioritise the minimum working baseline before optional features |
| Insufficient testing evidence | The team may be unable to demonstrate reliability | Add unit, contract and integration tests throughout development rather than at the end |
| Unreviewed AI-generated code or documentation | Incorrect assumptions may enter the project | Require contributors to understand, verify and declare significant AI-assisted work |

## Success Criteria
The initial project will be considered successful when:

- [ ] the package can be installed and imported in a clean Python 3.11 environment;
- [ ] the repository passes the configured Ruff, Pytest and CI checks;
- [ ] simulator input can be converted into the shared core data structures;
- [ ] the perception pipeline produces usable lane, drivable-area, object or traffic-element outputs;
- [ ] planning and control modules can consume perception results through the agreed interfaces;
- [ ] an end-to-end Webots demonstration can process sensor input and produce vehicle-control commands;
- [ ] simulator-specific imports are isolated from the simulator-independent core modules;
- [ ] important interfaces and data structures are covered by unit or contract tests;
- [ ] at least one repeatable integration scenario is provided;
- [ ] evaluation evidence includes both successful cases and representative failure cases;
- [ ] installation, configuration and demonstration steps are documented clearly enough for another team member to reproduce;
- [ ] important limitations, unresolved decisions and external dependencies are documented;
- [ ] substantial contributions are submitted through focused pull requests and reviewed by another team member;
- [ ] significant AI assistance is recorded and all submitted work can be explained by the contributor.

The following are optional extensions and will only be attempted after the baseline is stable:

- support for a CARLA adapter;
- additional perception models;
- improved planning and control behaviour;
- quantitative latency and accuracy optimisation;
- additional simulator scenarios and automated integration tests.
