# Group 2 Highway-env Demo

This directory contains a minimal highway-env demonstration for the Group 2
simulator adapter.

The demo verifies that the simulator-independent core API can be connected to
a second simulator without changing the core data types or control interface.

## Requirements

- Python 3.11 or later
- highway-env
- Gymnasium
- The Group 2 package installed in editable mode

From the repository root:

```bash
python -m pip install -e ".[dev,highway]"
```

## Running the Demo

From the repository root, run:

```bash
python examples/highway_env_demo/highway_env_demo.py
```

## Adapter Data Flow

```text
highway-env rendering
        |
        v
HighwayEnvAdapter.read_frame()
        |
        v
ImageFrame

highway-env ego vehicle
        |
        v
HighwayEnvAdapter.read_vehicle_state()
        |
        v
VehicleState

ControlCommand
        |
        v
HighwayEnvAdapter.apply_control()
        |
        v
ContinuousAction
        |
        v
highway-env step
```

The adapter uses highway-env's continuous action configuration so that
simulator-independent steering, throttle and brake commands can be translated
into the simulator action space.

## Expected Output

A successful run prints output similar to:

```text
Group 2 highway-env demo started
Frame shape: (150, 600, 3)
Initial position: (...)
Initial speed: 25.0
Position after acceleration: (...)
Speed after acceleration: ...
Final position: (...)
Final speed: ...
Highway-env adapter demo completed
```

The exact positions may vary, but the vehicle speed should increase during the
acceleration phase and decrease after the braking command.

## Current Scope

This example is an adapter smoke test. It demonstrates:

- RGB rendering through `ImageFrame`;
- ego-vehicle state through `VehicleState`;
- steering, throttle and brake conversion from `ControlCommand`;
- real simulation advancement through the highway-env environment.

The Webots demonstration remains the primary end-to-end simulator demo with
real object perception.