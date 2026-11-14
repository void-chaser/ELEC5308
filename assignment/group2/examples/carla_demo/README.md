# Group 2 CARLA Adapter

This directory documents the CARLA integration for the Group 2 autonomous
perception and navigation library.

The CARLA adapter implements the same simulator-independent `SimulatorAdapter`
interface used by the Webots and highway-env integrations.

## Current Status

The adapter currently supports:

- CARLA RGB camera data to `ImageFrame`;
- CARLA ego-vehicle state to `VehicleState`;
- core `ControlCommand` to CARLA vehicle control;
- clear error handling when the CARLA Python package is unavailable.

The adapter is covered by unit tests using lightweight CARLA-like fake
objects, so the main project test suite does not require CARLA to be installed.

Real CARLA simulator execution has not yet been validated on the current
development machine.

## Adapter Data Flow

```text
CARLA RGB Camera
      |
      v
CarlaAdapter.read_frame()
      |
      v
ImageFrame

CARLA Ego Vehicle
      |
      v
CarlaAdapter.read_vehicle_state()
      |
      v
VehicleState

ControlCommand
      |
      v
CarlaAdapter.apply_control()
      |
      v
CARLA VehicleControl
      |
      v
Ego Vehicle
```

## Camera Conversion

CARLA RGB camera sensors provide BGRA image buffers.

The adapter converts:

```text
CARLA BGRA
    |
    v
NumPy H x W x 4
    |
    v
BGRA -> RGB
    |
    v
ImageFrame
```

This keeps the image format consistent with the Webots and highway-env
adapters.

## Vehicle State Conversion

The adapter converts CARLA vehicle information into the common core state:

- velocity vector -> speed in metres per second;
- planar location -> `(x, y)` position;
- yaw in degrees -> heading in radians;
- angular velocity in degrees per second -> yaw rate in radians per second;
- CARLA elapsed simulation time -> core timestamp.

## Control Conversion

The core and CARLA use compatible normalised control ranges:

```text
Core steering [-1, 1] -> CARLA steer    [-1, 1]
Core throttle [0, 1]  -> CARLA throttle [0, 1]
Core brake    [0, 1]  -> CARLA brake    [0, 1]
```

The adapter creates a CARLA-compatible vehicle-control object and applies it
to the ego vehicle.

## CARLA Environment

CARLA is intentionally not imported when the adapter module itself is loaded.

This allows:

- CI to run without CARLA;
- teammates without CARLA to use the rest of the library;
- Webots and highway-env integrations to remain independent;
- CARLA-specific installation to use a separate compatible Python
  environment when required.

A real CARLA smoke demonstration should be added after CARLA is installed and
validated on a supported machine.

## Primary Demonstrations

The project currently has real simulator validation for:

- Webots: modular pipeline with real Faster R-CNN object detection;
- highway-env: rendering, vehicle-state reading, acceleration and braking.

CARLA currently provides an implemented and unit-tested adapter, but real
simulator validation remains future work.