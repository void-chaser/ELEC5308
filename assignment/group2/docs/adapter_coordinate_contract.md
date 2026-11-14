# Simulator-independent coordinate contract

| Data | Common core convention |
|---|---|
| World XY | metres, right-handed XY, +Z up |
| Heading | radians, CCW from +X to +Y |
| Yaw rate | radians/second, positive CCW |
| Local lane/path points | `(forward_m, lateral_m)`, left positive |
| Steering | normalized `[-1, 1]`, left positive |
| Throttle, brake | each normalized `[0, 1]` |

## Simulator boundary conversions

**Webots**: the existing project Webots demo assumes an ENU coordinate
system, GPS XY horizontal, and IMU yaw and gyro Z are CCW-positive. This
update leaves its existing adapter untouched.

**CARLA**: Unreal coordinates are left-handed, with +X forward and +Y right.
Convert `(x, y) -> (x, -y)` and yaw/yaw-rate `deg -> -rad`. Core steering
commands are left-positive, while CARLA `VehicleControl.steer` is
right-positive; keep the sign inversion in `apply_control()`.

**highway-env**: its dynamical position update uses `(cos(heading),
sin(heading))` and positive steering increases heading; do **not** invert
steering at the adapter boundary. `render()` is a world-surface image, not a
perspective camera. Longitudinal `throttle - brake` is mapped to its signed
acceleration command.

This document specifies *coordinate handedness*; it does not establish common
map origins, reference roads, or map coverage. For cross-simulator navigation,
map-specific loaders still need to create consistent Road Graphs and local
vehicle-frame waypoint sequences.
