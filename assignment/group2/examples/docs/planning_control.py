"""Run planning and control using synthetic perception input."""

import math

from group2_autonomy.control import BasicController
from group2_autonomy.core import LaneResult, PerceptionResult, VehicleState
from group2_autonomy.planning import BasicPlanner

state = VehicleState(
    speed_mps=2.0,
    position=(0.0, 0.0),
    heading_rad=0.0,
    yaw_rate_rad_s=0.0,
    timestamp=0.0,
)

lane = LaneResult(
    centreline=((0.0, 0.0), (5.0, 0.0), (10.0, 0.0), (20.0, 0.0)),
    confidence=1.0,
)

perception = PerceptionResult(
    timestamp=0.0,
    lane_result=lane,
    hazard_detections=(),
)

path = BasicPlanner(cruise_speed_mps=5.0).plan(state, perception)
command = BasicController().compute(state, path)

assert path.waypoints
assert math.isclose(path.target_speed_mps, 5.0)
assert math.isclose(command.steering, 0.0, abs_tol=1e-9)
assert command.throttle > 0.0 and command.brake == 0.0

print(f"target_speed_mps={path.target_speed_mps:.2f}")
print(f"steering={command.steering:.2f}")
print(f"throttle={command.throttle:.2f}")
print(f"brake={command.brake:.2f}")
