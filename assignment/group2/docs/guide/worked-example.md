# Worked example: planning and control

This example constructs synthetic perception data and passes it through
the real planner and controller. No simulator, camera, or model weights
are required.

## Scenario

The vehicle travels at 2 m/s on a straight lane.
The requested cruise speed is 5 m/s, with no detected hazards.
Lane points use (forward metres, lateral metres), with positive lateral
coordinates pointing left.

## Run

From the repository root, using the documentation environment:

    python examples/docs/planning_control.py

## Source

    --8<-- "planning_control.py"

## Expected output

    target_speed_mps=5.00
    steering=0.00
    throttle=0.36
    brake=0.00

Steering, throttle, and brake are normalized commands, not physical angles
or accelerations. These values describe this specific synthetic scenario
with the current default parameters.

This demonstrates API usage only. It does not validate visual perception,
simulator integration, or closed-loop driving performance.
