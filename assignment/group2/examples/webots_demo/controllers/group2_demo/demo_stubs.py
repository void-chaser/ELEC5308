"""Temporary core-module stubs for Webots integration testing."""

from group2_autonomy.core import (
    ControlCommand,
    ImageFrame,
    NavigationGoal,
    PerceptionResult,
    PlannedPath,
    VehicleState,
)

DEMO_DRIVE_DURATION_S = 2.0
DEMO_THROTTLE = 0.2


class DemoPerception:
    """Minimal perception stub used only for simulator integration testing.

    This class intentionally performs no perception algorithm.  It produces a
    valid PerceptionResult so that the Webots demo can exercise the complete
    core interface chain before the team's real perception module is plugged
    in.
    """

    def process(self, frame: ImageFrame) -> PerceptionResult:
        """Return an empty perception result for the current frame."""
        return PerceptionResult(timestamp=frame.timestamp)


class DemoPlanner:
    """Minimal planner stub used only for simulator integration testing.

    The planner returns the local vehicle origin as a placeholder path.
    It exists only to validate the PlanningModule interface and will be
    replaced by the team's real planning implementation.
    """

    def plan(
        self,
        vehicle_state: VehicleState,
        perception: PerceptionResult,
        goal: NavigationGoal | None = None,
    ) -> PlannedPath:
        """Return a placeholder path for the current simulation step."""
        del perception, goal

        return PlannedPath(
            waypoints=((0.0, 0.0),),
            target_speed_mps=0.0,
            timestamp=vehicle_state.timestamp,
        )


class DemoController:
    """Minimal controller stub used only for simulator integration testing.

    The controller reproduces the original Webots smoke-test behaviour:
    drive straight briefly, then apply full braking.  It is not intended to
    replace the team's real path-following and speed-control module.
    """

    def compute(
        self,
        vehicle_state: VehicleState,
        path: PlannedPath,
    ) -> ControlCommand:
        """Return a deterministic command for Webots pipeline validation."""
        del path

        if vehicle_state.timestamp < DEMO_DRIVE_DURATION_S:
            return ControlCommand(
                steering=0.0,
                throttle=DEMO_THROTTLE,
                brake=0.0,
                timestamp=vehicle_state.timestamp,
            )

        return ControlCommand(
            steering=0.0,
            throttle=0.0,
            brake=1.0,
            timestamp=vehicle_state.timestamp,
        )