"""Protocols defining the simulator-independent module contracts."""

from typing import Protocol, runtime_checkable

from .types import (
    ControlCommand,
    ImageFrame,
    NavigationGoal,
    PerceptionResult,
    PlannedPath,
    VehicleState,
)


@runtime_checkable
class PerceptionModule(Protocol):
    """Contract for a combined perception pipeline."""

    def process(self, frame: ImageFrame) -> PerceptionResult:
        """Process one camera frame and return combined perception results."""
        ...


@runtime_checkable
class PlanningModule(Protocol):
    """Contract for local path-planning modules."""

    def plan(
        self,
        vehicle_state: VehicleState,
        perception: PerceptionResult,
        goal: NavigationGoal | None = None,
    ) -> PlannedPath:
        """Generate a local path from the current state and perception results."""
        ...


@runtime_checkable
class ControlModule(Protocol):
    """Contract for steering and speed-control modules."""

    def compute(
        self,
        vehicle_state: VehicleState,
        path: PlannedPath,
    ) -> ControlCommand:
        """Compute a simulator-independent vehicle control command."""
        ...


@runtime_checkable
class SimulatorAdapter(Protocol):
    """Contract separating simulator APIs from the autonomy library."""

    def read_frame(self) -> ImageFrame:
        """Return the latest simulator camera frame."""
        ...

    def read_vehicle_state(self) -> VehicleState:
        """Return the latest simulator-independent vehicle state."""
        ...

    def apply_control(self, command: ControlCommand) -> None:
        """Convert and apply a control command to the simulator."""
        ...