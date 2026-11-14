"""Contract tests for the shared autonomy module interfaces."""

from group2_autonomy.core import (
    ControlCommand,
    ControlModule,
    ImageFrame,
    NavigationGoal,
    PerceptionModule,
    PerceptionResult,
    PlannedPath,
    PlanningModule,
    SimulatorAdapter,
    VehicleState,
)


class StubPerceptionModule:
    """Minimal structurally compatible perception implementation."""

    def __init__(self, result: PerceptionResult) -> None:
        self._result = result
        self.last_frame: ImageFrame | None = None

    def process(self, frame: ImageFrame) -> PerceptionResult:
        self.last_frame = frame
        return self._result


class StubPlanningModule:
    """Minimal structurally compatible planning implementation."""

    def __init__(self, path: PlannedPath) -> None:
        self._path = path
        self.last_request: (
            tuple[VehicleState, PerceptionResult, NavigationGoal | None] | None
        ) = None

    def plan(
        self,
        vehicle_state: VehicleState,
        perception: PerceptionResult,
        goal: NavigationGoal | None = None,
    ) -> PlannedPath:
        self.last_request = (vehicle_state, perception, goal)
        return self._path


class StubControlModule:
    """Minimal structurally compatible control implementation."""

    def __init__(self, command: ControlCommand) -> None:
        self._command = command
        self.last_request: tuple[VehicleState, PlannedPath] | None = None

    def compute(
        self,
        vehicle_state: VehicleState,
        path: PlannedPath,
    ) -> ControlCommand:
        self.last_request = (vehicle_state, path)
        return self._command


class StubSimulatorAdapter:
    """Minimal structurally compatible simulator adapter."""

    def __init__(self, frame: ImageFrame, state: VehicleState) -> None:
        self._frame = frame
        self._state = state
        self.applied_command: ControlCommand | None = None

    def read_frame(self) -> ImageFrame:
        return self._frame

    def read_vehicle_state(self) -> VehicleState:
        return self._state

    def apply_control(self, command: ControlCommand) -> None:
        self.applied_command = command


def test_stub_modules_satisfy_runtime_protocols(
    sample_image_frame: ImageFrame,
    sample_vehicle_state: VehicleState,
    sample_perception_result: PerceptionResult,
    sample_planned_path: PlannedPath,
    sample_control_command: ControlCommand,
) -> None:
    """Structurally compatible objects should satisfy the shared Protocols."""
    assert isinstance(StubPerceptionModule(sample_perception_result), PerceptionModule)
    assert isinstance(StubPlanningModule(sample_planned_path), PlanningModule)
    assert isinstance(StubControlModule(sample_control_command), ControlModule)
    assert isinstance(
        StubSimulatorAdapter(sample_image_frame, sample_vehicle_state),
        SimulatorAdapter,
    )


def test_perception_module_contract(
    sample_image_frame: ImageFrame,
    sample_perception_result: PerceptionResult,
) -> None:
    """A perception module should accept a frame and return PerceptionResult."""
    module = StubPerceptionModule(sample_perception_result)

    result = module.process(sample_image_frame)

    assert module.last_frame is sample_image_frame
    assert isinstance(result, PerceptionResult)
    assert result.timestamp == sample_image_frame.timestamp


def test_planning_module_contract(
    sample_vehicle_state: VehicleState,
    sample_perception_result: PerceptionResult,
    sample_navigation_goal: NavigationGoal,
    sample_planned_path: PlannedPath,
) -> None:
    """A planning module should convert state and perception into a path."""
    module = StubPlanningModule(sample_planned_path)

    path = module.plan(
        sample_vehicle_state,
        sample_perception_result,
        sample_navigation_goal,
    )

    assert module.last_request == (
        sample_vehicle_state,
        sample_perception_result,
        sample_navigation_goal,
    )
    assert isinstance(path, PlannedPath)
    assert path.target_speed_mps >= 0.0


def test_control_module_contract(
    sample_vehicle_state: VehicleState,
    sample_planned_path: PlannedPath,
    sample_control_command: ControlCommand,
) -> None:
    """A control module should convert state and path into a command."""
    module = StubControlModule(sample_control_command)

    command = module.compute(sample_vehicle_state, sample_planned_path)

    assert module.last_request == (sample_vehicle_state, sample_planned_path)
    assert isinstance(command, ControlCommand)
    assert -1.0 <= command.steering <= 1.0
    assert 0.0 <= command.throttle <= 1.0
    assert 0.0 <= command.brake <= 1.0


def test_simulator_adapter_contract(
    sample_image_frame: ImageFrame,
    sample_vehicle_state: VehicleState,
    sample_control_command: ControlCommand,
) -> None:
    """An adapter should expose shared inputs and accept shared commands."""
    adapter = StubSimulatorAdapter(sample_image_frame, sample_vehicle_state)

    assert adapter.read_frame() is sample_image_frame
    assert adapter.read_vehicle_state() is sample_vehicle_state

    adapter.apply_control(sample_control_command)

    assert adapter.applied_command is sample_control_command


def test_shared_contracts_support_end_to_end_data_flow(
    sample_image_frame: ImageFrame,
    sample_vehicle_state: VehicleState,
    sample_perception_result: PerceptionResult,
    sample_navigation_goal: NavigationGoal,
    sample_planned_path: PlannedPath,
    sample_control_command: ControlCommand,
) -> None:
    """Shared contracts should connect adapter, perception, planning and control."""
    adapter = StubSimulatorAdapter(sample_image_frame, sample_vehicle_state)
    perception_module = StubPerceptionModule(sample_perception_result)
    planning_module = StubPlanningModule(sample_planned_path)
    control_module = StubControlModule(sample_control_command)

    frame = adapter.read_frame()
    state = adapter.read_vehicle_state()
    perception = perception_module.process(frame)
    path = planning_module.plan(state, perception, sample_navigation_goal)
    command = control_module.compute(state, path)
    adapter.apply_control(command)

    assert isinstance(perception, PerceptionResult)
    assert isinstance(path, PlannedPath)
    assert isinstance(command, ControlCommand)
    assert adapter.applied_command is command