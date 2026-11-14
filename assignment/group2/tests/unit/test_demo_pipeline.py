"""Tests for the modular Webots demonstration pipeline."""

import ast
import contextlib
from pathlib import Path

from examples.webots_demo.controllers.group2_demo.demo_pipeline import (
    run_autonomy_step,
)
from examples.webots_demo.controllers.group2_demo.demo_stubs import DemoPlanner

from group2_autonomy.control import BasicController
from group2_autonomy.core import (
    ControlCommand,
    ImageFrame,
    NavigationGoal,
    PerceptionResult,
    PlannedPath,
    VehicleState,
)
from group2_autonomy.planning import BasicPlanner


class FakeAdapter:
    """Minimal simulator adapter used to test the demo pipeline."""

    def __init__(
        self,
        frame: ImageFrame,
        state: VehicleState,
    ) -> None:
        self.frame = frame
        self.state = state
        self.applied_command: ControlCommand | None = None

    def read_frame(self) -> ImageFrame:
        """Return the predefined camera frame."""
        return self.frame

    def read_vehicle_state(self) -> VehicleState:
        """Return the predefined vehicle state."""
        return self.state

    def apply_control(self, command: ControlCommand) -> None:
        """Record the command sent back to the simulator."""
        self.applied_command = command


class FakePerception:
    """Minimal perception module used to test data flow."""

    def __init__(self, result: PerceptionResult) -> None:
        self.result = result
        self.received_frame: ImageFrame | None = None

    def process(self, frame: ImageFrame) -> PerceptionResult:
        """Record the input frame and return a predefined result."""
        self.received_frame = frame
        return self.result


class FakePlanner:
    """Minimal planning module used to test data flow."""

    def __init__(self, path: PlannedPath) -> None:
        self.path = path
        self.received_request: (
            tuple[VehicleState, PerceptionResult, NavigationGoal | None] | None
        ) = None

    def plan(
        self,
        vehicle_state: VehicleState,
        perception: PerceptionResult,
        goal: NavigationGoal | None = None,
    ) -> PlannedPath:
        """Record planner inputs and return a predefined path."""
        self.received_request = (
            vehicle_state,
            perception,
            goal,
        )
        return self.path


class FakeController:
    """Minimal control module used to test data flow."""

    def __init__(self, command: ControlCommand) -> None:
        self.command = command
        self.received_request: tuple[VehicleState, PlannedPath] | None = None

    def compute(
        self,
        vehicle_state: VehicleState,
        path: PlannedPath,
    ) -> ControlCommand:
        """Record controller inputs and return a predefined command."""
        self.received_request = (
            vehicle_state,
            path,
        )
        return self.command


def test_run_autonomy_step_connects_all_modules(
    sample_image_frame: ImageFrame,
    sample_vehicle_state: VehicleState,
    sample_perception_result: PerceptionResult,
    sample_navigation_goal: NavigationGoal,
    sample_planned_path: PlannedPath,
    sample_control_command: ControlCommand,
) -> None:
    """The demo pipeline should connect all core modules in the correct order."""
    adapter = FakeAdapter(
        sample_image_frame,
        sample_vehicle_state,
    )
    perception = FakePerception(sample_perception_result)
    planner = FakePlanner(sample_planned_path)
    controller = FakeController(sample_control_command)

    (
        frame,
        state,
        perception_result,
        path,
        command,
    ) = run_autonomy_step(
        adapter,
        perception,
        planner,
        controller,
        sample_navigation_goal,
    )

    assert frame is sample_image_frame
    assert state is sample_vehicle_state
    assert perception.received_frame is sample_image_frame

    assert planner.received_request == (
        sample_vehicle_state,
        sample_perception_result,
        sample_navigation_goal,
    )

    assert controller.received_request == (
        sample_vehicle_state,
        sample_planned_path,
    )

    assert perception_result is sample_perception_result
    assert path is sample_planned_path
    assert command is sample_control_command

    assert adapter.applied_command is sample_control_command


class RecordingProfiler:
    """Profiler double that records which stages the pipeline opens."""

    enabled = True

    def __init__(self) -> None:
        self.stages: list[str] = []

    def stage(self, name: str):
        self.stages.append(name)
        return contextlib.nullcontext()

    def add(self, _name: str, _seconds: float) -> None:
        return None

    def step_begin(self, **_fields: object) -> None:
        return None

    def step_end(self, **_fields: object) -> None:
        return None

    def close(self, **_summary: object) -> None:
        return None


def test_run_autonomy_step_records_every_outer_stage(
    sample_image_frame: ImageFrame,
    sample_vehicle_state: VehicleState,
    sample_perception_result: PerceptionResult,
    sample_planned_path: PlannedPath,
    sample_control_command: ControlCommand,
) -> None:
    """A supplied profiler must see all five outer pipeline stages."""
    adapter = FakeAdapter(sample_image_frame, sample_vehicle_state)
    perception = FakePerception(sample_perception_result)
    planner = FakePlanner(sample_planned_path)
    controller = FakeController(sample_control_command)
    profiler = RecordingProfiler()

    run_autonomy_step(
        adapter,
        perception,
        planner,
        controller,
        profiler=profiler,
    )

    assert {
        "read_frame",
        "read_vehicle_state",
        "perception.process",
        "planner.plan",
        "controller.compute",
        "apply_control",
    } <= set(profiler.stages)


CONTROLLER = (Path(__file__).resolve().parents[2]
              / "examples" / "webots_demo" / "controllers" / "group2_demo" / "group2_demo.py")


def _call_keywords(source: str, function: str) -> dict[str, ast.expr]:
    """Return the keyword arguments of the single call to ``function``."""
    tree = ast.parse(source)
    calls = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == function
    ]
    assert len(calls) == 1, f"expected one {function} call, found {len(calls)}"
    return {keyword.arg: keyword.value for keyword in calls[0].keywords if keyword.arg}


def test_demo_controller_forwards_its_profiler_to_the_pipeline() -> None:
    """Without this keyword the outer stages never reach the profile file."""
    source = CONTROLLER.read_text(encoding="utf-8")

    forwarded = _call_keywords(source, "run_autonomy_step")
    assert isinstance(forwarded.get("profiler"), ast.Name)
    assert forwarded["profiler"].id == "profiler"

    # The perception pipeline must be built with that same instance so its
    # stages nest inside perception.process instead of opening a second run.
    built = _call_keywords(source, "build_a2_perception")
    assert isinstance(built.get("profiler"), ast.Name)
    assert built["profiler"].id == "profiler"


def test_demo_planner_uses_local_origin_for_placeholder_path() -> None:
    """DemoPlanner should not use the simulator-global vehicle position."""
    planner = DemoPlanner()

    vehicle_state = VehicleState(
        speed_mps=5.0,
        position=(120.0, -35.0),
        heading_rad=0.5,
        yaw_rate_rad_s=0.0,
        timestamp=2.0,
    )

    perception = PerceptionResult(timestamp=2.0)

    path = planner.plan(
        vehicle_state,
        perception,
    )

    assert path.waypoints == ((0.0, 0.0),)
    assert path.target_speed_mps == 0.0
    assert path.timestamp == 2.0

def test_real_demo_modules_brake_when_lane_is_unreliable(
    sample_image_frame: ImageFrame,
) -> None:
    """The primary demo configuration should stop when no lane is reliable."""
    vehicle_state = VehicleState(
        speed_mps=2.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )
    perception_result = PerceptionResult(timestamp=1.0)

    adapter = FakeAdapter(sample_image_frame, vehicle_state)
    perception = FakePerception(perception_result)
    planner = BasicPlanner(
        cruise_speed_mps=2.5,
        minimum_speed_mps=0.0,
        min_lane_confidence=0.5,
    )
    controller = BasicController(
    speed_gain=0.5,
    lookahead_distance_m=5.0,
    )

    _, _, _, path, command = run_autonomy_step(
        adapter,
        perception,
        planner,
        controller,
    )

    assert path.target_speed_mps == 0.0
    assert command.throttle == 0.0
    assert command.brake > 0.0
    assert adapter.applied_command is command



def test_webots_traffic_adapter_runs_before_planning(
    sample_image_frame: ImageFrame,
    sample_vehicle_state: VehicleState,
    sample_perception_result: PerceptionResult,
    sample_planned_path: PlannedPath,
    sample_control_command: ControlCommand,
) -> None:
    from dataclasses import replace

    from group2_autonomy.core import TrafficCondition
    adapter = FakeAdapter(sample_image_frame, sample_vehicle_state)
    perception = FakePerception(sample_perception_result)
    planner = FakePlanner(sample_planned_path)
    controller = FakeController(sample_control_command)
    called = []

    def filter_lights(state, frame, result):
        called.append((state, frame))
        return replace(result, traffic_conditions=(
            TrafficCondition("traffic_light", "red", 0.9, distance_m=12.0),
        ))

    _, _, returned, _, _ = run_autonomy_step(
        adapter, perception, planner, controller,
        traffic_condition_adapter=filter_lights,
    )
    assert called == [(sample_vehicle_state, sample_image_frame)]
    assert planner.received_request[1] is returned
    assert returned.traffic_conditions[0].distance_m == 12.0
