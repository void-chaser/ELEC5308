"""Shared data structures and module interfaces."""

from .interfaces import (
    ControlModule,
    PerceptionModule,
    PlanningModule,
    SimulatorAdapter,
)
from .types import (
    BoundingBox,
    ControlCommand,
    Detection,
    ImageFrame,
    LaneResult,
    NavigationGoal,
    PerceptionResult,
    PlannedPath,
    Point2D,
    RangeScan,
    SegmentationResult,
    TrafficCondition,
    VehicleState,
)

__all__ = [
    "BoundingBox",
    "ControlCommand",
    "ControlModule",
    "Detection",
    "ImageFrame",
    "LaneResult",
    "NavigationGoal",
    "PerceptionModule",
    "PerceptionResult",
    "PlannedPath",
    "PlanningModule",
    "Point2D",
    "RangeScan",
    "SegmentationResult",
    "SimulatorAdapter",
    "TrafficCondition",
    "VehicleState",
]