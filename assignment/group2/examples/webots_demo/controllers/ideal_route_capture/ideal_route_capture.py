"""Deterministic Webots image capture along a road-defined ideal route.

The controller runs on the ego ``BmwX5`` itself with ``supervisor TRUE``.
It moves the vehicle along a fixed lateral offset from ``DEF CAPTURE_ROAD``
and records the existing front camera without depending on perception or
closed-loop control.
"""

from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[4]
DEFAULT_OUTPUT_ROOT = PROJECT_ROOT / "runs" / "ideal_route_capture"


@dataclass(frozen=True)
class RouteSample:
    """One sampled vehicle pose on the closed ideal route."""

    distance_m: float
    x: float
    y: float
    yaw_rad: float
    segment_index: int


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _closed_points(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if len(points) < 2:
        raise ValueError("CAPTURE_ROAD requires at least two wayPoints")
    if math.dist(points[0], points[-1]) > 1e-6:
        return [*points, points[0]]
    return points


def sample_closed_route(
    points: list[tuple[float, float]],
    *,
    spacing_m: float,
    right_offset_m: float,
) -> tuple[list[RouteSample], float]:
    """Sample a closed polyline and offset poses to the driver's right."""

    if spacing_m <= 0:
        raise ValueError("spacing_m must be positive")

    points = _closed_points(points)
    segments: list[tuple[float, float, float, float, float]] = []
    total_length = 0.0
    for start, end in pairwise(points):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            continue
        segments.append((total_length, length, start[0], start[1], math.atan2(dy, dx)))
        total_length += length

    if not segments:
        raise ValueError("CAPTURE_ROAD wayPoints contain no non-zero segments")

    sample_count = max(1, math.ceil(total_length / spacing_m))
    samples: list[RouteSample] = []
    segment_index = 0
    for sample_index in range(sample_count):
        distance_m = min(sample_index * spacing_m, math.nextafter(total_length, 0.0))
        while segment_index + 1 < len(segments) and distance_m >= segments[segment_index + 1][0]:
            segment_index += 1

        segment_start, _segment_length, x0, y0, yaw = segments[segment_index]
        along = distance_m - segment_start
        tangent_x = math.cos(yaw)
        tangent_y = math.sin(yaw)
        centre_x = x0 + tangent_x * along
        centre_y = y0 + tangent_y * along

        # A right-hand unit normal for a forward tangent (tx, ty) is (ty, -tx).
        x = centre_x + tangent_y * right_offset_m
        y = centre_y - tangent_x * right_offset_m
        samples.append(RouteSample(distance_m, x, y, yaw, segment_index))

    return samples, total_length


def _curvature(samples: list[RouteSample], index: int, total_length: float) -> float:
    if len(samples) < 3:
        return 0.0
    previous = samples[(index - 1) % len(samples)]
    following = samples[(index + 1) % len(samples)]
    delta_yaw = _wrap_angle(following.yaw_rad - previous.yaw_rad)
    delta_distance = following.distance_m - previous.distance_m
    if index == 0 or index == len(samples) - 1:
        delta_distance += total_length
    return delta_yaw / max(delta_distance, 1e-6)


def _turn_category(curvature: float) -> str:
    if curvature < -0.0025:
        return "right"
    if curvature > 0.0025:
        return "left"
    return "straight"


def _camera_extrinsics(camera_node, road_node) -> dict[str, float]:
    """Return the raw camera pose needed for ground-plane calibration."""

    camera_position = camera_node.getPosition()
    road_position = road_node.getPosition()
    orientation = camera_node.getOrientation()
    forward_x = float(orientation[0])
    forward_y = float(orientation[3])
    forward_z = float(orientation[6])
    horizontal_forward = math.hypot(forward_x, forward_y)
    if horizontal_forward <= 1e-9:
        raise RuntimeError("Camera forward axis has no horizontal component")

    result = {
        "camera_x_m": float(camera_position[0]),
        "camera_y_m": float(camera_position[1]),
        "camera_z_m": float(camera_position[2]),
        "camera_height_m": float(camera_position[2] - road_position[2]),
        "camera_yaw_rad": math.atan2(forward_y, forward_x),
        # Positive pitch means downward, matching the deployment adapter.
        "camera_pitch_rad": math.atan2(-forward_z, horizontal_forward),
    }
    for row in range(3):
        for column in range(3):
            result[f"camera_r{row}{column}"] = float(orientation[row * 3 + column])
    return result


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--variant", default="capture")
    parser.add_argument("--lane-offset-m", type=float, default=5.4)
    parser.add_argument("--spacing-m", type=float, default=2.0)
    parser.add_argument("--settle-steps", type=int, default=1)
    parser.add_argument("--output-root", type=Path, default=DEFAULT_OUTPUT_ROOT)
    parser.add_argument("--max-samples", type=int)
    parser.add_argument("--quit-on-complete", action="store_true")
    return parser.parse_args()


def main() -> None:
    # Import only inside Webots so this file can still be compile-checked on CI hosts.
    from controller import Supervisor

    args = _parse_args()
    robot = Supervisor()
    timestep = int(robot.getBasicTimeStep())
    camera = robot.getDevice("camera")
    if camera is None:
        raise RuntimeError("The ego vehicle must expose a Camera named 'camera'")
    camera.enable(timestep)
    camera_node = robot.getFromDevice(camera._tag)
    if camera_node is None:
        raise RuntimeError("Supervisor could not resolve the Camera node")

    road = robot.getFromDef("CAPTURE_ROAD")
    if road is None:
        raise RuntimeError("World must define the road as DEF CAPTURE_ROAD")
    waypoints_field = road.getField("wayPoints")
    waypoints = [
        tuple(waypoints_field.getMFVec3f(index)[:2]) for index in range(waypoints_field.getCount())
    ]
    samples, total_length = sample_closed_route(
        waypoints,
        spacing_m=args.spacing_m,
        right_offset_m=args.lane_offset_m,
    )
    if args.max_samples is not None:
        samples = samples[: max(args.max_samples, 0)]

    ego = robot.getSelf()
    translation_field = ego.getField("translation")
    rotation_field = ego.getField("rotation")
    initial_translation = translation_field.getSFVec3f()
    z = initial_translation[2]

    output_dir = args.output_root / args.variant
    image_dir = output_dir / "images"
    image_dir.mkdir(parents=True, exist_ok=True)
    metadata_path = output_dir / "metadata.csv"

    if robot.step(timestep) == -1:
        return

    columns = (
        "sample_index",
        "distance_m",
        "x_m",
        "y_m",
        "z_m",
        "yaw_rad",
        "curvature_rad_per_m",
        "turn_category",
        "segment_index",
        "marking_mode",
        "lane_offset_m",
        "camera_width",
        "camera_height",
        "camera_horizontal_fov_rad",
        "camera_x_m",
        "camera_y_m",
        "camera_z_m",
        "camera_height_m",
        "camera_yaw_rad",
        "camera_pitch_rad",
        "camera_r00",
        "camera_r01",
        "camera_r02",
        "camera_r10",
        "camera_r11",
        "camera_r12",
        "camera_r20",
        "camera_r21",
        "camera_r22",
        "image_path",
    )
    with metadata_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()

        for index, sample in enumerate(samples):
            translation_field.setSFVec3f([sample.x, sample.y, z])
            rotation_field.setSFRotation([0.0, 0.0, 1.0, sample.yaw_rad])
            ego.resetPhysics()

            for _ in range(max(args.settle_steps, 1)):
                if robot.step(timestep) == -1:
                    return

            image_name = f"frame_{index:05d}.png"
            image_path = image_dir / image_name
            if camera.saveImage(str(image_path), 100) != 0:
                raise RuntimeError(f"Failed to save camera frame: {image_path}")

            curvature = _curvature(samples, index, total_length)
            camera_extrinsics = _camera_extrinsics(camera_node, road)
            writer.writerow(
                {
                    "sample_index": index,
                    "distance_m": f"{sample.distance_m:.3f}",
                    "x_m": f"{sample.x:.6f}",
                    "y_m": f"{sample.y:.6f}",
                    "z_m": f"{z:.6f}",
                    "yaw_rad": f"{sample.yaw_rad:.8f}",
                    "curvature_rad_per_m": f"{curvature:.8f}",
                    "turn_category": _turn_category(curvature),
                    "segment_index": sample.segment_index,
                    "marking_mode": args.variant,
                    "lane_offset_m": f"{args.lane_offset_m:.3f}",
                    "camera_width": camera.getWidth(),
                    "camera_height": camera.getHeight(),
                    "camera_horizontal_fov_rad": f"{camera.getFov():.8f}",
                    **{
                        key: f"{value:.8f}"
                        for key, value in camera_extrinsics.items()
                    },
                    "image_path": str(image_path.relative_to(output_dir)),
                }
            )
            stream.flush()

    print(
        "Ideal-route capture complete: "
        f"variant={args.variant} samples={len(samples)} distance={total_length:.1f}m "
        f"output={output_dir}"
    )
    if args.quit_on_complete:
        robot.simulationQuit(0)
    else:
        robot.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)


if __name__ == "__main__":
    main()
