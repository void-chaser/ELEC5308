"""Lidar range obstacles: ego-frame points, beam clustering and path corridor.

The module is the single place where a RangeScan becomes an obstacle. It owns
three decisions:

* which beams carry a usable return (finite, inside MAX_SCAN_RANGE_M);
* which beams belong to one object (adjacent beams whose points are closer than
  BEAM_CLUSTER_GAP_M, with a two-frame confirmation for one-beam clusters);
* whether that object lies in the corridor of the planned local path
  (point-to-polyline distance, with the path frozen and extended along its final
  tangent so that objects beyond the end of the remaining path are still
  judged). A path with fewer than two usable points cannot define a corridor,
  so the fallback corridor of :func:`fallback_corridor_path` is used instead: a
  straight line along the ego +x axis, i.e. the ego heading.

fuse_range_scan applies those decisions to the cycle's camera detections:
a detection that is associated with an in-corridor range obstacle adopts the
range geometry, a detection is only resolved as a non-threat (dropped) when at
least half of its bounding box is covered by an out-of-corridor cluster and no
in-corridor cluster covers it, a detection without such an association keeps
its camera geometry (fail-closed), and an in-corridor obstacle without a camera
detection is added as a lidar obstacle of its own.

Nothing here imports a simulator.
"""

from __future__ import annotations

import math

from group2_autonomy.core import Detection, Point2D, RangeScan

#: Beams farther than this are dropped before clustering.
#:
#: 25 m = 10 m slow distance + 3.6775 m front overhang + about 11 m of margin.
#: The useful decision horizon ends at slow_distance_m + front_overhang_m from
#: the rear axle (13.68 m), the path is extended by the same amount, and the
#: extra 11 m absorb pitch-induced ground returns and the beam spacing at the
#: far end of the corridor. Half of the device's 80 m range is never needed.
MAX_SCAN_RANGE_M = 25.0

#: Two adjacent beams join the same cluster when their points are this close.
#:
#: One beam step is 1 degree (pi / 180). At the 25 m limit that step is 0.44 m
#: on a surface facing the sensor, so 0.45 m keeps a surface contiguous all the
#: way to the range limit while still separating two objects with a real gap
#: between them.
BEAM_CLUSTER_GAP_M = 0.45

#: One-beam clusters need this many consecutive frames before they count.
SINGLE_POINT_CONFIRMATION_FRAMES = 2

#: A one-beam cluster is the same object as the previous frame's when it moved
#: less than this. At 25 m one beam step is 0.44 m and one 10 ms cycle moves the
#: ego at most 0.25 m at the 25 m/s cruise limit, so 0.75 m is a safe match.
SINGLE_POINT_MATCH_RADIUS_M = 0.75

#: Half of the 3.5 m lane spacing, i.e. the same corridor the planner uses.
LANE_HALF_WIDTH_M = 1.75

#: Minimum share of the camera bounding box that a projected range cluster must
#: cover before the cluster may stand in for the detection.
#:
#: The share is normalised by the *bbox* width, never by the narrower of the two.
#: A narrow cluster that sits inside a wide bbox is not evidence that the bbox
#: *is* that object: a pole beside the road projects inside a vehicle bbox and
#: used to score 1.0 when the denominator was min(cluster, bbox). Dropping a
#: camera detection is irreversible for the cycle, so the fusion demands that
#: the cluster explains at least half of the observed box.
ASSOCIATION_MIN_BBOX_COVERAGE = 0.5

#: Retained legacy normalisation (overlap / min(cluster width, bbox width)).
#: Nothing in the fusion uses it any more; the round-4 evidence and the
#: regression test keep it to demonstrate the difference.
LEGACY_ASSOCIATION_MIN_COLUMN_OVERLAP = 0.5

#: A cluster may be this much farther than the camera distance and still be the
#: same object. The camera range model is known to report far (1.7-2.4 m), so
#: the tolerance only rules out matching a cluster that is far behind a
#: detection.
ASSOCIATION_DISTANCE_TOLERANCE_M = 2.0


#: The corridor came from the planned local path of the cycle.
CORRIDOR_SOURCE_PLANNED_PATH = "planned_path"

#: The planned path was degenerate (fewer than two usable points), so the
#: corridor is the straight line along the ego +x axis, i.e. the ego heading.
#: Recorded on every obstacle and in the fusion diagnostics so a consumer can
#: tell a real planned-path verdict from a heading-only fallback.
CORRIDOR_SOURCE_EGO_HEADING_FALLBACK = "ego_heading_fallback"


def _usable_path_points(path) -> tuple[tuple[float, float], ...]:
    """Return the path as finite points with adjacent duplicates removed.

    A degenerate path is the reason the heading fallback exists, so the
    degeneracy test has to look at points that can actually define a segment:
    a NaN point carries no geometry and two identical points define none.
    """
    points: list[tuple[float, float]] = []
    for point in path or ():
        try:
            x, y = float(point[0]), float(point[1])
        except (TypeError, ValueError, IndexError):
            continue
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if points and points[-1] == (x, y):
            continue
        points.append((x, y))
    return tuple(points)


def fallback_corridor_path(path, extension_m: float, *, front_overhang_m: float = 0.0):
    """Return the corridor polyline, falling back to the ego heading.

    A path with at least two usable points is returned cleaned but otherwise
    unchanged (the caller still applies the tangent extension to it). A
    degenerate path -- empty, all-duplicate or carrying NaN -- cannot define a
    corridor at all, and the previous behaviour ("no corridor distance, so
    every cluster is in the corridor") made every return a stop. The fallback
    is the straight line along the ego +x axis, from the ego origin out to
    extension_m + front_overhang_m: exactly the forward horizon the extractor
    already covers for a real path.

    The line is anchored at the ego-frame origin (0, 0) rather than at the lone
    path point. The origin is the more conservative anchor: it is the ego
    itself, so the near field between the ego and any displaced point stays
    inside the corridor, and the line always spans the documented horizon.
    Anchoring at a displaced point would translate the whole corridor away
    from the ego and could judge an obstacle right in front of the bumper as
    "outside", which is the dangerous direction to be wrong in. In the
    observed degenerate cases the lone point is (0, 0) anyway, so both anchors
    coincide. The corridor half width is not part of this function and does
    not change.
    """
    points = _usable_path_points(path)
    if len(points) >= 2:
        return points
    length = max(0.0, float(extension_m)) + max(0.0, float(front_overhang_m))
    return ((0.0, 0.0), (length, 0.0))


def corridor_source_for_path(path) -> str:
    """Label which corridor fallback_corridor_path would build for a path."""
    if len(_usable_path_points(path)) >= 2:
        return CORRIDOR_SOURCE_PLANNED_PATH
    return CORRIDOR_SOURCE_EGO_HEADING_FALLBACK


def scan_points(scan: RangeScan, max_range_m: float = MAX_SCAN_RANGE_M):
    """Return (beam index, forward_m, lateral_m) for every usable beam."""
    points = []
    for index, point in enumerate(scan.points_vehicle_frame()):
        if point is None:
            continue
        forward, lateral = point
        if not (math.isfinite(forward) and math.isfinite(lateral)):
            continue
        if math.hypot(forward - scan.mount_forward_m, lateral - scan.mount_left_m) > max_range_m:
            continue
        points.append((index, float(forward), float(lateral)))
    return tuple(points)


def cluster_points(points, gap_m: float = BEAM_CLUSTER_GAP_M):
    """Group adjacent beams whose points are closer than gap_m metres.

    Adjacency is beam adjacency, not distance adjacency: a cluster is a run of
    consecutive beams, which is what a single object looks like to a planar
    scanner.
    """
    clusters = []
    current = []
    previous = None
    for index, forward, lateral in points:
        if current and index == previous[0] + 1 and math.hypot(
            forward - previous[1], lateral - previous[2]
        ) <= gap_m:
            current.append((index, forward, lateral))
        else:
            if current:
                clusters.append(tuple(current))
            current = [(index, forward, lateral)]
        previous = (index, forward, lateral)
    if current:
        clusters.append(tuple(current))
    return tuple(clusters)


def path_with_tangent_extension(path, extension_m: float):
    """Freeze the path and extend its last segment along the final tangent."""
    points = tuple((float(x), float(y)) for x, y in path or ())
    if len(points) < 2 or extension_m <= 0.0:
        return points
    (x1, y1), (x2, y2) = points[-2], points[-1]
    dx, dy = x2 - x1, y2 - y1
    length = math.hypot(dx, dy)
    if length <= 1e-9:
        return points
    return points + ((x2 + dx / length * extension_m, y2 + dy / length * extension_m),)


def point_to_polyline_distance(point: Point2D, polyline) -> float | None:
    """Shortest distance from a point to a polyline, or None for a degenerate one."""
    if len(polyline) < 2:
        return None
    px, py = point
    best = None
    for index in range(len(polyline) - 1):
        x1, y1 = polyline[index]
        x2, y2 = polyline[index + 1]
        ex, ey = x2 - x1, y2 - y1
        length_sq = ex * ex + ey * ey
        if length_sq <= 0.0:
            qx, qy = x1, y1
        else:
            t = max(0.0, min(1.0, ((px - x1) * ex + (py - y1) * ey) / length_sq))
            qx, qy = x1 + t * ex, y1 + t * ey
        distance = math.hypot(px - qx, py - qy)
        if best is None or distance < best:
            best = distance
    return best


class RangeObstacle:
    """One clustered range obstacle in the vehicle frame."""

    __slots__ = (
        "clearance_m",
        "corridor_distance_m",
        "corridor_source",
        "forward_m",
        "in_corridor",
        "lateral_bounds_m",
        "lateral_m",
        "nearest_point_m",
        "point_count",
        "points_m",
    )

    def __init__(self, *, points_m, forward_m, lateral_m, lateral_bounds_m,
                 clearance_m, in_corridor, corridor_distance_m,
                 corridor_source=CORRIDOR_SOURCE_PLANNED_PATH):
        self.points_m = points_m
        self.nearest_point_m = (forward_m, lateral_m)
        self.forward_m = forward_m
        self.lateral_m = lateral_m
        self.lateral_bounds_m = lateral_bounds_m
        self.clearance_m = clearance_m
        self.point_count = len(points_m)
        self.in_corridor = in_corridor
        self.corridor_distance_m = corridor_distance_m
        self.corridor_source = corridor_source

    def diagnostics(self) -> dict:
        return {
            "forward_m": self.forward_m,
            "lateral_m": self.lateral_m,
            "lateral_bounds_m": list(self.lateral_bounds_m),
            "clearance_m": self.clearance_m,
            "point_count": self.point_count,
            "in_corridor": self.in_corridor,
            "corridor_distance_m": self.corridor_distance_m,
            "corridor_source": self.corridor_source,
        }


class RangeObstacleExtractor:
    """Turn a range scan into corridor obstacles, with a one-frame memory.

    The memory exists only to confirm one-beam clusters: a single beam can be
    a noise return or the edge of a real object, so it is accepted only when
    the previous frame produced a one-beam cluster at the same place.
    """

    def __init__(
        self,
        front_overhang_m: float = 0.0,
        *,
        lane_half_width_m: float = LANE_HALF_WIDTH_M,
        margin_m: float = 0.35,
        slow_distance_m: float = 10.0,
        max_range_m: float = MAX_SCAN_RANGE_M,
        gap_m: float = BEAM_CLUSTER_GAP_M,
        single_point_frames: int = SINGLE_POINT_CONFIRMATION_FRAMES,
        single_point_radius_m: float = SINGLE_POINT_MATCH_RADIUS_M,
        lidar_only_half_width_m: float | None = None,
    ) -> None:
        if not math.isfinite(front_overhang_m) or front_overhang_m < 0.0:
            raise ValueError("front_overhang_m must be a non-negative finite value")
        if not math.isfinite(lane_half_width_m) or lane_half_width_m <= 0.0:
            raise ValueError("lane_half_width_m must be positive")
        if not math.isfinite(margin_m) or margin_m < 0.0:
            raise ValueError("margin_m must be non-negative")
        if not math.isfinite(slow_distance_m) or slow_distance_m <= 0.0:
            raise ValueError("slow_distance_m must be positive")
        self.front_overhang_m = float(front_overhang_m)
        self.lane_half_width_m = float(lane_half_width_m)
        self.margin_m = float(margin_m)
        self.slow_distance_m = float(slow_distance_m)
        self.max_range_m = float(max_range_m)
        self.gap_m = float(gap_m)
        self.single_point_frames = int(single_point_frames)
        self.single_point_radius_m = float(single_point_radius_m)
        # Optional vehicle-swept clearance corridor for *unmatched lidar-only*
        # points. Camera-associated objects retain the wider lane corridor.
        # None preserves the legacy behaviour everywhere outside the demo.
        if lidar_only_half_width_m is not None and (
            not math.isfinite(lidar_only_half_width_m)
            or not 0.0 < lidar_only_half_width_m <= self.corridor_half_width_m
        ):
            raise ValueError(
                "lidar_only_half_width_m must be positive and no wider than the lane corridor"
            )
        self.lidar_only_half_width_m = (
            None if lidar_only_half_width_m is None
            else float(lidar_only_half_width_m)
        )
        self._previous_single_points: tuple[tuple[float, float], ...] = ()

    @property
    def corridor_half_width_m(self) -> float:
        return self.lane_half_width_m + self.margin_m

    @property
    def extension_m(self) -> float:
        return self.slow_distance_m + self.front_overhang_m

    def _confirmed_single_point(self, forward: float, lateral: float) -> bool:
        return any(
            math.hypot(forward - other_forward, lateral - other_lateral)
            <= self.single_point_radius_m
            for other_forward, other_lateral in self._previous_single_points
        )

    def extract(self, scan: RangeScan, path) -> tuple[RangeObstacle, ...]:
        """Return every cluster of the scan with its corridor verdict."""
        points = scan_points(scan, self.max_range_m)
        clusters = cluster_points(points, self.gap_m)
        # A degenerate path cannot define a corridor. Falling back to the ego
        # heading keeps the corridor meaningful instead of judging every
        # cluster in the corridor (the pre-#31 behaviour, which turned every
        # return into a stop).
        usable_path = _usable_path_points(path)
        if len(usable_path) >= 2:
            corridor_source = CORRIDOR_SOURCE_PLANNED_PATH
            polyline = path_with_tangent_extension(usable_path, self.extension_m)
        else:
            corridor_source = CORRIDOR_SOURCE_EGO_HEADING_FALLBACK
            polyline = fallback_corridor_path(
                usable_path, self.extension_m, front_overhang_m=self.front_overhang_m
            )

        single_points = []
        obstacles = []
        for cluster in clusters:
            if len(cluster) == 1:
                _, forward, lateral = cluster[0]
                single_points.append((forward, lateral))
                if self.single_point_frames > 1 and not self._confirmed_single_point(
                    forward, lateral
                ):
                    continue
            forwards = [item[1] for item in cluster]
            laterals = [item[2] for item in cluster]
            forward = min(forwards)
            nearest = min(cluster, key=lambda item: math.hypot(item[1], item[2]))
            lateral = nearest[2]
            lateral_bounds = (min(laterals), max(laterals))
            distances = [
                distance
                for distance in (
                    point_to_polyline_distance((item[1], item[2]), polyline)
                    for item in cluster
                )
                if distance is not None
            ]
            corridor_distance = min(distances) if distances else None
            obstacles.append(RangeObstacle(
                points_m=tuple((item[1], item[2]) for item in cluster),
                forward_m=forward,
                lateral_m=lateral,
                lateral_bounds_m=lateral_bounds,
                clearance_m=forward - self.front_overhang_m,
                # No usable path means "cannot rule it out": fail closed.
                in_corridor=(
                    True if corridor_distance is None
                    else corridor_distance <= self.corridor_half_width_m
                ),
                corridor_distance_m=corridor_distance,
                corridor_source=corridor_source,
            ))
        self._previous_single_points = tuple(single_points)
        return tuple(obstacles)


def pixel_column_range(points, camera_info) -> tuple[float, float] | None:
    """Project vehicle-frame points to an image column range.

    The columns use the same pinhole convention as the ground-plane estimator:
    column = width / 2 - f * lateral / (forward - camera_forward_offset), with
    f = width / (2 * tan(horizontal_fov / 2)). Points at or behind the camera
    plane carry no column.
    """
    if not camera_info:
        return None
    try:
        width = float(camera_info["width"])
        horizontal_fov = float(camera_info["horizontal_fov_rad"])
        offset = float(camera_info.get("camera_forward_offset_m", 0.0))
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(width) and width > 0.0
            and math.isfinite(horizontal_fov) and 0.0 < horizontal_fov < math.pi
            and math.isfinite(offset)):
        return None
    focal = width / (2.0 * math.tan(horizontal_fov / 2.0))
    columns = []
    for forward, lateral in points:
        depth = forward - offset
        if depth <= 0.5:
            continue
        columns.append(width / 2.0 - focal * lateral / depth)
    if not columns:
        return None
    return (min(columns), max(columns))


def _bbox_coverage_ratio(cluster_columns, bbox_columns) -> float:
    """Share of the bbox width covered by the projected cluster columns."""
    left = max(cluster_columns[0], bbox_columns[0])
    right = min(cluster_columns[1], bbox_columns[1])
    overlap = max(0.0, right - left)
    width = bbox_columns[1] - bbox_columns[0]
    if width <= 1e-6:
        return 0.0
    return min(1.0, overlap / width)


def _column_overlap_ratio(cluster_columns, bbox_columns) -> float:
    """Legacy overlap share, normalised by the narrower of the two intervals.

    Kept for the round-3/round-4 evidence and the regression test only: the
    fusion no longer uses this denominator (see _bbox_coverage_ratio).
    """
    left = max(cluster_columns[0], bbox_columns[0])
    right = min(cluster_columns[1], bbox_columns[1])
    overlap = max(0.0, right - left)
    width = min(cluster_columns[1] - cluster_columns[0],
                bbox_columns[1] - bbox_columns[0])
    if width <= 1e-6:
        return 0.0
    return overlap / width


def lidar_detection(obstacle: RangeObstacle, timestamp: float) -> Detection:
    """Build the Detection the planner consumes for a lidar-only obstacle."""
    return Detection(
        bounding_box=(0.0, 0.0, 0.0, 0.0),
        class_name="lidar_obstacle",
        confidence=1.0,
        distance_m=max(0.0, obstacle.forward_m),
        lateral_bounds_m=obstacle.lateral_bounds_m,
        observed_at=timestamp,
        ground_contact_visible=True,
        corridor_confirmed=True,
        geometry_source="lidar",
    )


def fuse_range_scan(
    *,
    scan: RangeScan | None,
    detections,
    camera_info,
    path,
    extractor: RangeObstacleExtractor,
    association_overlap: float = ASSOCIATION_MIN_BBOX_COVERAGE,
    association_tolerance_m: float = ASSOCIATION_DISTANCE_TOLERANCE_M,
):
    """Fuse one range scan into the cycle's camera detections.

    A camera detection is only resolved as a non-threat (and dropped) when all
    of the following hold:

    (a) no in-corridor cluster covers at least 'association_overlap' of the
        bbox width (so a threat is never dropped);
    (b) at least one out-of-corridor cluster covers that same share of the bbox
        width (so a narrow pole inside a wide box proves nothing);
    (c) that cluster's nearest forward distance is at most
        'detection.distance_m + association_tolerance_m' (so a cluster far
        behind the detection is not used as evidence).

    If an in-corridor cluster satisfies (a)'s coverage, the nearest such cluster
    supplies the geometry and the detection is kept: threat evidence always
    wins. Everything else keeps the camera detection (fail-closed).

    Returns (detections, diagnostics). detections keeps the camera detections
    in their original order, with range geometry substituted for the associated
    ones, followed by the lidar-only obstacles.
    """
    if scan is None:
        return tuple(detections), None

    obstacles = extractor.extract(scan, path)
    projected = {
        index: pixel_column_range(obstacle.points_m, camera_info)
        for index, obstacle in enumerate(obstacles)
    }

    kept = []
    associated_count = 0
    dropped_count = 0
    unassociated_count = 0
    associated_obstacles = set()
    for detection in detections:
        match = None
        drop_candidate = None
        if detection.distance_m is not None:
            bbox_columns = (detection.bounding_box[0], detection.bounding_box[2])
            for index, obstacle in enumerate(obstacles):
                columns = projected.get(index)
                if columns is None:
                    continue
                if obstacle.forward_m > detection.distance_m + association_tolerance_m:
                    continue
                coverage = _bbox_coverage_ratio(columns, bbox_columns)
                if coverage < association_overlap:
                    continue
                if obstacle.in_corridor:
                    # Threat priority: the nearest in-corridor cluster supplies
                    # the geometry, whatever else projects into the same box.
                    if match is None or obstacle.forward_m < obstacles[match].forward_m:
                        match = index
                elif (drop_candidate is None
                      or obstacle.forward_m < obstacles[drop_candidate].forward_m):
                    drop_candidate = index
        if match is None and drop_candidate is None:
            unassociated_count += 1
            kept.append(detection)
            continue
        if match is None:
            # No in-corridor cluster explains the bbox, and an out-of-corridor
            # cluster covers at least half of it: the range sensor resolved this
            # detection as outside the planned corridor. It is not a threat and
            # must not stop the car on the camera's inflated lateral extent.
            associated_obstacles.add(drop_candidate)
            associated_count += 1
            dropped_count += 1
            continue
        associated_count += 1
        associated_obstacles.add(match)
        obstacle = obstacles[match]
        kept.append(Detection(
            bounding_box=detection.bounding_box,
            class_name=detection.class_name,
            confidence=detection.confidence,
            tracking_id=detection.tracking_id,
            distance_m=max(0.0, obstacle.forward_m),
            lateral_bounds_m=obstacle.lateral_bounds_m,
            observed_at=detection.observed_at,
            is_fresh=detection.is_fresh,
            ground_contact_visible=True,
            truncated_left=detection.truncated_left,
            truncated_right=detection.truncated_right,
            corridor_confirmed=True,
            geometry_source="lidar",
        ))

    lidar_only = []
    roadside_lidar_only_ignored = []
    for index, obstacle in enumerate(obstacles):
        if index in associated_obstacles or not obstacle.in_corridor:
            continue
        # A pole beside the road can be 2.05 m from the planned path: inside
        # the generous 2.10 m lane/association corridor, but entirely outside
        # the vehicle's swept body and localisation margin. Such an unpaired
        # narrow cluster must not command a full brake.
        #
        # This gate is applied ONLY to LiDAR-only returns with a reliable
        # planned path. It NEVER suppresses camera detections, a LiDAR cluster
        # associated with a camera object, or any return when the path itself
        # is missing/degenerate (where we keep the fail-closed fallback).
        # A very narrow roadside return may fall just inside the generous
        # LiDAR-only safety band even though its entire measured extent is
        # beyond the vehicle body plus localisation error. Require a valid
        # path, no camera association, a small *measured* lateral footprint,
        # and all return points outside the swept-body envelope. This does
        # not exclude broad clusters (cars/people), camera-confirmed objects,
        # or obstacles inside the actual swept path.
        lateral_min, lateral_max = obstacle.lateral_bounds_m
        narrow_outside_body = (
            extractor.lidar_only_half_width_m is not None
            and obstacle.corridor_source == CORRIDOR_SOURCE_PLANNED_PATH
            and obstacle.corridor_distance_m is not None
            and lateral_max - lateral_min <= 0.25
            and obstacle.corridor_distance_m
            > extractor.lidar_only_half_width_m - 0.30
            and obstacle.corridor_distance_m > 1.45
        )
        if (
            extractor.lidar_only_half_width_m is not None
            and obstacle.corridor_source == CORRIDOR_SOURCE_PLANNED_PATH
            and obstacle.corridor_distance_m is not None
            and (
                obstacle.corridor_distance_m > extractor.lidar_only_half_width_m
                or narrow_outside_body
            )
        ):
            roadside_lidar_only_ignored.append(obstacle)
            continue
        lidar_only.append(lidar_detection(obstacle, scan.timestamp))
    kept.extend(lidar_only)

    in_corridor = [obstacle for obstacle in obstacles if obstacle.in_corridor]
    nearest = min(in_corridor, key=lambda item: item.forward_m, default=None)
    nearest_index = obstacles.index(nearest) if nearest is not None else None
    diagnostics = {
        "scan_timestamp_s": float(scan.timestamp),
        "beam_count": len(scan.ranges_m),
        "usable_beams": len(scan_points(scan, extractor.max_range_m)),
        "cluster_count": len(obstacles),
        "in_corridor_count": len(in_corridor),
        "lidar_only_count": len(lidar_only),
        "roadside_lidar_only_ignored": len(roadside_lidar_only_ignored),
        "nearest_roadside_lidar_only_ignored": (
            min(roadside_lidar_only_ignored, key=lambda item: item.forward_m).diagnostics()
            if roadside_lidar_only_ignored else None
        ),
        "lidar_only_half_width_m": extractor.lidar_only_half_width_m,
        "associated_detections": associated_count,
        "unassociated_camera_detections": unassociated_count,
        "dropped_detections": dropped_count,
        "nearest_in_corridor": (
            None if nearest is None else {
                **nearest.diagnostics(),
                "associated": nearest_index in associated_obstacles,
            }
        ),
        "corridor_half_width_m": extractor.corridor_half_width_m,
        "path_extension_m": extractor.extension_m,
        # Which corridor judged these clusters: the planned path, or the ego
        # heading because the path was degenerate. The half width is the same
        # in both cases.
        "corridor_source": corridor_source_for_path(path),
    }
    return tuple(kept), diagnostics
