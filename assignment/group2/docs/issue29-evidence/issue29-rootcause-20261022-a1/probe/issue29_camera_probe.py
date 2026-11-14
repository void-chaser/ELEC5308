"""One-shot Supervisor probe: real camera extrinsics + ground-truth geometry.

Used by issue #29 phase A. Read-only: it never changes the scene, it only
measures node poses, reads the ground-truth bounding objects, saves one camera
frame at the recorded stop pose, and quits.

Deployed as a temporary copy under examples/webots_demo/controllers/ because
Webots resolves controller names relative to the project root; the orchestrator
deletes that copy again after the run (see run_camera_probe.py).
"""
from __future__ import annotations

import json
import math
import os
import traceback
from pathlib import Path

LOG_HANDLE = None


def log(message: str) -> None:
    """Append a progress line to the probe log and flush immediately."""
    if LOG_HANDLE is None:
        return
    LOG_HANDLE.write(message + chr(10))
    LOG_HANDLE.flush()


def _axes(orientation):
    """Rotation matrix columns: local x, y, z expressed in world coordinates."""
    return {
        "x": [float(orientation[0]), float(orientation[3]), float(orientation[6])],
        "y": [float(orientation[1]), float(orientation[4]), float(orientation[7])],
        "z": [float(orientation[2]), float(orientation[5]), float(orientation[8])],
    }


def _node_pose(node):
    return {
        "position": [float(v) for v in node.getPosition()],
        "orientation": [float(v) for v in node.getOrientation()],
    }


def _dump_shape(node, depth=0, errors=None, limit=200):
    """Collect Box sizes reachable from a bounding object (diagnostic only).

    Deliberately defensive: an unexpected field must never hang the probe, so
    only known child containers are traversed and the fan-out is bounded.
    """
    if node is None or depth > 4 or limit <= 0:
        return []
    try:
        type_name = node.getTypeName()
    except Exception as error:  # noqa: BLE001
        if errors is not None:
            errors.append("getTypeName: %r" % (error,))
        return []
    found = []
    log("dump_shape depth=%d type=%s" % (depth, type_name))
    if type_name == "Box":
        try:
            found.append({"type": type_name, "size": [float(v) for v in node.getField("size").getSFVec3f()]})
        except Exception as error:  # noqa: BLE001
            if errors is not None:
                errors.append("box size: %r" % (error,))
        return found
    if type_name not in {"Union", "Group", "Pose", "Solid", "Transform", "Slot"}:
        return found
    try:
        field = node.getField("children")
        count = 0 if field is None else min(int(field.getCount()), limit)
    except Exception as error:  # noqa: BLE001
        if errors is not None:
            errors.append("children count: %r" % (error,))
        return found
    for index in range(count):
        try:
            child = field.getMFNode(index)
        except Exception as error:  # noqa: BLE001
            if errors is not None:
                errors.append("getMFNode(%d): %r" % (index, error))
            continue
        found.extend(_dump_shape(child, depth + 1, errors, limit - len(found)))
        if len(found) >= limit:
            break
    return found


def _safe(record, key, function):
    log("section start: " + key)
    try:
        record[key] = function()
        log("section done: " + key)
    except Exception as error:  # noqa: BLE001
        record.setdefault("errors", []).append(
            "%s: %s" % (key, traceback.format_exc().splitlines()[-1]))
        log("section failed: %s: %r" % (key, error))


def main() -> int:
    global LOG_HANDLE
    from controller import Supervisor  # imported only inside Webots

    out_path = Path(os.environ["ISSUE29_PROBE_OUT"])
    image_path = Path(os.environ["ISSUE29_PROBE_IMAGE"])
    log_path = Path(os.environ.get("ISSUE29_PROBE_LOG", str(out_path.parent / "probe.log")))
    settle_steps = int(os.environ.get("ISSUE29_PROBE_STEPS", "25"))
    LOG_HANDLE = log_path.open("w", encoding="utf-8")
    log("controller start")

    robot = Supervisor()
    record = {"errors": []}
    log("supervisor=%s timestep=%s" % (robot.getSupervisor(), robot.getBasicTimeStep()))

    camera = robot.getDevice("camera")
    log("camera device=%r" % (camera,))
    timestep = int(robot.getBasicTimeStep())
    camera.enable(timestep)
    for index in range(settle_steps):
        if robot.step(timestep) == -1:
            log("step returned -1 at %d" % index)
            break
    log("stepped %d times, t=%.3f" % (settle_steps, robot.getTime()))
    record["simulation_time_s"] = robot.getTime()
    record["timestep_ms"] = timestep

    if camera.saveImage(str(image_path), 100) != 0:
        record["errors"].append("saveImage failed")
    log("image saved")
    record["image_path"] = str(image_path)

    _safe(record, "camera", lambda: {
        "fov_rad": float(camera.getFov()),
        "width": int(camera.getWidth()),
        "height": int(camera.getHeight()),
        "tag": getattr(camera, "_tag", None),
        "node_type": robot.getFromDevice(getattr(camera, "_tag", None)).getTypeName(),
        **_node_pose(robot.getFromDevice(getattr(camera, "_tag", None))),
    })
    _safe(record, "ego", lambda: {
        "def": "EGO_GROUP2_RED_CAR",
        "node_type": robot.getSelf().getTypeName(),
        **_node_pose(robot.getSelf()),
    })
    _safe(record, "parked_car", lambda: {
        "def": "GRID_PARKED_006",
        "node_type": robot.getFromDef("GRID_PARKED_006").getTypeName(),
        **_node_pose(robot.getFromDef("GRID_PARKED_006")),
    })
    _safe(record, "ground", lambda: {
        "def": "GRID_GROUND",
        "position": [float(v) for v in robot.getFromDef("GRID_GROUND").getPosition()],
        "node_type": robot.getFromDef("GRID_GROUND").getTypeName(),
    })
    _safe(record, "parked_bounding", lambda: _dump_shape(
        robot.getFromDef("GRID_PARKED_006").getField("boundingObject").getSFNode(),
        errors=record["errors"]))

    if "camera" in record and "ego" in record:
        camera_axes = _axes(record["camera"]["orientation"])
        ego_axes = _axes(record["ego"]["orientation"])
        record["camera"]["axes_world"] = camera_axes
        record["ego"]["axes_world"] = ego_axes
        rel = [record["camera"]["position"][i] - record["ego"]["position"][i] for i in range(3)]
        ego_x, ego_y, ego_z = ego_axes["x"], ego_axes["y"], ego_axes["z"]
        record["camera_in_ego_frame"] = {
            "forward_m": sum(rel[i] * ego_x[i] for i in range(3)),
            "left_m": sum(rel[i] * ego_y[i] for i in range(3)),
            "up_m": sum(rel[i] * ego_z[i] for i in range(3)),
        }
        for axis in ("x", "y", "z"):
            vector = camera_axes[axis]
            forward_c = sum(vector[i] * ego_x[i] for i in range(3))
            left_c = sum(vector[i] * ego_y[i] for i in range(3))
            up_c = sum(vector[i] * ego_z[i] for i in range(3))
            record.setdefault("camera_axis_in_ego_frame", {})[axis] = {
                "forward": forward_c,
                "left": left_c,
                "up": up_c,
                "pitch_down_rad": math.atan2(-up_c, math.hypot(forward_c, left_c)),
                "yaw_rad": math.atan2(left_c, forward_c),
            }
        record["camera_height_above_world_z0_m"] = record["camera"]["position"][2]
        record["parked_in_ego_frame"] = {
            "forward_m": sum(
                (record["parked_car"]["position"][i] - record["ego"]["position"][i]) * ego_x[i]
                for i in range(3)),
            "left_m": sum(
                (record["parked_car"]["position"][i] - record["ego"]["position"][i]) * ego_y[i]
                for i in range(3)),
        }

    out_path.write_text(json.dumps(record, indent=2) + chr(10), encoding="utf-8")
    log("record written")
    robot.simulationQuit(0)
    log("simulationQuit called")
    return 0


try:
    main()
except Exception:  # noqa: BLE001
    log("FATAL " + traceback.format_exc())
    raise
