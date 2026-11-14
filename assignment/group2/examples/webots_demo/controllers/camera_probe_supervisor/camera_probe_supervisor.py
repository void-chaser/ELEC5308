"""Diagnostic Supervisor: measure the real camera mount relative to the ego node.

The road-only test world is augmented with DEF PROBE_CAMERA on the camera and this Supervisor.
It reads the world poses of the ego node and the camera node, converts the camera translation
into the ego frame and the camera rotation into the ego frame, and writes camera_measurement.json.
It does not move the vehicle and does not feed the measurement back into control.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

from controller import Supervisor

OUT = Path(os.environ.get("PROBE_OUT", "."))
OUT.mkdir(parents=True, exist_ok=True)
SUPERVISOR = Supervisor()
TIMESTEP = int(SUPERVISOR.getBasicTimeStep())

for _ in range(10):
    SUPERVISOR.step()

EGO = SUPERVISOR.getFromDef("EGO_GROUP2_RED_CAR")
CAMERA = SUPERVISOR.getFromDef("PROBE_CAMERA")
if EGO is None or CAMERA is None:
    raise RuntimeError("EGO_GROUP2_RED_CAR or PROBE_CAMERA not found")

ego_position = EGO.getPosition()
ego_orientation = EGO.getOrientation()
camera_position = CAMERA.getPosition()
camera_orientation = CAMERA.getOrientation()


def transpose(matrix):
    return [matrix[0], matrix[3], matrix[6],
            matrix[1], matrix[4], matrix[7],
            matrix[2], matrix[5], matrix[8]]


def matvec(matrix, vector):
    return [
        matrix[0] * vector[0] + matrix[1] * vector[1] + matrix[2] * vector[2],
        matrix[3] * vector[0] + matrix[4] * vector[1] + matrix[5] * vector[2],
        matrix[6] * vector[0] + matrix[7] * vector[1] + matrix[8] * vector[2],
    ]


def matmul(a, b):
    out = [0.0] * 9
    for row in range(3):
        for col in range(3):
            out[row * 3 + col] = sum(a[row * 3 + k] * b[k * 3 + col] for k in range(3))
    return out


def angle_between_deg(a, b):
    la = math.sqrt(sum(v * v for v in a))
    lb = math.sqrt(sum(v * v for v in b))
    dot = sum(x * y for x, y in zip(a, b)) / (la * lb)
    return math.degrees(math.acos(max(-1.0, min(1.0, dot))))


# Webots orientation matrices are row-major and their columns are the node's local axes in
# world coordinates. The vehicle forward/left/up axes are therefore columns 0/1/2.
delta = [camera_position[i] - ego_position[i] for i in range(3)]
local = matvec(transpose(ego_orientation), delta)
relative_rotation = matmul(transpose(ego_orientation), camera_orientation)
ego_forward = [ego_orientation[0], ego_orientation[3], ego_orientation[6]]
ego_left = [ego_orientation[1], ego_orientation[4], ego_orientation[7]]
camera_axis_x = [camera_orientation[0], camera_orientation[3], camera_orientation[6]]
camera_axis_y = [camera_orientation[1], camera_orientation[4], camera_orientation[7]]
camera_axis_z = [camera_orientation[2], camera_orientation[5], camera_orientation[8]]

# Independent projection check: place small coloured markers at known world points on the
# declared lane geometry. Their image columns can be compared with any pinhole projection.
ROOT = SUPERVISOR.getRoot()
CHILDREN = ROOT.getField("children")
for name, x, colour in (("left_edge", -3.5, "1 0 0"), ("lane_centre", -1.75, "0 1 0"),
                        ("right_edge", 0.0, "0 0 1")):
    node = (
        "Solid { translation " + f"{x} -292 0.12" + " children [ Shape { "
        "appearance PBRAppearance { baseColor " + colour + " emissiveColor " + colour + " "
        "roughness 1 metalness 0 } geometry Box { size 0.12 0.12 0.12 } } ] "
        "name \"probe_marker_" + name + "\" }"
    )
    CHILDREN.importMFNodeFromString(-1, node)

measurement = {
    "schema": "camera_mount_measurement/v1",
    "ego_position_world_m": [float(v) for v in ego_position],
    "ego_orientation_world": [float(v) for v in ego_orientation],
    "camera_position_world_m": [float(v) for v in camera_position],
    "camera_orientation_world": [float(v) for v in camera_orientation],
    "camera_translation_in_ego_frame_m": [float(v) for v in local],
    "camera_translation_forward_m": float(local[0]),
    "camera_translation_left_m": float(local[1]),
    "camera_translation_up_m": float(local[2]),
    "camera_rotation_relative_to_ego": [float(v) for v in relative_rotation],
    "camera_axis_x_vs_ego_forward_deg": angle_between_deg(camera_axis_x, ego_forward),
    "camera_axis_y_vs_ego_left_deg": angle_between_deg(camera_axis_y, ego_left),
    "camera_negative_z_vs_ego_forward_deg": angle_between_deg(
        [-v for v in camera_axis_z], ego_forward),
    "camera_positive_z_vs_ego_forward_deg": angle_between_deg(camera_axis_z, ego_forward),
}
with (OUT / "camera_measurement.json").open("w", encoding="utf-8") as handle:
    json.dump(measurement, handle, indent=2)

while SUPERVISOR.step() != -1:
    pass
