"""Measured Webots ego-camera extrinsics used by the lane-change demo controller.

The demo camera lives in the BmwX5 roof slot:

* BmwX5.proto extensionSlot: Pose { translation 1 0 1.45 } for sensorsSlotTop;
* examples/webots_demo/worlds/group2_city_demo.wbt lines 7425-7450:
  Camera { translation 0.72 0 -0.05  fieldOfView 1  width 320  height 180 }.

The values below were measured once with a Supervisor probe on the committed
city world (issue #29, run id issue29-rootcause-20261022-a1,
docs/issue29-evidence/issue29-rootcause-20261022-a1/probe/probe_record.json);
the probe froze the ego at the issue stop pose and read the camera node pose
from the scene graph.

* camera world z: 1.7388346737849 m
* road surface z (GRID_ASPHALT spline): 0.021 m
* height above the road: 1.7178 m (the adapter previously used 1.40, which is
  the height above the vehicle origin, not above the road: 18.5 percent low)
* pitch/yaw of the optical axis in the ego frame: 0.0 rad (within 3e-19)
* forward offset camera to vehicle origin: 1.7200 m (the planned path is
  expressed from the vehicle origin, the range model from the camera)

Keeping these as a small importable module lets the offline tests assert the
published camera metadata without importing the Webots controller.
"""
from __future__ import annotations

import math

#: Measured camera height above the road surface, in metres.
CAMERA_HEIGHT_M = 1.7178

#: Measured camera pitch relative to the ego frame (positive = downward).
CAMERA_PITCH_RAD = 0.0

#: Measured forward distance from the camera optical centre to the ego origin.
CAMERA_FORWARD_OFFSET_M = 1.72

#: Horizontal field of view of the demo Camera node (world fieldOfView 1).
CAMERA_HORIZONTAL_FOV_RAD = 1.0

#: Demo camera image size.
CAMERA_IMAGE_WIDTH_PX = 320
CAMERA_IMAGE_HEIGHT_PX = 180


def near_blind_distance_m(
    camera_height_m: float = CAMERA_HEIGHT_M,
    horizontal_fov_rad: float = CAMERA_HORIZONTAL_FOV_RAD,
    image_width_px: int = CAMERA_IMAGE_WIDTH_PX,
    image_height_px: int = CAMERA_IMAGE_HEIGHT_PX,
) -> float:
    """Closest ground distance a level camera can still see.

    The lowest image row looks vertical_fov/2 below the horizon, so the ground
    contact of anything nearer than this lands outside the frame and the
    ground-plane estimate saturates there.
    """
    vertical_fov_rad = 2.0 * math.atan(
        (image_height_px / image_width_px) * math.tan(horizontal_fov_rad / 2.0)
    )
    return camera_height_m / math.tan(vertical_fov_rad / 2.0)
