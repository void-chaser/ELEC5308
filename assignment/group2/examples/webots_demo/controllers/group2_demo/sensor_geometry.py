"""Measured mounting of the ego lidar used by the lane-change demo controller.

The demo ego is the world BmwX5 at
examples/webots_demo/worlds/group2_city_demo.wbt lines 7412-7424:

    DEF EGO_GROUP2_RED_CAR BmwX5 {
      ...
      sensorsSlotFront [
        SickLms291 {
          translation 0.06 0 0
        }
      ]

BmwX5.proto (projects/vehicles/protos/bmw/BmwX5.proto, Webots R2025a) puts that
slot at

    Pose {
      translation 3.85 0 0.45
      children IS sensorsSlotFront
    }

so the Lidar node origin sits 3.85 + 0.06 = 3.91 m forward of the vehicle
origin and 0.45 m up. The 0.0085 m translation inside SickLms291.proto belongs
to the children Transform that draws the housing: it moves the appearance, not
the device, so it is deliberately not added here.

SickLms291.proto declares the Lidar as

    fieldOfView 3.14159
    horizontalResolution IS resolution      (default 180 beams)
    verticalFieldOfView 3.14159 / resolution
    numberOfLayers 1
    projection "cylindrical"
    maxRange 80
    noise IS noise                          (world leaves 0.0)

Webots builds beam i at theta = fov / 2 - (i + 0.5) * fov / width with +y toward
the left (WbLidar::updatePointCloud), so the range image runs from the left edge
of the field of view to the right edge. The adapter publishes exactly that
convention in every RangeScan; the unit tests pin it.

The vehicle origin is the rear axle. Its height above the road was measured by
the round-1 camera probe (camera world z 1.7388346737849 at the 1.40 m roof slot
height, road surface z 0.021) as 0.3388 m. The lidar therefore sits about
0.79 m above the road, which is the coverage limit recorded in the round-3
analysis: anything lower than that is visible to the lidar only if it is tall
enough to reach the ray, and the camera remains the low-obstacle channel.

Keeping these as a small importable module lets the offline tests assert the
published mounting without importing the Webots controller.
"""
from __future__ import annotations

#: Device name declared by SickLms291.proto.
LIDAR_NAME = "Sick LMS 291"

#: Lidar origin: metres forward of the vehicle origin (rear axle).
LIDAR_MOUNT_FORWARD_M = 3.91

#: Lidar origin: metres left of the vehicle centre line.
LIDAR_MOUNT_LEFT_M = 0.0

#: Lidar origin: metres above the vehicle origin (the slot height).
LIDAR_MOUNT_UP_M = 0.45

#: Rotation from the lidar frame to the vehicle frame (world slot has none).
LIDAR_MOUNT_YAW_RAD = 0.0

#: Measured vehicle-origin height above the road, from the round-1 probe.
VEHICLE_ORIGIN_HEIGHT_M = 0.3388

#: Derived lidar height above the road: slot height plus the origin height.
LIDAR_HEIGHT_ABOVE_ROAD_M = VEHICLE_ORIGIN_HEIGHT_M + LIDAR_MOUNT_UP_M

#: Lidar sampling period; None reuses the camera period (20 Hz in the demo).
LIDAR_PERIOD_MS = None
