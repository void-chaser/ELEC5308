"""Diagnostic: hold the ego still and capture fresh camera frames.

This controller is not part of the production road-only mode. It is used only by the static
perception diagnosis: the vehicle is placed by the world file, the controller applies full
brake, waits for the suspension to settle, then saves several fresh camera images together
with the measured GPS/IMU pose and the camera's width, height and FOV.

Output directory: $PROBE_OUT. The runner stops Webots after done.json appears.
"""
from __future__ import annotations

import json
import os
import time
from pathlib import Path

from vehicle import Driver

OUT = Path(os.environ.get("PROBE_OUT", "."))
OUT.mkdir(parents=True, exist_ok=True)
DRIVER = Driver()
TIMESTEP = int(DRIVER.getBasicTimeStep())
CAMERA = DRIVER.getDevice("camera")
GPS = DRIVER.getDevice("gps")
IMU = DRIVER.getDevice("imu")
for device in (CAMERA, GPS, IMU):
    device.enable(TIMESTEP)

DRIVER.setThrottle(0.0)
DRIVER.setBrakeIntensity(1.0)
DRIVER.setSteeringAngle(0.0)

# Let the suspension and the camera pipeline settle; three seconds is far longer than the
# 0.1 s camera period and avoids any first-frame/initialisation artefacts.
while float(DRIVER.getTime()) < 3.0:
    DRIVER.step()

rows = []
for index in range(5):
    # One camera period of fresh frames (10 basic steps of 10 ms).
    for _ in range(10):
        DRIVER.step()
    image = CAMERA.getImage()
    filename = f"frame_{index:02d}.png"
    CAMERA.saveImage(str(OUT / filename), 100)
    gps = GPS.getValues()
    rpy = IMU.getRollPitchYaw()
    rows.append({
        "index": index,
        "image": filename,
        "sim_time_s": float(DRIVER.getTime()),
        "gps_xyz_m": [float(v) for v in gps],
        "imu_rpy_rad": [float(v) for v in rpy],
        "camera_width_px": int(CAMERA.getWidth()),
        "camera_height_px": int(CAMERA.getHeight()),
        "camera_horizontal_fov_rad": float(CAMERA.getFov()),
        "image_bytes": len(image) if image is not None else 0,
    })

with (OUT / "probe_frames.jsonl").open("w", encoding="utf-8") as handle:
    for row in rows:
        handle.write(json.dumps(row) + "\n")
with (OUT / "done.json").open("w", encoding="utf-8") as handle:
    json.dump({"done": True, "frames": len(rows), "wall_time": time.time()}, handle)

# Keep the simulation alive and the vehicle braked until the runner terminates Webots.
while DRIVER.step() != -1:
    DRIVER.setThrottle(0.0)
    DRIVER.setBrakeIntensity(1.0)
    DRIVER.setSteeringAngle(0.0)
