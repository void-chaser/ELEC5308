"""Visualise the baseline lane and drivable-area perception outputs."""

from __future__ import annotations

import argparse
import os
import sys
from collections.abc import Sequence

import cv2
import numpy as np

from group2_autonomy.core.types import ImageFrame
from group2_autonomy.perception import BaselinePerceptionPipeline


def create_test_image() -> np.ndarray:
    """Create a simple synthetic road image for visualisation."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    # Draw a simple gray road region.
    image[280:480, 100:540] = (120, 120, 120)

    # Draw left lane boundary.
    cv2.line(
        image,
        (180, 479),
        (280, 288),
        (255, 255, 255),
        8,
    )

    # Draw right lane boundary.
    cv2.line(
        image,
        (460, 479),
        (360, 288),
        (255, 255, 255),
        8,
    )

    return image


def local_ground_to_pixel(
    point: tuple[float, float],
    image_width: int,
    image_height: int,
    camera_info: dict[str, object],
) -> tuple[int, int] | None:
    """Project a local ground point back into image pixel coordinates."""

    forward_m, lateral_m = point

    horizontal_fov_rad = float(camera_info["horizontal_fov_rad"])
    vertical_fov_rad = float(camera_info["vertical_fov_rad"])
    camera_height_m = float(camera_info["camera_height_m"])
    camera_pitch_rad = float(camera_info["camera_pitch_rad"])

    focal_x_px = image_width / (
        2.0 * np.tan(horizontal_fov_rad / 2.0)
    )
    focal_y_px = image_height / (
        2.0 * np.tan(vertical_fov_rad / 2.0)
    )

    principal_x_px = image_width / 2.0
    principal_y_px = image_height / 2.0

    cos_pitch = np.cos(camera_pitch_rad)
    sin_pitch = np.sin(camera_pitch_rad)

    camera_forward = (
        cos_pitch * forward_m
        + sin_pitch * camera_height_m
    )

    camera_up = (
        sin_pitch * forward_m
        - cos_pitch * camera_height_m
    )

    if camera_forward <= 0.0:
        return None

    pixel_x = principal_x_px - focal_x_px * (
        lateral_m / camera_forward
    )

    pixel_y = principal_y_px - focal_y_px * (
        camera_up / camera_forward
    )

    return round(pixel_x), round(pixel_y)


def draw_results(
    image: np.ndarray,
    result,
    camera_info: dict[str, object],
) -> np.ndarray:
    """Overlay lane boundaries, centreline, and drivable-area mask."""

    output = image.copy()
    height, width = image.shape[:2]

    segmentation = result.segmentation_result

    if segmentation is not None:
        drivable_mask = segmentation.mask == 1

        overlay = output.copy()
        overlay[drivable_mask] = (0, 180, 0)

        output = cv2.addWeighted(
            output,
            0.7,
            overlay,
            0.3,
            0.0,
        )

    lane = result.lane_result

    if lane is not None:
        if len(lane.left_boundary) >= 2:
            point1 = local_ground_to_pixel(
                lane.left_boundary[0],
                width,
                height,
                camera_info,
            )
            point2 = local_ground_to_pixel(
                lane.left_boundary[1],
                width,
                height,
                camera_info,
            )

            if point1 is not None and point2 is not None:
                cv2.line(
                    output,
                    point1,
                    point2,
                    (255, 0, 0),
                    4,
                )

        if len(lane.right_boundary) >= 2:
            point1 = local_ground_to_pixel(
                lane.right_boundary[0],
                width,
                height,
                camera_info,
            )
            point2 = local_ground_to_pixel(
                lane.right_boundary[1],
                width,
                height,
                camera_info,
            )

            if point1 is not None and point2 is not None:
                cv2.line(
                    output,
                    point1,
                    point2,
                    (0, 0, 255),
                    4,
                )

        if len(lane.centreline) >= 2:
            point1 = local_ground_to_pixel(
                lane.centreline[0],
                width,
                height,
                camera_info,
            )
            point2 = local_ground_to_pixel(
                lane.centreline[1],
                width,
                height,
                camera_info,
            )

            if point1 is not None and point2 is not None:
                cv2.line(
                    output,
                    point1,
                    point2,
                    (0, 255, 255),
                    4,
                )

    return output


def _display_available() -> bool:
    """Return whether an interactive display is available."""

    if sys.platform.startswith("linux"):
        return bool(
            os.environ.get("DISPLAY")
            or os.environ.get("WAYLAND_DISPLAY")
        )

    return True


def _parse_args(
    argv: Sequence[str] | None = None,
) -> argparse.Namespace:
    """Parse command-line arguments."""

    parser = argparse.ArgumentParser(
        description="Visualise the baseline lane perception outputs.",
    )

    preview_group = parser.add_mutually_exclusive_group()
    preview_group.add_argument(
        "--show",
        dest="show",
        action="store_true",
        help="Request an interactive OpenCV preview.",
    )
    preview_group.add_argument(
        "--no-show",
        dest="show",
        action="store_false",
        help="Disable the interactive preview and only save the PNG.",
    )

    parser.set_defaults(show=None)
    return parser.parse_args(argv)


def _should_show_preview(show: bool | None) -> bool:
    """Resolve explicit preview controls or use automatic detection."""

    if show is not None:
        return show

    return _display_available()


def main(
    argv: Sequence[str] | None = None,
) -> None:
    """Run the perception pipeline and visualise the outputs."""

    args = _parse_args(argv)

    image = create_test_image()

    frame = ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=0,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2.0,
            "vertical_fov_rad": np.pi / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    pipeline = BaselinePerceptionPipeline()
    result = pipeline.process(frame)

    print("Lane confidence:", result.lane_result.confidence)
    print(
        "Segmentation classes:",
        result.segmentation_result.class_mapping,
    )

    visualised = draw_results(
        image,
        result,
        frame.camera_info,
    )

    visualised_bgr = cv2.cvtColor(visualised, cv2.COLOR_RGB2BGR)
    output_path = "lane_segmentation_result.png"

    if not cv2.imwrite(output_path, visualised_bgr):
        raise RuntimeError(f"Failed to write {output_path}.")

    print(f"Saved visualisation to {output_path}")

    if not _should_show_preview(args.show):
        if args.show is False:
            print("Interactive preview disabled; skipping.")
        else:
            print("No display detected; skipping interactive preview.")
        return

    cv2.namedWindow(
        "Lane and Drivable Area Baseline",
        cv2.WINDOW_NORMAL,
    )
    cv2.resizeWindow("Lane and Drivable Area Baseline", 960, 720)
    cv2.imshow("Lane and Drivable Area Baseline", visualised_bgr)
    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
