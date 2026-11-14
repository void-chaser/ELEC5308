"""Integration tests for the lane visualisation script."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest
from scripts import visualise_lane_segmentation


def test_lane_visualisation_runs_headless(tmp_path: Path) -> None:
    """The --no-show option should save a PNG without a display."""
    project_root = Path(__file__).resolve().parents[2]
    script_path = project_root / "scripts" / "visualise_lane_segmentation.py"

    completed = subprocess.run(
        [sys.executable, str(script_path), "--no-show"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )

    assert completed.returncode == 0, f"stdout:\n{completed.stdout}\nstderr:\n{completed.stderr}"
    assert "Saved visualisation to" in completed.stdout
    assert "Interactive preview disabled" in completed.stdout

    output_path = tmp_path / "lane_segmentation_result.png"

    assert output_path.is_file()
    assert output_path.stat().st_size > 0


def test_lane_visualisation_produces_non_empty_lane_geometry() -> None:
    """The visualisation example should produce usable lane geometry."""

    image = visualise_lane_segmentation.create_test_image()

    frame = visualise_lane_segmentation.ImageFrame(
        image=image,
        timestamp=0.0,
        frame_id=0,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": 3.141592653589793 / 2.0,
            "vertical_fov_rad": 3.141592653589793 / 2.0,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )

    pipeline = visualise_lane_segmentation.BaselinePerceptionPipeline()
    result = pipeline.process(frame)

    assert result.lane_result.left_boundary
    assert result.lane_result.right_boundary
    assert result.lane_result.centreline
    assert result.lane_result.confidence > 0.0


def test_lane_visualisation_draws_lane_overlays_in_image_region() -> None:
    """Projected lane overlays should be drawn inside the image."""

    image = visualise_lane_segmentation.create_test_image()

    frame = visualise_lane_segmentation.ImageFrame(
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

    pipeline = visualise_lane_segmentation.BaselinePerceptionPipeline()
    result = pipeline.process(frame)

    visualised = visualise_lane_segmentation.draw_results(
        image,
        result,
        frame.camera_info,
    )

    height, width = visualised.shape[:2]

    red_pixels = np.argwhere(
        (visualised[:, :, 0] == 255)
        & (visualised[:, :, 1] == 0)
        & (visualised[:, :, 2] == 0)
    )

    blue_pixels = np.argwhere(
        (visualised[:, :, 0] == 0)
        & (visualised[:, :, 1] == 0)
        & (visualised[:, :, 2] == 255)
    )

    cyan_pixels = np.argwhere(
        (visualised[:, :, 0] == 0)
        & (visualised[:, :, 1] == 255)
        & (visualised[:, :, 2] == 255)
    )

    assert len(red_pixels) > 0
    assert len(blue_pixels) > 0
    assert len(cyan_pixels) > 0

    for pixels in (red_pixels, blue_pixels, cyan_pixels):
        assert np.all(pixels[:, 0] >= 0)
        assert np.all(pixels[:, 0] < height)
        assert np.all(pixels[:, 1] >= 0)
        assert np.all(pixels[:, 1] < width)


@pytest.mark.parametrize("display_available", [False, True])
def test_preview_mode_defaults_to_display_detection(
    monkeypatch: pytest.MonkeyPatch,
    display_available: bool,
) -> None:
    """Default preview mode should use automatic display detection."""

    detector = Mock(return_value=display_available)
    monkeypatch.setattr(
        visualise_lane_segmentation,
        "_display_available",
        detector,
    )

    assert (
        visualise_lane_segmentation._should_show_preview(None)
        is display_available
    )
    detector.assert_called_once_with()


def test_lane_visualisation_uses_gui_when_requested(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The --show option should request an interactive preview."""
    monkeypatch.chdir(tmp_path)

    display_available = Mock(return_value=False)
    monkeypatch.setattr(
        visualise_lane_segmentation,
        "_display_available",
        display_available,
    )

    named_window = Mock()
    resize_window = Mock()
    show_image = Mock()
    wait_for_key = Mock()
    destroy_windows = Mock()

    monkeypatch.setattr(
        visualise_lane_segmentation.cv2,
        "namedWindow",
        named_window,
    )
    monkeypatch.setattr(
        visualise_lane_segmentation.cv2,
        "resizeWindow",
        resize_window,
    )
    monkeypatch.setattr(
        visualise_lane_segmentation.cv2,
        "imshow",
        show_image,
    )
    monkeypatch.setattr(
        visualise_lane_segmentation.cv2,
        "waitKey",
        wait_for_key,
    )
    monkeypatch.setattr(
        visualise_lane_segmentation.cv2,
        "destroyAllWindows",
        destroy_windows,
    )

    visualise_lane_segmentation.main(["--show"])

    named_window.assert_called_once()
    resize_window.assert_called_once()
    show_image.assert_called_once()
    wait_for_key.assert_called_once_with(0)
    destroy_windows.assert_called_once()
    display_available.assert_not_called()
