"""Tests for the Webots demo visualisation helpers."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from examples.webots_demo.controllers.group2_demo import group2_demo

from group2_autonomy.perception.lane import LaneDetector


def _camera_info() -> dict[str, float | int]:
    return {
        "width": 640,
        "height": 480,
        "horizontal_fov_rad": np.pi / 2.0,
        "vertical_fov_rad": np.pi / 2.0,
        "camera_height_m": 1.5,
        "camera_pitch_rad": np.deg2rad(15.0),
    }


def test_display_unavailable_on_headless_linux(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Linux without X11 or Wayland should disable the preview."""

    monkeypatch.setattr(group2_demo.sys, "platform", "linux")
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)

    assert group2_demo._display_available() is False


def test_display_available_on_linux_with_x11(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """An X11 display should enable the preview."""

    monkeypatch.setattr(group2_demo.sys, "platform", "linux")
    monkeypatch.setenv("DISPLAY", ":0")
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)

    assert group2_demo._display_available() is True


def test_display_available_on_windows(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Windows should attempt to create the OpenCV preview."""

    monkeypatch.setattr(group2_demo.sys, "platform", "win32")
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)

    assert group2_demo._display_available() is True


def test_camera_view_preserves_source_aspect_ratio() -> None:
    """Show a full 560x315 camera image beneath a separate, opaque HUD."""

    # A deliberately colourful *topmost* pixel row catches accidental HUD
    # drawings over the camera, including tall traffic lights near the horizon.
    source = np.zeros((360, 640, 3), dtype=np.uint8)
    source[:40, :, :] = (230, 80, 25)  # RGB
    frame = SimpleNamespace(
        image=source,
        camera_info=_camera_info(),
    )
    path = SimpleNamespace(
        waypoints=(),
        target_speed_mps=0.0,
    )

    rendered = group2_demo.draw_camera_view(
        frame,
        None,
        path,
        (),
        lane_confidence=0.0,
        speed_mps=0.0,
    )

    hud_height = (
        group2_demo.CAMERA_HEADER_HEIGHT + group2_demo.CAMERA_LEGEND_HEIGHT
    )
    assert rendered.shape[:2] == (315 + hud_height, 560)
    camera_expected = group2_demo.cv2.resize(
        group2_demo.cv2.cvtColor(source, group2_demo.cv2.COLOR_RGB2BGR),
        (560, 315),
        interpolation=group2_demo.cv2.INTER_AREA,
    )
    np.testing.assert_array_equal(rendered[hud_height:, :, :], camera_expected)


def test_positive_lateral_projects_to_image_left() -> None:
    """The shared vehicle frame uses positive lateral toward the left."""

    camera_info = _camera_info()

    left_pixel = group2_demo.project_ground_point_to_pixel(
        (10.0, 1.0),
        camera_info,
    )
    right_pixel = group2_demo.project_ground_point_to_pixel(
        (10.0, -1.0),
        camera_info,
    )

    assert left_pixel is not None
    assert right_pixel is not None
    assert left_pixel[0] < camera_info["width"] / 2.0
    assert right_pixel[0] > camera_info["width"] / 2.0


def test_ground_projection_round_trip() -> None:
    """Ground-to-pixel projection should invert lane pixel projection."""

    camera_info = _camera_info()
    original = (10.0, 1.0)

    pixel = group2_demo.project_ground_point_to_pixel(
        original,
        camera_info,
    )

    assert pixel is not None

    restored = LaneDetector._pixel_to_local_ground(
        (float(pixel[0]), float(pixel[1])),
        image_width=int(camera_info["width"]),
        image_height=int(camera_info["height"]),
        horizontal_fov_rad=float(camera_info["horizontal_fov_rad"]),
        vertical_fov_rad=float(camera_info["vertical_fov_rad"]),
        camera_height_m=float(camera_info["camera_height_m"]),
        camera_pitch_rad=float(camera_info["camera_pitch_rad"]),
    )

    assert restored is not None
    assert restored[0] == pytest.approx(original[0], abs=0.5)
    assert restored[1] == pytest.approx(original[1], abs=0.1)


def test_lane_backend_defaults_to_multitask_corridor(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Webots should use the ego-corridor lane backend by default."""

    for variable in (
        "GROUP2_LANE_BACKEND",
        "GROUP2_LANE_CHECKPOINT",
        "GROUP2_LANE_DEVICE",
        "GROUP2_LANE_FALLBACK_WIDTH_M",
    ):
        monkeypatch.delenv(variable, raising=False)

    calls: dict[str, object] = {}
    expected = object()

    def fake_create_lane_detector(**kwargs: object) -> object:
        calls.update(kwargs)
        return expected

    monkeypatch.setattr(
        group2_demo,
        "create_lane_detector",
        fake_create_lane_detector,
    )

    detector = group2_demo._create_configured_lane_detector()

    assert detector is expected
    assert calls == {
        "backend": "multitask_corridor",
        "checkpoint_path": group2_demo.DEFAULT_MULTITASK_CHECKPOINT_PATH,
        "device": None,
        "fallback_lane_width_m": 3.5,
        "use_cuda_amp": False,
    }


def test_classical_lane_backend_remains_explicitly_selectable(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The classical backend should remain available for comparison."""

    monkeypatch.setenv("GROUP2_LANE_BACKEND", "classical")

    calls: dict[str, object] = {}
    expected = object()

    def fake_create_lane_detector(**kwargs: object) -> object:
        calls.update(kwargs)
        return expected

    monkeypatch.setattr(
        group2_demo,
        "create_lane_detector",
        fake_create_lane_detector,
    )

    detector = group2_demo._create_configured_lane_detector()

    assert detector is expected
    assert calls == {
        "backend": "classical",
    }


def test_deep_lane_backend_forwards_environment_configuration(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Webots should forward deep backend configuration."""

    monkeypatch.setenv("GROUP2_LANE_BACKEND", "deep_learning")
    monkeypatch.setenv(
        "GROUP2_LANE_CHECKPOINT",
        "checkpoints/custom_lane.pt",
    )
    monkeypatch.setenv("GROUP2_LANE_DEVICE", "cuda")
    monkeypatch.setenv("GROUP2_LANE_FALLBACK_WIDTH_M", "4.1")

    calls: dict[str, object] = {}
    expected = object()

    def fake_create_lane_detector(**kwargs: object) -> object:
        calls.update(kwargs)
        return expected

    monkeypatch.setattr(
        group2_demo,
        "create_lane_detector",
        fake_create_lane_detector,
    )

    detector = group2_demo._create_configured_lane_detector()

    assert detector is expected
    assert calls == {
        "backend": "deep_learning",
        "checkpoint_path": Path("checkpoints/custom_lane.pt"),
        "device": "cuda",
        "fallback_lane_width_m": 4.1,
        "use_cuda_amp": False,
    }


def test_deep_lane_backend_rejects_invalid_fallback_width(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Malformed fallback width configuration should fail clearly."""

    monkeypatch.setenv("GROUP2_LANE_BACKEND", "deep_learning")
    monkeypatch.setenv(
        "GROUP2_LANE_FALLBACK_WIDTH_M",
        "not-a-number",
    )

    with pytest.raises(
        ValueError,
        match="GROUP2_LANE_FALLBACK_WIDTH_M must be a number",
    ):
        group2_demo._create_configured_lane_detector()


def test_lane_backend_diagnostics_report_resolved_deep_model(
    capsys: pytest.CaptureFixture[str],
) -> None:
    """Startup diagnostics should expose the actual deep runtime objects."""

    checkpoint_path = Path("checkpoints/lane_segmentation/best_model.pt")
    model = SimpleNamespace(
        device="cuda",
        checkpoint_path=checkpoint_path,
    )
    detector = SimpleNamespace(model=model)

    group2_demo._print_lane_detector_configuration(
        backend="deep_learning",
        detector=detector,
    )

    output = capsys.readouterr().out

    assert "Lane backend: deep_learning" in output
    assert "Lane detector: SimpleNamespace" in output
    assert "Model: SimpleNamespace" in output
    assert "Device: cuda" in output
    assert f"Checkpoint: {checkpoint_path}" in output


def test_path_length_distinguishes_nav_preview_and_control_path():
    """Horizon length is a measured polyline, not a fixed 80 m claim."""
    nav = ((0.0, 0.0), (30.0, 0.0), (60.0, 0.0), (80.0, 0.0))
    control = ((0.0, 0.0), (10.0, 0.0), (20.0, 0.0))
    assert group2_demo._path_length_m(nav) == pytest.approx(80.0)
    assert group2_demo._path_length_m(control) == pytest.approx(20.0)
    assert group2_demo._path_length_m(()) == 0.0


def test_navigation_hud_keeps_camera_display_dimensions():
    frame = SimpleNamespace(
        image=np.zeros((360, 640, 3), dtype=np.uint8),
        camera_info=_camera_info(),
    )
    path = SimpleNamespace(waypoints=((0.0, 0.0), (15.0, 0.0)),
                           target_speed_mps=3.0)
    nav = SimpleNamespace(
        local_path_m=((0.0, 0.0), (40.0, 0.0), (80.0, 0.0)),
    )
    rendered = group2_demo.draw_camera_view(
        frame, None, path, (), lane_confidence=0.0, speed_mps=0.0,
        navigation_instruction=nav,
    )
    hud_height = (
        group2_demo.CAMERA_NAV_HEADER_HEIGHT
        + group2_demo.CAMERA_LEGEND_HEIGHT
    )
    assert rendered.shape[:2] == (315 + hud_height, 560)
    # The top camera row remains completely visible below the NAV and legend.
    assert rendered[hud_height:, :, :].shape[:2] == (315, 560)



def test_overlay_refresh_waits_for_new_camera_frame_and_period():
    from examples.webots_demo.controllers.group2_demo.group2_demo import (
        _should_refresh_overlay as due,
    )
    assert due(sim_time_s=0.0, frame_id=0, last_time_s=float("-inf"),
               last_frame_id=None, period_s=0.1)
    assert not due(sim_time_s=0.01, frame_id=0, last_time_s=0.0,
                   last_frame_id=0, period_s=0.1)
    assert not due(sim_time_s=0.05, frame_id=1, last_time_s=0.0,
                   last_frame_id=0, period_s=0.1)
    assert due(sim_time_s=0.1, frame_id=2, last_time_s=0.0,
               last_frame_id=0, period_s=0.1)
    assert due(sim_time_s=0.0, frame_id=0, last_time_s=8.0,
               last_frame_id=200, period_s=0.1)


def test_display_period_configuration(monkeypatch):
    monkeypatch.setenv("GROUP2_DISPLAY_PERIOD_MS", "100")
    assert group2_demo._configured_display_period_ms() == 100
    monkeypatch.setenv("GROUP2_DISPLAY_PERIOD_MS", "50")
    assert group2_demo._configured_display_period_ms() == 50
    for value in ("0", "-5", "abc"):
        monkeypatch.setenv("GROUP2_DISPLAY_PERIOD_MS", value)
        with pytest.raises(ValueError):
            group2_demo._configured_display_period_ms()



def test_left_turn_tight_preview_only_for_near_typed_route():
    from types import SimpleNamespace

    from examples.webots_demo.controllers.group2_demo.group2_demo import (
        _is_near_navigation_left_turn as matches,
    )
    def instruction(distance, kind="left", status="NAVIGATING"):
        return SimpleNamespace(
            status=status,
            local_edges=(SimpleNamespace(edge_type=kind, distance_to_m=distance),),
            next_maneuver=kind,
            distance_to_maneuver_m=distance,
        )
    assert matches(instruction(10.0))
    assert matches(instruction(22.0))
    assert not matches(instruction(25.0))
    assert not matches(instruction(10.0, kind="right"))
    assert not matches(instruction(10.0, status="OFF_ROUTE"))
