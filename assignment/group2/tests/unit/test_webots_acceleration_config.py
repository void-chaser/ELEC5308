"""GPU choice requires an actual CUDA runtime; CPU fallback is explicit."""

import pytest
from examples.webots_demo.controllers.group2_demo.group2_demo import (
    _acceleration_configuration,
)


@pytest.mark.parametrize("available,setting,device,gpu", [
    (True, "auto", "0", True),
    (False, "auto", "cpu", False),
    (True, "cpu", "cpu", False),
    (False, "cpu", "cpu", False),
    (True, "cuda", "0", True),
])
def test_accelerator_device_selection(monkeypatch, available, setting, device, gpu):
    monkeypatch.setenv("GROUP2_ACCELERATOR", setting)
    assert _acceleration_configuration(available) == (device, gpu)


def test_cuda_request_without_cuda_is_explicit_error(monkeypatch):
    monkeypatch.setenv("GROUP2_ACCELERATOR", "cuda")
    with pytest.raises(RuntimeError, match="unavailable"):
        _acceleration_configuration(False)


def test_unknown_acceleration_mode_is_rejected(monkeypatch):
    monkeypatch.setenv("GROUP2_ACCELERATOR", "accelerate-more")
    with pytest.raises(ValueError, match="GROUP2_ACCELERATOR"):
        _acceleration_configuration(True)
