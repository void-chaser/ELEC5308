"""Torch CPU thread cap: CUDA-only, overridable, never silently ignored."""

import pytest
from examples.webots_demo.controllers.group2_demo.group2_demo import (
    DEFAULT_CUDA_INFERENCE_THREADS,
    _configure_inference_threads,
    _inference_thread_count,
)

#: Switches the decision reads. Cleared before every case so the host
#: environment cannot change what a test is asserting.
SWITCHES = ("GROUP2_ACCELERATOR", "GROUP2_LANE_DEVICE", "GROUP2_INFERENCE_THREADS")


class FakeTorch:
    """Minimal torch stand-in: records the thread count it was given."""

    def __init__(self, cuda_available: bool, threads: int = 12) -> None:
        self._cuda_available = cuda_available
        self._threads = threads
        self.set_calls: list[int] = []
        self.cuda = self

    def is_available(self) -> bool:
        return self._cuda_available

    def get_num_threads(self) -> int:
        return self._threads

    def set_num_threads(self, value: int) -> None:
        self.set_calls.append(int(value))
        self._threads = int(value)


def _clear_switches(monkeypatch) -> None:
    for name in SWITCHES:
        monkeypatch.delenv(name, raising=False)


def test_default_caps_cuda_inference_to_one_cpu_thread() -> None:
    assert DEFAULT_CUDA_INFERENCE_THREADS == 1
    assert _inference_thread_count(True, None) == 1
    assert _inference_thread_count(True, '') == 1


def test_explicit_override_is_used() -> None:
    assert _inference_thread_count(True, '4') == 4
    assert _inference_thread_count(True, ' 2 ') == 2


@pytest.mark.parametrize('value', ['0', '-3', 'many', '1.5', 'True'])
def test_illegal_override_is_rejected(value) -> None:
    with pytest.raises(ValueError, match="GROUP2_INFERENCE_THREADS"):
        _inference_thread_count(True, value)


def test_cpu_only_host_keeps_the_default_pool(monkeypatch) -> None:
    """No CUDA: the pool is untouched even when an override is set."""
    _clear_switches(monkeypatch)
    torch = FakeTorch(cuda_available=False)
    monkeypatch.setenv('GROUP2_INFERENCE_THREADS', '4')
    assert _configure_inference_threads(torch) is None
    assert torch.set_calls == []
    assert torch.get_num_threads() == 12


def test_cuda_host_applies_the_default(monkeypatch) -> None:
    _clear_switches(monkeypatch)
    torch = FakeTorch(cuda_available=True)
    monkeypatch.setenv('GROUP2_ACCELERATOR', 'auto')
    assert _configure_inference_threads(torch) == 1
    assert torch.set_calls == [1]


def test_cuda_host_honours_an_override(monkeypatch) -> None:
    _clear_switches(monkeypatch)
    torch = FakeTorch(cuda_available=True)
    monkeypatch.setenv('GROUP2_INFERENCE_THREADS', '3')
    assert _configure_inference_threads(torch) == 3
    assert torch.set_calls == [3]


def test_illegal_override_fails_the_controller_startup(monkeypatch) -> None:
    _clear_switches(monkeypatch)
    torch = FakeTorch(cuda_available=True)
    monkeypatch.setenv('GROUP2_INFERENCE_THREADS', 'lots')
    with pytest.raises(ValueError, match='GROUP2_INFERENCE_THREADS'):
        _configure_inference_threads(torch)
    assert torch.set_calls == []


def test_cuda_host_with_accelerator_cpu_keeps_the_default_pool(monkeypatch) -> None:
    """GROUP2_ACCELERATOR=cpu puts the models on the CPU, so the pool stays.

    A CUDA device being present is not the question: this switch is the
    documented way to run the demo on the CPU, and one thread there measured
    304 ms per lane frame against 93 ms at twelve.
    """
    _clear_switches(monkeypatch)
    torch = FakeTorch(cuda_available=True)
    monkeypatch.setenv('GROUP2_ACCELERATOR', 'cpu')
    assert _configure_inference_threads(torch) is None
    assert torch.set_calls == []
    assert torch.get_num_threads() == 12


def test_cuda_host_with_lane_device_cpu_keeps_the_default_pool(monkeypatch) -> None:
    """GROUP2_LANE_DEVICE=cpu pins the lane model to the CPU under auto."""
    _clear_switches(monkeypatch)
    torch = FakeTorch(cuda_available=True)
    monkeypatch.setenv('GROUP2_ACCELERATOR', 'auto')
    monkeypatch.setenv('GROUP2_LANE_DEVICE', 'cpu')
    assert _configure_inference_threads(torch) is None
    assert torch.set_calls == []
    assert torch.get_num_threads() == 12


def test_override_does_not_apply_when_cuda_is_not_in_use(monkeypatch) -> None:
    """The override tunes the CUDA path only; it cannot re-enable the cap on CPU."""
    _clear_switches(monkeypatch)
    torch = FakeTorch(cuda_available=True)
    monkeypatch.setenv('GROUP2_ACCELERATOR', 'cpu')
    monkeypatch.setenv('GROUP2_INFERENCE_THREADS', '4')
    assert _configure_inference_threads(torch) is None
    assert torch.set_calls == []


def test_accelerator_cuda_without_a_device_still_fails_fast(monkeypatch) -> None:
    """The validated switch keeps its fail-fast behaviour in this code path."""
    _clear_switches(monkeypatch)
    torch = FakeTorch(cuda_available=False)
    monkeypatch.setenv('GROUP2_ACCELERATOR', 'cuda')
    with pytest.raises(RuntimeError, match='torch.cuda is unavailable'):
        _configure_inference_threads(torch)
    assert torch.set_calls == []


def test_unknown_accelerator_is_rejected(monkeypatch) -> None:
    _clear_switches(monkeypatch)
    torch = FakeTorch(cuda_available=True)
    monkeypatch.setenv('GROUP2_ACCELERATOR', 'gpu-please')
    with pytest.raises(ValueError, match='GROUP2_ACCELERATOR'):
        _configure_inference_threads(torch)
    assert torch.set_calls == []
