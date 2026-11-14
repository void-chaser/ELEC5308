"""Tests for traffic-sign model weight management."""

from __future__ import annotations

import hashlib
import io

import pytest

from group2_autonomy.perception import traffic_sign_weights


def test_reuses_valid_existing_weights(
    tmp_path,
    monkeypatch,
) -> None:
    payload = b"valid traffic sign weights"
    weights_path = tmp_path / "traffic_sign_cnn.pt"
    weights_path.write_bytes(payload)

    expected_sha256 = hashlib.sha256(payload).hexdigest()

    def fail_urlopen(*_args, **_kwargs):
        raise AssertionError("download should not be attempted")

    monkeypatch.setattr(
        traffic_sign_weights,
        "urlopen",
        fail_urlopen,
    )

    result = traffic_sign_weights.ensure_traffic_sign_weights(
        path=weights_path,
        url="https://example.invalid/model.pt",
        expected_sha256=expected_sha256,
    )

    assert result == weights_path
    assert weights_path.read_bytes() == payload


def test_rejects_corrupted_existing_weights(tmp_path) -> None:
    weights_path = tmp_path / "traffic_sign_cnn.pt"
    weights_path.write_bytes(b"corrupted weights")

    expected_sha256 = hashlib.sha256(
        b"expected weights"
    ).hexdigest()

    with pytest.raises(
        RuntimeError,
        match="Existing traffic-sign weights failed SHA256",
    ):
        traffic_sign_weights.ensure_traffic_sign_weights(
            path=weights_path,
            url="https://example.invalid/model.pt",
            expected_sha256=expected_sha256,
        )


def test_downloads_missing_weights(
    tmp_path,
    monkeypatch,
) -> None:
    payload = b"downloaded traffic sign weights"
    weights_path = tmp_path / "traffic_sign_cnn.pt"
    expected_sha256 = hashlib.sha256(payload).hexdigest()

    def fake_urlopen(_request, *, timeout):
        assert timeout == 60
        return io.BytesIO(payload)

    monkeypatch.setattr(
        traffic_sign_weights,
        "urlopen",
        fake_urlopen,
    )

    result = traffic_sign_weights.ensure_traffic_sign_weights(
        path=weights_path,
        url="https://example.invalid/model.pt",
        expected_sha256=expected_sha256,
    )

    assert result == weights_path
    assert weights_path.read_bytes() == payload
    assert not weights_path.with_suffix(".pt.part").exists()


def test_bad_download_is_removed(
    tmp_path,
    monkeypatch,
) -> None:
    weights_path = tmp_path / "traffic_sign_cnn.pt"

    expected_sha256 = hashlib.sha256(
        b"expected weights"
    ).hexdigest()

    def fake_urlopen(_request, *, timeout):
        assert timeout == 60
        return io.BytesIO(b"wrong downloaded data")

    monkeypatch.setattr(
        traffic_sign_weights,
        "urlopen",
        fake_urlopen,
    )

    with pytest.raises(
        RuntimeError,
        match="Downloaded traffic-sign weights failed SHA256",
    ):
        traffic_sign_weights.ensure_traffic_sign_weights(
            path=weights_path,
            url="https://example.invalid/model.pt",
            expected_sha256=expected_sha256,
        )

    assert not weights_path.exists()
    assert not weights_path.with_suffix(".pt.part").exists()