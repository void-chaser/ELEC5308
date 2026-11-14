"""Download and verify pretrained traffic-sign model weights."""

from __future__ import annotations

import hashlib
import shutil
from pathlib import Path
from urllib.request import Request, urlopen

DEFAULT_TRAFFIC_SIGN_WEIGHTS_PATH = Path(
    "data/gtsrb/traffic_sign_cnn.pt"
)

DEFAULT_TRAFFIC_SIGN_WEIGHTS_URL = (
    "https://github.com/Tianyu-Lin1/"
    "elec5308-traffic-sign-model/releases/download/"
    "traffic-sign-model-v1/traffic_sign_cnn.pt"
)

DEFAULT_TRAFFIC_SIGN_WEIGHTS_SHA256 = (
    "438a77cdca42a4edd5388d1803909fda"
    "2580b1cf87586bfb38ba336a523810f1"
)

_CHUNK_SIZE_BYTES = 1024 * 1024


def _sha256(path: Path) -> str:
    """Return the SHA256 digest of a file."""
    digest = hashlib.sha256()

    with path.open("rb") as file:
        while chunk := file.read(_CHUNK_SIZE_BYTES):
            digest.update(chunk)

    return digest.hexdigest()


def ensure_traffic_sign_weights(
    *,
    path: Path = DEFAULT_TRAFFIC_SIGN_WEIGHTS_PATH,
    url: str = DEFAULT_TRAFFIC_SIGN_WEIGHTS_URL,
    expected_sha256: str = DEFAULT_TRAFFIC_SIGN_WEIGHTS_SHA256,
) -> Path:
    """Return verified weights, downloading them when missing."""
    weights_path = Path(path)
    expected_hash = expected_sha256.lower()

    if weights_path.is_file():
        actual_hash = _sha256(weights_path)

        if actual_hash != expected_hash:
            raise RuntimeError(
                "Existing traffic-sign weights failed SHA256 verification. "
                f"Expected {expected_hash}, got {actual_hash}. "
                "Delete the file to allow a clean download."
            )

        return weights_path

    weights_path.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    temporary_path = weights_path.with_suffix(
        weights_path.suffix + ".part"
    )

    temporary_path.unlink(missing_ok=True)

    request = Request(
        url,
        headers={
            "User-Agent": "group2-autonomy-traffic-sign-model",
        },
    )

    try:
        with (
            urlopen(request, timeout=60) as response,
            temporary_path.open("wb") as destination,
        ):
            shutil.copyfileobj(
                response,
                destination,
                length=_CHUNK_SIZE_BYTES,
            )

        actual_hash = _sha256(temporary_path)

        if actual_hash != expected_hash:
            raise RuntimeError(
                "Downloaded traffic-sign weights failed SHA256 "
                "verification. "
                f"Expected {expected_hash}, got {actual_hash}."
            )

        temporary_path.replace(weights_path)

    except Exception:
        temporary_path.unlink(missing_ok=True)
        raise

    return weights_path