"""Tests for the top-level package."""


def test_package_import() -> None:
    """The package should be importable with the expected version."""
    import group2_autonomy

    assert group2_autonomy.__version__ == "0.1.0"
