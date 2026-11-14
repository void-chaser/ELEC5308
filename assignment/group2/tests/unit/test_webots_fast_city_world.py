"""Opt-in fast Webots world must preserve the entire reviewed demo scene."""

from pathlib import Path

import pytest
from examples.webots_demo.tools.make_fast_city_world import (
    FAST_BASIC_STEP_MS,
    SENSOR_SAMPLE_MS,
    make_fast_city_world,
)


def test_fast_world_changes_only_the_physics_step(tmp_path: Path):
    source = tmp_path / "group2_city_demo.wbt"
    output = tmp_path / "group2_city_fast_25ms.wbt"
    original = (
        b"#VRML_SIM R2025a utf8\r\n"
        b"WorldInfo {\r\n"
        b"  basicTimeStep 10\r\n"
        b"}\r\n"
        b"Robot { controller \"group2_demo\" }\r\n"
    )
    source.write_bytes(original)

    assert make_fast_city_world(source, output) == output
    assert output.read_bytes() == original.replace(
        b"basicTimeStep 10", b"basicTimeStep 25"
    )
    assert source.read_bytes() == original
    assert SENSOR_SAMPLE_MS % FAST_BASIC_STEP_MS == 0


@pytest.mark.parametrize("newline", [b"\n", b"\r\n"])
@pytest.mark.parametrize("comment", [b"", b"  # keep this comment"])
def test_fast_world_preserves_newline_and_optional_comment(
    tmp_path: Path, newline: bytes, comment: bytes,
):
    source = tmp_path / "city.wbt"
    output = tmp_path / "fast.wbt"
    original = newline.join((
        b"#VRML_SIM R2025a utf8",
        b"WorldInfo {",
        b"  basicTimeStep 10" + comment,
        b"}",
        b"",
    ))
    source.write_bytes(original)
    make_fast_city_world(source, output)
    assert output.read_bytes() == original.replace(
        b"basicTimeStep 10", b"basicTimeStep 25", 1
    )
    assert source.read_bytes() == original


def test_fast_world_does_not_replace_user_existing_output(tmp_path: Path):
    source = tmp_path / "original.wbt"
    output = tmp_path / "fast.wbt"
    source.write_bytes(b"WorldInfo {\n basicTimeStep 10\n}\n")
    output.write_bytes(b"user edits")
    with pytest.raises(FileExistsError):
        make_fast_city_world(source, output)
    assert output.read_bytes() == b"user edits"
    make_fast_city_world(source, output, overwrite=True)
    assert b"basicTimeStep 25" in output.read_bytes()


def test_fast_world_rejects_nonstandard_source_or_same_path(tmp_path: Path):
    source = tmp_path / "original.wbt"
    source.write_bytes(b"WorldInfo {\n basicTimeStep 25\n}\n")
    with pytest.raises(ValueError, match="expected exactly one"):
        make_fast_city_world(source, tmp_path / "fast.wbt")
    with pytest.raises(ValueError, match="must not overwrite"):
        make_fast_city_world(source, source)
