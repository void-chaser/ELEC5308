"""Insert a copied physical signal head into a *derived* Webots world.

The committed production worlds are manually maintained and their byte hash
chain is pinned by historical runs.  A new physical head must therefore be
generated in a derived world instead of editing those bytes in place.  This
module copies one existing DEF GRID_SIGNAL_<logical> node, keeps the DEF
and the LED names (so the existing city_traffic_lights controller drives the
copy through its canonical-name lookup), and changes only:

* the node name, from traffic_light_<logical> to
  traffic_light_<logical><suffix> (Webots' own copy convention);
* the Solid translation, to the declared position.

The logical signal identity is the DEF/LED base, not the node name.  The
matcher reads the resulting heads list from the extracted layout.
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass

HEAD_HEADER = re.compile(
    r"(?m)^[ \t]*DEF GRID_SIGNAL_(?P<def>[A-Za-z0-9_]+) Solid \{"
)
TRANSLATION = re.compile(
    r"(?m)^(?P<indent>[ \t]*)translation[ \t]+"
    r"(?P<x>[-+0-9.eE]+)[ \t]+(?P<y>[-+0-9.eE]+)[ \t]+"
    r"(?P<z>[-+0-9.eE]+)[ \t]*(?=\r?$)"
)
NODE_NAME = re.compile(
    r'(?m)^(?P<indent>[ \t]*)name[ \t]+"traffic_light_(?P<name>[^"]+)"'
    r'[ \t]*(?=\r?$)'
)
LED_NAME = re.compile(
    r'(?m)^[ \t]*name[ \t]+"(?P<name>TL_[^"]+_(?:red|yellow|green))"'
    r'[ \t]*(?=\r?$)'
)


class HeadOverlayError(ValueError):
    """The requested copy cannot be inserted without guessing."""


@dataclass(frozen=True)
class SecondaryHead:
    """One copied physical head, owned by an existing logical signal."""

    logical_signal: str
    head_suffix: str
    position: tuple[float, float, float]
    facing_rad: float | None = None
    reason: str = ""

    @property
    def head_id(self) -> str:
        return self.logical_signal + self.head_suffix

    @classmethod
    def from_config(cls, logical_signal: str, record: dict) -> SecondaryHead:
        try:
            position = tuple(float(value) for value in record["position"])
            if len(position) != 3:
                raise TypeError
        except (KeyError, TypeError, ValueError) as error:
            raise HeadOverlayError(
                f"{logical_signal}: secondary head position must be three numbers"
            ) from error
        suffix = str(record.get("head_suffix") or "")
        if not suffix:
            raise HeadOverlayError(f"{logical_signal}: secondary head needs a suffix")
        facing = record.get("facing_rad")
        return cls(
            logical_signal=logical_signal,
            head_suffix=suffix,
            position=position,
            facing_rad=None if facing is None else float(facing),
            reason=str(record.get("reason") or ""),
        )


def _block_bounds(text: str, start: int) -> tuple[int, int]:
    """Return (start, end) of the balanced Solid block containing start."""
    opened = text.find("{", start)
    if opened < 0:
        raise HeadOverlayError("signal node has no opening brace")
    depth = 0
    quote = False
    escaped = False
    for index in range(opened, len(text)):
        char = text[index]
        if quote:
            if escaped:
                escaped = False
            elif char == "\\":
                escaped = True
            elif char == '"':
                quote = False
        elif char == '"':
            quote = True
        elif char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return start, index + 1
    raise HeadOverlayError("unbalanced signal node")


def _format(value: float) -> str:
    if not math.isfinite(value):
        raise HeadOverlayError("signal head position must be finite")
    return f"{value:.5f}".rstrip("0").rstrip(".")


def _find_primary(text: str, logical_signal: str):
    matches = [
        match for match in HEAD_HEADER.finditer(text)
        if match.group("def") == logical_signal
    ]
    if not matches:
        raise HeadOverlayError(
            f"world has no GRID_SIGNAL_{logical_signal} node")
    if len(matches) > 1:
        raise HeadOverlayError(
            f"world already contains more than one GRID_SIGNAL_{logical_signal}")
    return matches[0]


def _primary_geometry(block: str, logical_signal: str) -> dict:
    translation = TRANSLATION.search(block)
    if translation is None:
        raise HeadOverlayError(f"{logical_signal}: primary head has no translation")
    name = NODE_NAME.search(block)
    if name is None or name.group("name") != logical_signal:
        raise HeadOverlayError(
            f"{logical_signal}: primary node name is not traffic_light_{logical_signal}")
    leds = {match.group("name") for match in LED_NAME.finditer(block)}
    expected = {f"{logical_signal}_{colour}" for colour in ("red", "yellow", "green")}
    if leds != expected:
        raise HeadOverlayError(
            f"{logical_signal}: LED names {sorted(leds)} != {sorted(expected)}")
    return {
        "translation": translation,
        "position": tuple(float(translation.group(axis)) for axis in ("x", "y", "z")),
    }


def secondary_head_present(text: str, head: SecondaryHead) -> bool:
    """Return whether this exact physical head (name and translation) exists."""
    marker = f'name "traffic_light_{head.head_id}"'
    if marker not in text:
        return False
    blocks = [
        _block_bounds(text, match.start())
        for match in HEAD_HEADER.finditer(text)
        if match.group("def") == head.logical_signal
    ]
    for start, end in blocks:
        block = text[start:end]
        if marker not in block:
            continue
        translation = TRANSLATION.search(block)
        if translation is None:
            continue
        actual = tuple(float(translation.group(axis)) for axis in ("x", "y", "z"))
        if all(abs(a - b) <= 1e-6 for a, b in zip(actual, head.position)):
            return True
        raise HeadOverlayError(
            f"{head.head_id}: position {actual} does not match declared "
            f"{head.position}")
    return False


def insert_secondary_head(text: str, head: SecondaryHead) -> tuple[str, dict]:
    """Return (new text, record) with one copied physical head inserted."""
    if secondary_head_present(text, head):
        return text, _record(text, head, inserted=False)
    primary = _find_primary(text, head.logical_signal)
    start, end = _block_bounds(text, primary.start())
    block = text[start:end]
    geometry = _primary_geometry(block, head.logical_signal)
    if head.facing_rad is not None:
        primary_rotation = re.search(
            r"(?m)^[ \t]*rotation[ \t]+0[ \t]+0[ \t]+1[ \t]+"
            r"(?P<a>[-+0-9.eE]+)[ \t]*(?=\r?$)", block)
        if primary_rotation is None:
            raise HeadOverlayError(
                f"{head.logical_signal}: primary head has no Z rotation")
        if abs(float(primary_rotation.group("a")) - head.facing_rad) > 1e-6:
            raise HeadOverlayError(
                f"{head.logical_signal}: secondary facing {head.facing_rad} "
                "differs from the primary logical signal")

    new_block = block
    translation = geometry["translation"]
    replacement = (
        f"{translation.group('indent')}translation "
        f"{_format(head.position[0])} {_format(head.position[1])} "
        f"{_format(head.position[2])}"
    )
    new_block = (new_block[:translation.start()] + replacement
                 + new_block[translation.end():])
    name = NODE_NAME.search(new_block)
    assert name is not None
    new_block = (
        new_block[:name.start()]
        + f'{name.group("indent")}name "traffic_light_{head.head_id}"'
        + new_block[name.end():]
    )
    if new_block == block:
        raise HeadOverlayError(f"{head.head_id}: copy did not change the node")
    newline = "\r\n" if "\r\n" in text else "\n"
    new_text = text[:end] + newline + new_block + text[end:]
    return new_text, _record(new_text, head, inserted=True)


def _record(text: str, head: SecondaryHead, *, inserted: bool) -> dict:
    return {
        "head_id": head.head_id,
        "logical_signal": head.logical_signal,
        "position": list(head.position),
        "facing_rad": head.facing_rad,
        "reason": head.reason,
        "inserted": inserted,
        "physical_heads_on_signal": sum(
            1 for match in HEAD_HEADER.finditer(text)
            if match.group("def") == head.logical_signal),
    }


def check_world(text: str, heads: list[SecondaryHead]) -> list[str]:
    """Return human-readable problems; empty when every head is present."""
    problems: list[str] = []
    for head in heads:
        try:
            if not secondary_head_present(text, head):
                problems.append(f"{head.head_id}: missing physical head")
        except HeadOverlayError as error:
            problems.append(str(error))
    return problems
