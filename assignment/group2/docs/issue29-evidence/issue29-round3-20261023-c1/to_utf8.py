"""Convert evidence text files that still carry a UTF-16/UTF-8 BOM to UTF-8.

PowerShell's `>` and `*>` redirections write UTF-16; every committed evidence
file must be plain UTF-8. Run from the repository root with an explicit list of
paths, or with --all to scan the round-3 evidence tree.
"""

from __future__ import annotations

import argparse
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
DEFAULT_ROOT = ROOT / "docs" / "issue29-evidence" / "issue29-round3-20261023-c1"


def decode(path: pathlib.Path) -> tuple[str, str] | None:
    raw = path.read_bytes()
    if raw[:2] == b"\xff\xfe":
        return raw.decode("utf-16"), "utf-16-le"
    if raw[:2] == b"\xfe\xff":
        return raw.decode("utf-16"), "utf-16-be"
    if raw[:3] == b"\xef\xbb\xbf":
        return raw.decode("utf-8-sig"), "utf-8-sig"
    return None


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("paths", nargs="*")
    parser.add_argument("--all", action="store_true")
    args = parser.parse_args(argv)

    targets = [pathlib.Path(item) for item in args.paths]
    if args.all:
        targets = [path for path in DEFAULT_ROOT.rglob("*")
                   if path.is_file() and path.suffix in (".log", ".json", ".jsonl",
                                                         ".md", ".txt", ".py", ".csv")]
    converted = []
    for path in targets:
        if not path.is_file():
            continue
        result = decode(path)
        if result is None:
            continue
        text, kind = result
        path.write_text(text, encoding="utf-8", newline="\n")
        converted.append({"path": str(path), "from": kind})
        print("converted", path, kind)
    print(f"{len(converted)} file(s) converted")
    return 0


if __name__ == "__main__":
    sys.exit(main())
