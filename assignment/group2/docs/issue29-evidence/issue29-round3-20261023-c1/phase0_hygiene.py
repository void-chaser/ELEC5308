"""Phase 0 evidence hygiene for issue #29 round 3.

* hashes the two oversized round-2 traces and writes TRACE_POINTER.md;
* converts every UTF-16 (BOM) evidence file tracked by git to UTF-8;
* appends the trace ignore rules to .gitignore.

Run from the repository root with the elec5308 interpreter::

    C:/Users/ziyan/miniconda3/envs/elec5308/python.exe \
        docs/issue29-evidence/issue29-round3-20261023-c1/phase0_hygiene.py
"""

import hashlib
import json
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
TRACES = [
    (
        "docs/issue29-evidence/issue29-round2-20261022-b1/normal-F-left-run/webots/ego_trace.jsonl",
        "docs/issue29-evidence/issue29-round2-20261022-b1/normal-F-left-run/webots/TRACE_POINTER.md",
        "issue29-round2-20261022-b1 / normal_F_left acceptance run",
        "normal-F-left-run.console.log",
    ),
    (
        "docs/issue29-evidence/issue29-round2-20261022-b1/neg-adjacent-lane-actor-F-left/ego_trace.jsonl",
        "docs/issue29-evidence/issue29-round2-20261022-b1/neg-adjacent-lane-actor-F-left/TRACE_POINTER.md",
        "issue29-round2-20261022-b1 / adjacent_lane_actor_F_left negative control",
        "neg-adjacent-lane-actor-F-left.console.log",
    ),
]

GITIGNORE_ENTRIES = [
    "",
    "# Issue #29 evidence: raw Webots recordings stay on the workstation",
    "docs/issue29-evidence/**/ego_trace.jsonl",
    "docs/issue29-evidence/**/publisher_packets.jsonl",
]


def bullet(*lines):
    return "".join(line + "\n" for line in lines)


def digest(path):
    h = hashlib.sha256()
    lines = 0
    size = 0
    with path.open("rb") as fh:
        while True:
            chunk = fh.read(1 << 22)
            if not chunk:
                break
            size += len(chunk)
            h.update(chunk)
            lines += chunk.count(b"\n")
    return h.hexdigest(), lines, size


def tracked_evidence():
    out = subprocess.run(
        ["git", "ls-files", "docs/issue29-evidence"],
        cwd=ROOT, capture_output=True, text=True, check=True,
    )
    return [line for line in out.stdout.splitlines() if line]


def bom_kind(path):
    head = path.read_bytes()[:3]
    if head[:2] == b"\xff\xfe":
        return "utf-16-le"
    if head[:2] == b"\xfe\xff":
        return "utf-16-be"
    if head[:3] == b"\xef\xbb\xbf":
        return "utf-8-sig"
    return None


def main():
    report = {"traces": {}, "converted": [], "gitignore_appended": False}

    for src, pointer, label, console in TRACES:
        path = ROOT / src
        sha, lines, size = digest(path)
        report["traces"][src] = {"sha256": sha, "lines": lines, "size_bytes": size}
        text = bullet(
            "# Trace pointer",
            "",
            "Run: " + label,
            "",
            "The per-cycle ego trace of this run is **not committed**: it is a raw",
            "Webots recording of %.1f MB, far above the repository's 5 MB evidence"
            % (size / 1e6),
            "budget. The exact bytes stay on the workstation that produced the run and",
            "are identified by the hash below; every number quoted in the committed",
            "reports can be recomputed from this file.",
            "",
            "| item | value |",
            "|---|---|",
            "| local path (repo-relative) | " + src + " |",
            "| size | %d bytes (%.2f MB) |" % (size, size / 1e6),
            "| lines | %d |" % lines,
            "| sha256 | " + sha + " |",
            "",
            "Reproduce by re-running the round-2 command recorded in ../commands.log",
            "(same commit d3f60c7, same world sha256); the console log next to it is",
            console + ". One record is written per 10 ms control step.",
            "",
        )
        (ROOT / pointer).write_text(text, encoding="utf-8", newline="\n")
        print("wrote", pointer)

    for rel in tracked_evidence():
        path = ROOT / rel
        kind = bom_kind(path)
        if kind is None:
            continue
        raw = path.read_bytes()
        text = raw.decode("utf-16" if kind.startswith("utf-16") else "utf-8-sig")
        path.write_text(text, encoding="utf-8", newline="\n")
        report["converted"].append({"path": rel, "from": kind})
        print("converted", rel, kind)

    gi = ROOT / ".gitignore"
    text = gi.read_text(encoding="utf-8")
    if "docs/issue29-evidence/**/ego_trace.jsonl" not in text:
        if not text.endswith("\n"):
            text += "\n"
        text += "\n".join(GITIGNORE_ENTRIES) + "\n"
        gi.write_text(text, encoding="utf-8", newline="\n")
        report["gitignore_appended"] = True
        print("appended .gitignore rules")

    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
