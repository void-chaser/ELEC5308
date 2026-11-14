"""Export text conversation events from DSH session archives to AI Journal JSON.

The source JSONL is treated as data. No text block is cleaned, translated, or
re-encoded beyond JSON's normal UTF-8 serialization.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import uuid
import zipfile
from collections import Counter


def iso_from_ms(value: int) -> str:
    return datetime.fromtimestamp(value / 1000, timezone.utc).isoformat().replace("+00:00", "Z")


def export(archives: list[Path], output: Path, manifest_path: Path) -> None:
    interactions = []
    provenance = []
    archive_records = []
    total_user_blocks = total_assistant_blocks = 0
    excluded_sources: Counter[str] = Counter()
    excluded_maintenance_sessions = []

    for archive in archives:
        archive_records.append(
            {"name": archive.name, "sha256": hashlib.sha256(archive.read_bytes()).hexdigest()}
        )
        with zipfile.ZipFile(archive) as bundle:
            for member in sorted(n for n in bundle.namelist() if n.endswith("session.v4.jsonl")):
                session_interactions = []
                session_provenance = []
                with bundle.open(member) as source:
                    events = [json.loads(raw) for raw in source]
                first = events[0]
                session_id = first["id"]
                if any(
                    event.get("type") == "user/message"
                    and any(
                        block.get("type") == "text"
                        and block.get("text", "").startswith("[dsh-mnemon:delegated review]")
                        for block in event["data"].get("content", [])
                    )
                    for event in events
                ):
                    excluded_maintenance_sessions.append({"archive": archive.name, "member": member})
                    continue
                for event in events[1:]:
                    kind = event.get("type")
                    if kind not in ("user/message", "assistant/message"):
                        continue
                    message = event["data"].get("message", event["data"])
                    blocks = [b["text"] for b in message.get("content", []) if b.get("type") == "text"]
                    other_blocks = [b.get("type") for b in message.get("content", []) if b.get("type") not in ("text", "reasoning", "tool-call")]
                    if kind == "user/message":
                        source_kind = message.get("source", {}).get("kind", "unknown")
                        if source_kind != "user":
                            excluded_sources[source_kind] += 1
                            continue
                        total_user_blocks += len(blocks)
                        session_interactions.append(
                            {
                                "prompt": "".join(blocks),
                                "response": "",
                                "intent": "Conversation record",
                                "aiAccuracy": "Not assessed",
                                "evaluationConfidence": 0,
                                "verificationMethod": "Compared with source JSONL text events",
                            }
                        )
                        session_provenance.append(
                            {
                                "archive": archive.name,
                                "member": member,
                                "sessionId": session_id,
                                "promptTime": iso_from_ms(event["time"]),
                                "promptSeq": event["seq"],
                                "promptSegments": blocks,
                                "responseSegments": [],
                                "nonTextBlockTypes": other_blocks,
                            }
                        )
                    elif blocks:
                        total_assistant_blocks += len(blocks)
                        if not session_interactions:
                            raise ValueError(f"Assistant text without preceding user message: {archive}:{member}")
                        session_provenance[-1]["responseSegments"].extend(
                            {"seq": event["seq"], "time": iso_from_ms(event["time"]), "text": block}
                            for block in blocks
                        )
                    elif other_blocks and session_provenance:
                        session_provenance[-1]["nonTextBlockTypes"].extend(other_blocks)
                for item, source in zip(session_interactions, session_provenance, strict=True):
                    item["response"] = "\n\n".join(segment["text"] for segment in source["responseSegments"])
                    interactions.append(item)
                    provenance.append(source)

    ordered = sorted(zip(interactions, provenance, strict=True), key=lambda pair: (pair[1]["promptTime"], pair[1]["archive"], pair[1]["member"], pair[1]["promptSeq"]))
    interactions = [item for item, _ in ordered]
    provenance = [source for _, source in ordered]
    journal = {
        "studentId": "Ziyang-Li",
        "groupId": "2",
        "taskId": "Issue #29 / PR #30 lane-change obstacle-stop integration",
        "tool": "DeepSeek Harness",
        "isPaid": False,
        "modelVersion": "deepseek-flash; claude-opus-5-5",
        "language": "Chinese (Simplified) and English",
        "interactions": interactions,
        "metaReflection": {
            "utilityScore": 4,
            "processEvolution": "The conversations progressed from auditing local Webots and repository state to diagnosing the lane-change stop, calibrating camera geometry, unifying coordinate frames, checking near-field safety, running closed-loop and negative-control cases, and preparing PR #30 for merge. Later prompts narrowed the claims to what the recorded runs actually showed.",
            "criticalMoment": "A normal_F_left pass did not establish that a near-field lead vehicle would stop safely. The conversations retained the blocked negative-control finding, then tested a narrower perception and braking-envelope correction before the final PR was merged.",
            "skillDependency": "AI accelerated repository inspection, trace analysis, code changes and test planning. Human judgement was still needed to set the safety gates, examine real Webots traces, distinguish measured results from simulation or offline estimates, and decide what evidence justified merging.",
            "synthesis": "Interface conventions, sensor calibration, planner behavior and acceptance tests had to agree for a lane change to be safe. The useful AI output was an iterative investigation with explicit evidence and unresolved limits, rather than a single proposed patch.",
        },
        "tags": ["issue-29", "PR-30", "conversation-transcript"],
        "status": "complete",
        "id": str(uuid.uuid5(uuid.NAMESPACE_URL, "USYD-ELEC5308/26-S2-Assignment2-Group2/PR30/DSH-sessions")),
        "createdAt": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
    }
    manifest = {
        "description": "Text blocks are copied exactly as stored in the supplied archives. Response blocks are joined with two newlines for readability; responseSegments retain exact boundaries. Only user/message events whose source.kind is 'user' are prompts. Runtime context, tool-job notices, skill catalogs and other injected user-role events are excluded and counted by source kind below. Automatic Mnemon maintenance subagents are excluded at the user's request; task subagents are included. Reasoning, tool calls, tool results and binary media are outside prompt/response text.",
        "archives": archive_records,
        "counts": {"sessionFiles": len({(p["archive"], p["member"]) for p in provenance}), "interactions": len(interactions), "userTextBlocks": total_user_blocks, "assistantTextBlocks": total_assistant_blocks, "excludedInjectedUserEvents": dict(excluded_sources), "excludedMaintenanceSessions": len(excluded_maintenance_sessions)},
        "excludedMaintenanceSessions": excluded_maintenance_sessions,
        "sources": provenance,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(journal, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("archives", nargs="+", type=Path)
    args = parser.parse_args()
    export(args.archives, args.output, args.manifest)
