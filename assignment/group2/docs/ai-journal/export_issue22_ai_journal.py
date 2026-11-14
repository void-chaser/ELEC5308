"""Export/verify PR #32's four root-session transcripts without rewriting text.

Usage: python docs/ai-journal/export_issue22_ai_journal.py ARCHIVE_DIR [--verify]
Subagent members are never opened. Journal and provenance live beside this script.
"""
from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import uuid
import zipfile

SESSION_IDS = (
    "8cd8ad45-c966-4775-8bb1-9c627ffda3d8",
    "f058e541-d84e-478b-a7ff-8b246f07de57",
    "624b5cb4-f5aa-46ef-a47e-2e7948659f34",
    "462f3f34-a42e-4b5b-9f3b-c898d3600fc7",
)
ROOT = "session.v4.jsonl"
DEST = Path(__file__).resolve().parent
JOURNAL = DEST / "2026-10-23-issue22-pr32-sessions.json"
PROVENANCE = DEST / "2026-10-23-issue22-pr32-sessions.provenance.json"


def digest(text):
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def assessment(session_id, seq):
    if session_id == SESSION_IDS[0]:
        intents = {
            8: "Planning and audit", 339: "Review and correction", 476: "Version control",
            531: "Explanation", 540: "Review and test planning", 636: "Failure analysis",
            835: "Close-out review", 921: "Repository maintenance planning",
            1038: "Repository maintenance planning", 1163: "Plan revision",
            1188: "Merge sequencing clarification",
        }
        intent = intents.get(seq, "Review and planning")
        accuracy = "Mostly correct; subsequent corrections retained in transcript"
        confidence = 3
        method = (
            "Exact source-text comparison; cross-checked against later main-session corrections, "
            "the committed close-out prompt and the r2/r3 evidence. This is a retrospective "
            "AI-assisted assessment, not a claim that every historical statement was correct."
        )
        if seq in (476, 531, 1163, 1188):
            accuracy = "Consistent with recorded repository state or agreed workflow"
            confidence = 4
    else:
        intent = "Implementation, testing and evidence reporting"
        accuracy = "Mostly correct; reviewed and corrected across later checkpoints"
        confidence = 4
        method = (
            "Exact source-text comparison; compared reported commits and results with the "
            "committed test logs, r1/r2/r3 run summaries and unsafe-authorisation scans. "
            "Earlier blocked/failed runs and mistaken attributions remain verbatim."
        )
    return {
        "intent": intent, "aiAccuracy": accuracy, "evaluationConfidence": confidence,
        "verificationMethod": method,
    }


def extract(archive_dir):
    pairs = []
    archives = []
    excluded = Counter()
    models = set()
    totals = Counter()
    for sid in SESSION_IDS:
        archive = archive_dir / f"dsh-session-session-{sid}.zip"
        with zipfile.ZipFile(archive) as bundle:
            members = bundle.namelist()
            assert members.count(ROOT) == 1, archive.name
            excluded_members = sorted(n for n in members if n.endswith("session.v4.jsonl") and n != ROOT)
            raw = bundle.read(ROOT)
            events = [json.loads(line) for line in raw.decode("utf-8-sig").splitlines()]
        header = events[0]
        assert header["id"] == f"session-{sid}"
        assert not header.get("parentSession") and header.get("delegationDepth", 0) == 0
        archives.append({
            "name": archive.name, "sha256": hashlib.sha256(archive.read_bytes()).hexdigest(),
            "rootMember": ROOT, "rootSha256": hashlib.sha256(raw).hexdigest(),
            "sessionId": header["id"], "excludedSubsessionMembers": excluded_members,
        })
        current = None
        for event in events[1:]:
            kind = event.get("type")
            if kind == "request/header":
                config = event["data"]["header"].get("config", {})
                if config.get("model"):
                    models.add(config["model"])
            if kind not in ("user/message", "assistant/message"):
                continue
            message = event["data"].get("message", event["data"])
            blocks = [(i, b["text"]) for i, b in enumerate(message.get("content", [])) if b.get("type") == "text"]
            if kind == "user/message":
                source = message.get("source", {}).get("kind", "unknown")
                if source != "user":
                    excluded[source] += 1
                    continue
                source_record = {
                    "archive": archive.name, "member": ROOT, "sessionId": header["id"],
                    "promptSeq": event["seq"], "promptTimeMs": event["time"],
                    "promptSegments": [{"blockIndex": i, "text": text, "sha256": digest(text)} for i, text in blocks],
                    "responseSegments": [],
                    "nonTextPromptBlockTypes": [b.get("type") for b in message.get("content", []) if b.get("type") != "text"],
                }
                current = ({"prompt": "".join(t for _, t in blocks), "response": "", **assessment(sid, event["seq"])}, source_record)
                pairs.append(current)
                totals["userTextBlocks"] += len(blocks)
            elif blocks:
                if current is None:
                    raise ValueError(f"Assistant text without human prompt: {archive.name}:{event['seq']}")
                for index, text in blocks:
                    current[1]["responseSegments"].append({
                        "seq": event["seq"], "timeMs": event["time"], "blockIndex": index,
                        "text": text, "sha256": digest(text),
                    })
                totals["assistantTextBlocks"] += len(blocks)
        for item, source in [p for p in pairs if p[1]["archive"] == archive.name]:
            item["response"] = "".join(s["text"] for s in source["responseSegments"])
    pairs.sort(key=lambda p: (p[1]["promptTimeMs"], p[1]["archive"], p[1]["promptSeq"]))
    return pairs, archives, dict(excluded), sorted(models), dict(totals)


def verify(archive_dir):
    journal = json.loads(JOURNAL.read_text(encoding="utf-8"))
    manifest = json.loads(PROVENANCE.read_text(encoding="utf-8"))
    pairs, archives, excluded, models, totals = extract(archive_dir)
    assert manifest["archives"] == archives
    assert journal["interactions"] == [p[0] for p in pairs]
    assert manifest["sources"] == [p[1] for p in pairs]
    assert journal["modelVersion"] == "; ".join(models)
    assert manifest["counts"]["excludedInjectedUserEvents"] == excluded
    assert all(manifest["counts"][k] == v for k, v in totals.items())
    # Independently replay text events: check every exact block and its order, not just hashes.
    seen = Counter()
    for archive_record in archives:
        with zipfile.ZipFile(archive_dir / archive_record["name"]) as bundle:
            events = [json.loads(line) for line in bundle.read(ROOT).splitlines()]
        expected = []
        for event in events:
            if event.get("type") not in ("user/message", "assistant/message"):
                continue
            msg = event["data"].get("message", event["data"])
            role = "prompt" if event["type"] == "user/message" else "response"
            if role == "prompt" and msg.get("source", {}).get("kind") != "user":
                continue
            for i, b in enumerate(msg.get("content", [])):
                if b.get("type") == "text":
                    expected.append((role, event["seq"], i, b["text"]))
        actual = []
        for source in manifest["sources"]:
            if source["archive"] != archive_record["name"]:
                continue
            assert source["member"] == ROOT
            actual.extend(("prompt", source["promptSeq"], b["blockIndex"], b["text"]) for b in source["promptSegments"])
            actual.extend(("response", b["seq"], b["blockIndex"], b["text"]) for b in source["responseSegments"])
        assert actual == expected, archive_record["name"]
        seen["exactTextBlocksCompared"] += len(expected)
    assert len(pairs) == 16
    assert len(archives) == 4
    print(json.dumps({"result": "PASS", **manifest["counts"], **seen}, ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive_dir", type=Path)
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    if args.verify:
        verify(args.archive_dir)
        return
    if JOURNAL.exists() or PROVENANCE.exists():
        raise FileExistsError("Refusing to overwrite an existing journal; use --verify instead.")
    pairs, archives, excluded, models, totals = extract(args.archive_dir)
    journal = {
        "studentId": "void-chaser", "groupId": "2",
        "taskId": "Issue #22 / PR #32 target-lane front and rear clearance validation",
        "tool": "DeepSeek Harness", "isPaid": False,
        "modelVersion": "; ".join(models),
        "language": "Chinese (Simplified) and English; reflections in English (Australia)",
        "interactions": [p[0] for p in pairs],
        "metaReflection": {
            "utilityScore": 4,
            "processEvolution": "The work began by checking whether the old Issue #22 description still matched the repository. A planning session produced staged executor prompts, then reviewed read-only findings, implementation changes, real Webots runs and final-world re-verification. Failed and blocked runs led to narrower corrections rather than relaxed acceptance criteria. The final workflow separated evidence collection, PR readiness, the AI Journal and merge authorisation. A proposed documentation clean-up was explicitly withdrawn after dependencies and risk were examined.",
            "criticalMoment": "The key distinction was between a defect in the safety decision and a defect in the simulator test harness. The conversations identified commanded rather than measured actor velocity, a nearly impossible stability-history window, an actor recovery that was logged without proving the actor existed, and a pause scheduled before the relevant observation could be built. Each required a correction at its own layer and a negative control. Reviews also corrected a mistaken run attribution and required successful cases to be repeated on the final world instead of treating old-world evidence as current.",
            "skillDependency": "AI reduced the effort of tracing the Supervisor-to-packet-to-observation chain, deriving reachable TTC scenarios, writing regression tests and analysing many traces. Without AI, correlating timestamps, actor ownership, geometry, hashes and execution identity would have required substantially more manual work. Engineering judgement remained necessary to preserve the 15 m, 3 s, 0.15 s and 12 degree safety limits, reject unsupported claims and decide which real-world-simulation evidence justified moving to the next checkpoint.",
            "synthesis": "I learned to distinguish implemented mechanisms, offline reasoning and measured simulator evidence. A passing unit test or an unsafe-authorisation count of zero does not alone prove that the intended scenario occurred or recovered correctly. Reliable integration required measured truth, reachable triggers, verified recovery, original observation timestamps, consistent final-world assets and explicit limits on what each run established. AI was useful as an iterative implementation and review aid, not an infallible source; the journal therefore retains the original mistakes and their later corrections.",
        },
        "tags": ["issue-22", "PR-32", "Webots", "clearance-validation", "root-sessions-only", "verbatim-transcript"],
        "status": "complete",
        "id": str(uuid.uuid5(uuid.NAMESPACE_URL, "USYD-ELEC5308/26-S2-Assignment2-Group2/PR32/root-DSH-sessions")),
        "createdAt": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
    }
    manifest = {
        "description": "Only the root session.v4.jsonl in each supplied archive is read. Every text block in human-origin user/message events and assistant/message events is copied exactly, including intermediate assistant replies and historical errors. Multiple text blocks are concatenated with an empty separator: no extra whitespace, translation, normalisation, truncation or deduplication is applied. Exact block boundaries, sequence numbers, times and UTF-8 SHA-256 values are retained below. All subsessions are excluded. Injected runtime/skill/job/agent messages, reasoning, tool calls/results and binary media are not human Prompt/AI Response text and are outside this journal. A subagent summary quoted in a root-session assistant response remains root-session text.",
        "metadataNotes": {
            "studentId": "void-chaser, explicitly confirmed by the maintainer for this Journal; neither the existing PR #30 identity nor the example identity is used.",
            "toolAndModel": "The tool is the exported DeepSeek Harness session; modelVersion comes from root request/header config.model fields, not the example's ChatGPT/6.1.",
            "isPaid": "False follows the supplied template and existing project journal. Session exports do not establish subscription or billing status.",
            "evaluation": "Intent, accuracy, confidence and metaReflection are retrospective AI-assisted annotations, not verbatim transcript or independently authored student testimony. Confidence refers to the retrospective assessment, not a guarantee for every historic claim. Complete means the journal export is complete, not that all historic proposals were adopted.",
            "scope": "Exactly the four supplied exports, ending at their exported checkpoints; this journal does not invent later merge results.",
        },
        "archives": archives,
        "counts": {"rootSessions": len(archives), "interactions": len(pairs), **totals,
                   "excludedSubsessions": sum(len(a["excludedSubsessionMembers"]) for a in archives),
                   "excludedInjectedUserEvents": excluded},
        "sources": [p[1] for p in pairs],
    }
    for path, value in ((JOURNAL, journal), (PROVENANCE, manifest)):
        path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    verify(args.archive_dir)


if __name__ == "__main__":
    main()
