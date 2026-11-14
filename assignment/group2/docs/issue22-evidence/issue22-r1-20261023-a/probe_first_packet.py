import json, pathlib
for name, p in [("normalF","docs/issue29-evidence/issue29-postmerge-20261023-e1/postmerge-normal-F-left-run/webots/ego_trace.jsonl"),
                ("denyF","docs/issue29-evidence/issue29-round3-20261023-c1/phase4-neg-front-gap-below-15-F-left/ego_trace.jsonl")]:
    tr=[json.loads(l) for l in pathlib.Path(p).read_text(encoding="utf-8").splitlines() if l.strip()]
    first=[r for r in tr if isinstance(r.get("packet_session_id"), str)]
    print(name, "rows", len(tr), "first packet row t", first[0]["simulation_time_s"] if first else None,
          "coverage", first[0].get("coverage_valid") if first else None)
    print("   first coverage_valid row t", next((r["simulation_time_s"] for r in tr if r.get("coverage_valid") is True), None))
