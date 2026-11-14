import json, pathlib
base = pathlib.Path(r"docs/issue22-evidence/runs")
for name in ["c2-dynamic-rear-ttc-stage-commit-20261022-b","c2-dynamic-rear-ttc-20261022-a","round5-S3-dynamic-rear-ttc-real-20261022-b111"]:
    d = base/name
    if not d.exists():
        print(name, "MISSING"); continue
    m = json.loads((d/"scenario_manifest.json").read_text(encoding="utf-8"))
    p = json.loads((d/"process.json").read_text(encoding="utf-8"))
    s = json.loads((d/"acceptance_summary.json").read_text(encoding="utf-8"))
    g = m.get("git", {})
    print("###", name)
    print("  head:", g.get("head"), "dirty:", g.get("dirty"), "branch:", g.get("branch"))
    print("  exit:", p.get("exit_code"), "wall:", round(p.get("wall_time_s",0),1), "timed_out:", p.get("timed_out"))
    print("  verifier status:", s.get("status"), s.get("runtime_status"))
    print("  scenario:", m.get("scenario_id"))
