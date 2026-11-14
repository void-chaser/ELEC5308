import json, pathlib
d = pathlib.Path(r"docs/issue22-evidence/runs/c2-dynamic-rear-ttc-stage-commit-20261022-b")
print("=== controller_startup files ===")
for f in sorted((d/"controller_startup").glob("*")):
    print(f.name)
    for line in f.read_text(encoding="utf-8", errors="replace").splitlines()[-12:]:
        print("   ", line[:400])
print("=== ego_trace rows count ===")
lines=[l for l in (d/"ego_trace.jsonl").read_text(encoding="utf-8", errors="replace").splitlines() if l.strip()]
print(len(lines))
for line in lines[:2]:
    print("FIRST:", line[:600])
print("---")
for line in lines[-6:]:
    print("LAST:", line[:900])
print("=== acceptance_summary status ===")
s=json.loads((d/"acceptance_summary.json").read_text(encoding="utf-8"))
print(s.get("status"), s.get("runtime_status"))
print(json.dumps(s.get("webots_process"), indent=1)[:800])
