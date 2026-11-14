import json, pathlib
d = pathlib.Path(r"docs/issue22-evidence/runs/c2-dynamic-rear-ttc-stage-commit-20261022-b")
for f in (d/"controller_startup").glob("*.jsonl"):
    print("###", f.name)
    for line in f.read_text(encoding="utf-8").splitlines():
        r = json.loads(line)
        print(" ", r.get("stage"), {k:v for k,v in r.items() if k not in ("controller","stage","pid","parent_pid","executable","version","wall_time_utc","monotonic_time_s")})
