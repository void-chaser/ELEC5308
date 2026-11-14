import json, pathlib
d = pathlib.Path(r"docs/issue22-evidence/runs/c2-dynamic-rear-ttc-stage-commit-20261022-b")
print("=== process.json ===")
p = json.loads((d/"process.json").read_text(encoding="utf-8"))
print(json.dumps({k: p.get(k) for k in ("exit_code","timed_out","wall_time_s","wall_time_limit_s","started_at_utc")}, indent=1))
print("=== supervisor_runtime events ===")
for line in (d/"supervisor_runtime.jsonl").read_text(encoding="utf-8").splitlines():
    r = json.loads(line)
    print(r.get("simulation_time_s"), r.get("event"), {k: v for k, v in r.items() if k not in ("run_id","scenario_id","simulation_time_s","event")})
print("=== stdout tail ===")
print((d/"webots_stdout.log").read_text(encoding="utf-8", errors="replace")[-2500:])
print("=== stderr tail ===")
print((d/"webots_stderr.log").read_text(encoding="utf-8", errors="replace")[-2500:])
