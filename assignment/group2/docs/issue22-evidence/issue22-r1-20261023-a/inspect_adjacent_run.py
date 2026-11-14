import json, pathlib
d = pathlib.Path(r"docs/issue29-evidence/issue29-round3-20261023-c1/phase4-neg-adjacent-lane-actor-F-left")
s = json.loads((d/"acceptance_summary.json").read_text(encoding="utf-8"))
print("status", s["status"], s["runtime_status"])
print("completion", json.dumps(s["lane_change_completion_oracle"], indent=1)[:900])
print("rejection", s.get("rejection_measurement_gate_oracle"))
from collections import Counter
tr=[json.loads(l) for l in (d/"ego_trace.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]
print("rows", len(tr), "last t", tr[-1]["simulation_time_s"])
print("gate reasons", Counter(r.get("final_gate_reason") for r in tr).most_common(6))
print("gate results", Counter(r.get("final_gate_result") for r in tr).most_common(6))
print("planner states", Counter(r.get("planner_state") for r in tr).most_common(6))
sp=[r["ego_speed_mps"] for r in tr if isinstance(r.get("ego_speed_mps"),(int,float))]
print("ego speed max", max(sp), "mean last 50", sum(sp[-50:])/50)
