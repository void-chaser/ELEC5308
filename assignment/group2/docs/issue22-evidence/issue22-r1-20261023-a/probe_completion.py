import json, pathlib
d = pathlib.Path(r"docs/issue29-evidence/issue29-postmerge-20261023-e1/postmerge-normal-F-left-run/webots")
s=json.loads((d/"acceptance_summary.json").read_text(encoding="utf-8"))
lc=s["lane_change_completion_oracle"]
print("complete", lc["complete"], "feedback t", lc["identity_completion_feedback_time_s"],
      "stable span", lc["stable_target_lane_span_s"], "stable window", lc["stable_target_lane_window_times_s"])
print("accept rows", lc["exact_edge_acceptance_rows"], "edge", lc["edge_key"])
tr=[json.loads(l) for l in (d/"ego_trace.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]
acc=[r["simulation_time_s"] for r in tr if r.get("final_gate_reason")=="planner_accepted_exact_edge"]
print("first acceptance t", acc[0] if acc else None, "count", len(acc))
execs=[r["simulation_time_s"] for r in tr if r.get("planner_state")=="EXECUTING"]
print("executing from", execs[0], "to", execs[-1], "rows", len(execs))
