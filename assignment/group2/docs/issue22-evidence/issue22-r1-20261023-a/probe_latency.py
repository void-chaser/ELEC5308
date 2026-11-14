
import json, pathlib
runs = {
 "r2-neg-front": r"docs/issue29-evidence/issue29-round2-20261022-b1/neg-front-gap-below-15-F-left",
 "r3-neg-front": r"docs/issue29-evidence/issue29-round3-20261023-c1/phase4-neg-front-gap-below-15-F-left",
 "normalF": r"docs/issue29-evidence/issue29-postmerge-20261023-e1/postmerge-normal-F-left-run/webots",
}
def rows(p):
    out=[]
    for line in p.read_text(encoding="utf-8",errors="replace").splitlines():
        line=line.strip()
        if not line: continue
        try: out.append(json.loads(line))
        except ValueError: pass
    return out
for name, root in runs.items():
    d = pathlib.Path(root)
    print("###", name)
    m = json.loads((d/"scenario_manifest.json").read_text(encoding="utf-8"))
    p = json.loads((d/"process.json").read_text(encoding="utf-8"))
    s = json.loads((d/"acceptance_summary.json").read_text(encoding="utf-8"))
    print("  head", (m.get("git") or {}).get("head", "")[:12], "exit", p.get("exit_code"), "wall", round(p.get("wall_time_s",0),1), "limit", p.get("wall_time_limit_s"))
    print("  status", s.get("status"), s.get("runtime_status"))
    ev = rows(d/"supervisor_runtime.jsonl"); tr = rows(d/"ego_trace.jsonl")
    req = next((e for e in ev if e.get("event")=="production_navigation_request_written"), None)
    print("  t_req", req and req["simulation_time_s"])
    edge = next((r for r in tr if r.get("edge_key")), None)
    print("  first edge_key row t", edge and edge["simulation_time_s"], "reason", edge and edge.get("final_gate_reason"), "result", edge and edge.get("final_gate_result"))
    deny = next((r for r in tr if r.get("final_gate_result")=="denied"), None)
    print("  first denied row t", deny and deny["simulation_time_s"], "reason", deny and deny.get("final_gate_reason"), "builder", deny and deny.get("builder_denial_reason"))
    if req and edge:
        print("  LATENCY req->first_edge_row", round(edge["simulation_time_s"]-req["simulation_time_s"],3))
    if req and deny:
        print("  LATENCY req->first_denied", round(deny["simulation_time_s"]-req["simulation_time_s"],3))
    print("  last trace t", tr[-1]["simulation_time_s"], "rows", len(tr))
