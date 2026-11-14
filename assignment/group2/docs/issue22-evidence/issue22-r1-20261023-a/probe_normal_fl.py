
import json, pathlib
base = pathlib.Path(r"docs/issue29-evidence/issue29-postmerge-20261023-e1/postmerge-normal-F-left-run/webots")
def rows(p):
    out=[]
    for line in (base/p).read_text(encoding="utf-8",errors="replace").splitlines():
        line=line.strip()
        if not line: continue
        try: out.append(json.loads(line))
        except ValueError: pass
    return out
ev = rows("supervisor_runtime.jsonl")
tr = rows("ego_trace.jsonl")
req = [e for e in ev if e.get("event")=="production_navigation_request_written"]
print("request events:", [(e["simulation_time_s"]) for e in req])
t_req = req[0]["simulation_time_s"] if req else None
first_gate = next((r for r in tr if r.get("final_gate_reason") not in (None,"")), None)
first_route = next((r for r in tr if r.get("route_epoch") is not None), None)
first_obs = next((r for r in tr if r.get("observation_timestamp_s") is not None), None)
print("t_req", t_req)
print("first route row t", first_route and first_route["simulation_time_s"])
print("first observation row t", first_obs and first_obs["simulation_time_s"])
print("first gate row t", first_gate and first_gate["simulation_time_s"], first_gate and first_gate.get("final_gate_reason"))
if t_req is not None and first_gate is not None:
    print("LATENCY request->first_gate_s", round(first_gate["simulation_time_s"]-t_req,3))
if t_req is not None and first_route is not None:
    print("LATENCY request->first_route_s", round(first_route["simulation_time_s"]-t_req,3))
print("trace rows", len(tr), "first t", tr[0]["simulation_time_s"], "last t", tr[-1]["simulation_time_s"])
print("packets rows", len(rows("publisher_packets.jsonl")))
# D5: rows with no packet identity
noident = [r for r in tr if not (isinstance(r.get("packet_session_id"), str) and isinstance(r.get("packet_sequence"), int))]
print("rows without packet identity:", len(noident))
if noident:
    print("first noident t", noident[0]["simulation_time_s"], "last t", noident[-1]["simulation_time_s"])
    tail_auth = [r for r in noident if r.get("final_gate_result") in ("accepted","maintained") or r.get("final_gate_reason")=="planner_accepted_exact_edge"]
    print("noident rows with authorization:", len(tail_auth))
last_pkt = max((i for i,r in enumerate(tr) if isinstance(r.get("packet_session_id"), str)), default=-1)
print("last packet-bearing row index", last_pkt, "of", len(tr)-1)
tail = tr[last_pkt+1:]
print("tail rows after last packet row:", len(tail))
from collections import Counter
print("tail final_gate_result:", Counter(r.get("final_gate_result") for r in tail))
print("tail gate reasons:", Counter(r.get("final_gate_reason") for r in tail))
print("tail planner states:", Counter(r.get("planner_state") for r in tail))
