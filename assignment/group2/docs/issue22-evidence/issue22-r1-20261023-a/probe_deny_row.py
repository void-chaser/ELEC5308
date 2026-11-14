import json, pathlib
d = pathlib.Path(r"docs/issue29-evidence/issue29-round3-20261023-c1/phase4-neg-front-gap-below-15-F-left")
tr=[json.loads(l) for l in (d/"ego_trace.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]
r=[x for x in tr if x.get("final_gate_reason")=="front_gap_below_minimum"][0]
keys=["simulation_time_s","ego_state_timestamp_s","packet_timestamp_s","packet_sequence","packet_age_s",
      "observation_timestamp_s","observation_age_s","front_gap_m","front_closing_speed_mps","front_ttc_s",
      "final_gate_reason","final_gate_result","coverage_valid","actor_ids","expected_actor_ids","direction"]
print(json.dumps({k:r.get(k) for k in keys}, indent=1, default=str)[:1500])
sc=json.loads((d/"scenario.json").read_text(encoding="utf-8"))
print("limits", sc["limits"])
