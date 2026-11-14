"""Timeline arithmetic for the pre-execution packet pause (T3)."""
from __future__ import annotations

import json
from pathlib import Path

OUT = Path(__file__).resolve().parent / "pause_before_timeline.json"
REQUEST_S = 2.0
PAUSE_START_S = 1.8
PAUSE_DURATION_S = 0.6
PUBLISH_PERIOD_S = 0.01
FIRST_GATE_S = REQUEST_S + PUBLISH_PERIOD_S
MAX_AGE_S = 0.15

last_packet = PAUSE_START_S - PUBLISH_PERIOD_S
age = FIRST_GATE_S - last_packet
recovery = PAUSE_START_S + PAUSE_DURATION_S
payload = {
    "request_s": REQUEST_S,
    "pause_start_s": PAUSE_START_S,
    "pause_end_s": recovery,
    "last_packet_before_pause_s": last_packet,
    "first_gate_s": FIRST_GATE_S,
    "packet_age_at_first_gate_s": round(age, 6),
    "max_truth_age_s": MAX_AGE_S,
    "stale_at_first_gate": age > MAX_AGE_S,
    "first_packet_after_recovery_s": recovery + PUBLISH_PERIOD_S,
    "first_acceptance_lower_bound_s": recovery + PUBLISH_PERIOD_S,
}
OUT.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
print(json.dumps(payload, indent=2, sort_keys=True))
