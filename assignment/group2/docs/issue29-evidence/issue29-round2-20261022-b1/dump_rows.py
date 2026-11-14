"""Dump selected ego-trace rows for issue #29 round 2 analysis.

Usage: python dump_rows.py <trace.jsonl> <start> <end> [field ...]
"""
from __future__ import annotations

import json
import sys

path = sys.argv[1]
start = int(sys.argv[2])
end = int(sys.argv[3])
fields = sys.argv[4:]

rows = [json.loads(line) for line in open(path, encoding="utf-8")]
print("rows", len(rows))
if not fields:
    print("keys:", sorted(rows[0].keys()))
    sys.exit(0)

for index in range(start, min(end + 1, len(rows))):
    row = rows[index]
    out = {"idx": index}
    for field in fields:
        if field in row:
            out[field] = row[field]
    print(json.dumps(out, sort_keys=False))
