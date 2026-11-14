import json, sys
from pathlib import Path

path = Path(sys.argv[1])
with path.open("rb") as stream:
    stream.seek(0, 2)
    size = stream.tell()
    block = 65536
    stream.seek(max(0, size - block))
    data = stream.read()
lines = [line for line in data.splitlines() if line.strip().startswith(b"{")]
last = json.loads(lines[-1])
print("size", size)
print("last t", last.get("simulation_time_s"), "state", last.get("planner_state"),
      "speed", last.get("ego_speed_mps"), "emergency_stop", last.get("emergency_stop"))
