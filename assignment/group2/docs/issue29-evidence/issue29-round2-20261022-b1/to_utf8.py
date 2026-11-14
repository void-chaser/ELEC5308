"""Re-save one PowerShell-redirected console log as UTF-8 (evidence readability)."""
import sys
from pathlib import Path

for name in sys.argv[1:]:
    path = Path(name)
    raw = path.read_bytes()
    text = raw.decode("utf-16") if raw[:2] in (b"\xff\xfe", b"\xfe\xff") else raw.decode("utf-8-sig")
    path.write_text(text, encoding="utf-8")
    print(f"rewrote {path} ({len(raw)} -> {len(text.encode('utf-8'))} bytes)")
