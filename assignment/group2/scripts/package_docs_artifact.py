"""Validate the generated site and add artifact browsing instructions."""

import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SITE = ROOT / "docs/_build/html"

required = (
    "index.html",
    "getting-started.html",
    "worked-example.html",
    "api/core.html",
    "api/core/types.html",
    "api/control/basic_controller.html",
    "css/base.css",
    "css/bootstrap.min.css",
    "js/bootstrap.bundle.min.js",
    "assets/_mkdocstrings.css",
    "search/search_index.json",
)

missing = [
    name for name in required
    if not (SITE / name).is_file() or (SITE / name).stat().st_size == 0
]
if missing:
    raise SystemExit("Missing or empty artifact files: " + ", ".join(missing))

instructions = """HTML DOCUMENTATION

Extract the complete archive. Keep all files and folders together.
Open a terminal in the extracted folder containing index.html.

With Python 3 available, run:

    python -m http.server 8765 --bind 127.0.0.1

Open this address in your browser:

    http://127.0.0.1:8765/index.html

Keep the terminal running while browsing. Press Ctrl+C to stop it.
No project installation, model weights, or simulator is needed for browsing.

Useful pages:
    getting-started.html
    worked-example.html
    api/core.html
    api/core/types.html

BUILD_INFO.json identifies the GitHub Actions source and run when available.
"""

(SITE / "BROWSE.txt").write_text(instructions, encoding="utf-8")
info = {
    "repository": os.environ.get("GITHUB_REPOSITORY"),
    "commit": os.environ.get("GITHUB_SHA"),
    "run_id": os.environ.get("GITHUB_RUN_ID"),
    "run_attempt": os.environ.get("GITHUB_RUN_ATTEMPT"),
}
(SITE / "BUILD_INFO.json").write_text(
    json.dumps(info, indent=2) + "\n", encoding="utf-8"
)
print(f"Artifact ready: {len(list(SITE.rglob('*.html')))} HTML pages.")
