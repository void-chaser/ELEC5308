# Getting started

## Requirements

- Git
- Python 3.12 for the documentation workflow
- Internet access for initial dependency installation

The library currently declares Python 3.11 or later.
The documentation environment uses Python 3.12.

## Clone the repository

    git clone https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2.git
    cd 26-S2-Assignment2-Group2

## Windows PowerShell

Ensure that `python --version` reports Python 3.12, then run:

    python -m venv .venv-docs
    .\.venv-docs\Scripts\python.exe -m pip install -r requirements-docs.txt
    .\.venv-docs\Scripts\python.exe -m pip install --no-deps -e .
    .\.venv-docs\Scripts\python.exe examples/docs/planning_control.py
    .\.venv-docs\Scripts\python.exe scripts/generate_api_docs.py
    .\.venv-docs\Scripts\python.exe -m mkdocs build --strict
    .\.venv-docs\Scripts\python.exe scripts/check_docs_html.py

Preview the site:

    .\.venv-docs\Scripts\python.exe -m mkdocs serve

## Linux and macOS

Ensure that Python 3.12 and its virtual-environment support are available:

    python3.12 -m venv .venv-docs
    .venv-docs/bin/python -m pip install -r requirements-docs.txt
    .venv-docs/bin/python -m pip install --no-deps -e .
    .venv-docs/bin/python examples/docs/planning_control.py
    .venv-docs/bin/python scripts/generate_api_docs.py
    .venv-docs/bin/python -m mkdocs build --strict
    .venv-docs/bin/python scripts/check_docs_html.py

Preview the site:

    .venv-docs/bin/python -m mkdocs serve

Open <http://127.0.0.1:8000/> while the preview server is running.
Press Ctrl+C in the terminal to stop it.

## Generated HTML

The generated entry point is:

    docs/_build/html/index.html

Keep the complete HTML directory together, including its stylesheets,
scripts, and API pages. Use a local HTTP server for browsing and search.

From the repository root, run:

    python -m http.server 8765 --bind 127.0.0.1 --directory docs/_build/html

Open <http://127.0.0.1:8765/index.html> and keep the server running.

For a downloaded CI artifact, extract the complete archive and follow
the included `BROWSE.txt` instructions.

## Optional runtime dependencies

Building the API reference and running the worked example do not require
PyTorch, OpenCV, model weights, or a simulator.

Actual perception inference and simulator demonstrations have additional
dependencies and configuration requirements. Consult their corresponding
example README files before running them.

## Maintaining documentation

Update source docstrings when changing API behavior or signatures.

After adding, removing, or renaming public declarations, regenerate the
API reference pages and run the strict build again.

The worked-example page includes the executable example source directly,
so changes to that source are reflected in the next documentation build.
