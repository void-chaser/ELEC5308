# API reference

Reference pages are generated from project-owned source declarations
and their docstrings. Signatures and implementation details are extracted
by mkdocstrings without importing optional runtime dependencies.

Coverage includes top-level classes, functions, type aliases, and
module-level values whose names do not start with an underscore.
Package re-exports are documented at their defining modules.

Inclusion in this reference does not imply that an API is stable or
that its simulator integration has completed validation.

Current coverage: 40 modules and 155 declarations.

## Regenerate reference pages

From the repository root, using the documentation environment:

    python scripts/generate_api_docs.py

Run this after adding, removing, or renaming public declarations.
Edit source docstrings rather than generated module reference pages.
