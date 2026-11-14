# ELEC5308 Group 2 Autonomy

A simulator-independent Python autonomy library used in ELEC5308 Assignment 2.

The library separates shared data structures, perception, planning, control,
and simulator adapters.

## Start here

- [Getting started](getting-started.md): installation, build, and preview.
- [Worked example](worked-example.md): executable planning and control example.
- [API reference](api/core.md): coverage and reference maintenance.

## Main API areas

- [Shared data types](api/core/types.md)
- [Module interfaces](api/core/interfaces.md)
- [Perception pipeline](api/perception/pipeline.md)
- [Local planner](api/planning/basic_planner.md)
- [Controller](api/control/basic_controller.md)
- [Webots adapter](api/adapters/webots/adapter.md)

## Documentation status

The reference covers project-owned public declarations in core, perception,
planning, control, and simulator adapter modules.

Development continues. Reference inclusion does not imply a stable API or
completed simulator validation. The worked example uses synthetic perception
data and does not establish closed-loop driving performance.

## Build

From the repository root, using the documentation environment:

    python scripts/generate_api_docs.py
    python -m mkdocs build --strict
    python scripts/check_docs_html.py

## Browse the generated HTML

From the repository root:

    python -m http.server 8765 --bind 127.0.0.1 --directory docs/_build/html

Open <http://127.0.0.1:8765/index.html>.
Keep the server running while browsing, and press Ctrl+C to stop it.
