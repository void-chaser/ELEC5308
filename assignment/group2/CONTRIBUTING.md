# Contributing Guide

This document defines the contribution workflow for the ELEC5308 Assignment 1 team repository.

## 1. General Workflow

1. Synchronise your local `main` branch with the group repository.
2. Create a focused branch from the latest `main`.
3. Implement and validate one logical change.
4. Commit the change with a clear message.
5. Push the branch to your personal fork.
6. Open a pull request against the group repository's `main` branch.
7. Request review from at least one teammate.
8. Address review comments before merging.

Do not commit feature work directly to `main`.

## 2. Branch Naming

Use a short category followed by a descriptive name:

```text
feat/lane-detection
fix/path-planner-edge-case
docs/api-guide
test/control-integration
build/project-scaffold
chore/contribution-workflow
```

Recommended categories:

- `feat`: new functionality
- `fix`: bug fixes
- `docs`: documentation
- `test`: test-related changes
- `build`: packaging, dependencies or build configuration
- `chore`: repository maintenance and workflow changes

## 3. Commit Messages

Use concise, imperative commit subjects:

```text
feat: add lane boundary detector
fix: handle empty waypoint sequence
docs: describe planner interface
test: add steering controller tests
build: configure package dependencies
```

Keep each commit focused on one logical change.

When an AI agent is used, declare its use in the relevant commit message as required by the assignment specification.

## 4. Pull Requests

Each pull request should:

- contain one focused change;
- explain its purpose and main modifications;
- describe the validation performed;
- complete the brief AI Disclosure section;
- avoid unrelated formatting or generated-file changes;
- request review from at least one teammate.

Use the repository pull request template and complete all applicable sections. Mark non-applicable checks clearly rather than claiming they were performed.

## 5. Validation

Run checks relevant to the files changed. For Python implementation changes, the standard checks are:

```bash
pytest
ruff check .
```

Also use targeted manual checks where automated testing is not sufficient.

Documentation-only or workflow-only pull requests may instead be validated with appropriate checks such as:

```bash
git diff --check
```

Record the commands and manual checks in the pull request description.

## 6. Review and Merge

At least one teammate should review and approve a pull request before it is merged.

Reviewers should check:

- correctness and scope;
- compatibility with agreed interfaces;
- test coverage and validation evidence;
- documentation updates;
- AI-use disclosure;
- absence of secrets, datasets, model weights and unintended generated files.

The author should resolve review comments before merging.

## 7. AI Usage

AI may assist with planning, drafting, debugging and review, subject to the course requirements.

For significant AI-assisted work:

- record the interaction using the course AI Journal VSCode extension;
- declare AI-agent use in the relevant commit messages;
- complete the brief AI Disclosure section in the pull request;
- manually review and validate all generated output;
- remain responsible for every submitted change.

The AI Journal is the primary record of significant AI interactions. Detailed journal content does not need to be duplicated in the pull request.

## 8. Repository Hygiene

Do not commit:

- credentials, API keys or `.env` files;
- virtual environments or Python caches;
- large datasets or trained model weights;
- generated build and documentation output;
- unrelated personal files.

Update `.gitignore` when a new category of generated file is introduced.