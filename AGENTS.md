# AGENTS.md — MayaIntersectionMarker

Autodesk Maya C++ plugin (`MPxLocatorNode` + VP2 `MPxDrawOverride`) for pairwise triangle-triangle intersection detection and viewport visualization (Windows & Linux, Maya 2020–2027, Embree 4.x + GLM).

## Task Management (Beads / `bd`)

Beads is the single source of truth for project tasks. Do not create markdown TODO files.

- **Workspace**: `.beads` is a symlink to `~/beads/MayaIntersectionMarker/.beads` (embedded Dolt DB, gitignored).
- **Session start**: Run `bd prime` or `bd ready` to see unblocked tasks, then `bd show <id>` before editing.
- **Claiming work**: Run `bd update <id> --claim` before starting a task.
- **Hierarchy & Priority**: Keep to 2 levels (`epic` -> `task`/`bug`/`feature`). Priorities: `P0` (correctness/crash/build), `P1` (next-release core/perf), `P2` (standard feature/UX), `P3`/`P4` (exploratory/future).
- **Scope control**: Record newly discovered bugs or follow-up work via `bd create` (with `bd dep add` if ordered) instead of expanding the current task.
- **Closing work**: Close only after build/tests pass, recording the commit SHA and verification summary:
  ```bash
  bd close <id> --reason="commit <sha>: <verification summary>"
  ```
- **Field conventions (`description` / `notes` / `comments`)**:
  - `description`: Fixed scope, goal, and acceptance criteria (update only when requirements change; never put progress logs here).
  - `notes`: Living handoff snapshot (`bd update <id> --notes="..."`) kept concise (5–10 lines) with current design decisions, constraints, key files, and next step so another session can resume without scanning all comments.
  - `comments`: Append-only chronological work log (`bd comments add <id> "..." --author "<role>/<model>"`, e.g., `impl/codex-astra-low`, `analyst/carbon-high`, `coordinator/neon-medium`) for findings, benchmark numbers, failed attempts, review critiques, and commit SHAs.
- **Non-interactive rule**: Never run `bd edit` (opens an interactive editor). Always use `bd update` flags.

## Build & Verification

### Standalone C++ Unit Tests (no Maya SDK required)
```bash
cmake -S tests -B build-tests -DCMAKE_BUILD_TYPE=Release -DGLM_DIR=lib/glm
cmake --build build-tests --config Release --parallel
ctest --test-dir build-tests -C Release --output-on-failure
```

### Windows Maya Plugin Build
- Single version: `build.bat` (Visual Studio 2022 x64, requires `lib/embree` and `lib/glm`).
- All versions + module zip: `buildAll.bat`.
- CI: `.github/workflows/ci.yml` runs standalone tests on Ubuntu + Windows; `.github/workflows/release.yml` builds Maya 2020–2027 (Windows + Rocky Linux 8) on `v*` tags or `workflow_dispatch`.

## Coding Conventions

- Keep `#include` paths strictly case-matched to filenames (Linux CI builds on case-sensitive filesystems).
- Parenthesize `(std::min)` / `(std::max)` / `(std::numeric_limits<T>::max)()` in headers for MSVC `NOMINMAX` safety.
- Keep `.bat` files strictly ASCII with CRLF (`\r\n`) line endings.
- Do not run `git push` unless explicitly requested by the user.
