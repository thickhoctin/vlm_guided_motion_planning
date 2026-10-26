# Architecture Decision Log

Decisions made or proposed as of 2026-10-26. This is a living record: capture alternatives and tradeoffs rather than silently changing architecture.

## ADR-001 — Separate new repository

**Accepted.** Project is `thickhoctin/vlm_guided_motion_planning`, separate from `thickhoctin/material_aware_embodied_ai`. Original source is read-only for this project unless explicit approval for changes is given. Reuse selected tested modules, not a wholesale copy of the perception pipeline.

## ADR-002 — 3D simulation with CARLA

**Accepted as target; installation pending.** Prioritize CARLA 0.9.16 packaged Windows server with WSL2 Linux client for visual 3D demonstrations on RTX 3070 Ti 8 GB. Tradeoff: increased simulator integration effort and GPU contention. CommonRoad is a complementary scenario/benchmark tool; FRENETIX is a relevant TUM AVS planning baseline; SUMO is optional later for richer traffic.

## ADR-003 — C++ owns physical motion and safety

**Accepted as design.** Keep dynamics, trajectory generation, feasibility checking, fallback and controller in modular C++20 libraries; Python/PyTorch VLM proposes high-level maneuvers. Never let VLM directly override deterministic control/safety checks.

## ADR-004 — Keep independent C++ core

**Accepted as design.** C++ planner should compile and be unit-tested without simulator, ONNX Runtime or Python dependencies. Make adapters depend inward on `vlm_planning_core`.

## ADR-005 — Consistent naming

**Accepted.** Use `vlm_guided_motion_planning` as repo/project and `vlm_planning` for C++ namespaces/headers/targets. Do not use confusing `vmp`/`vpm` variants.

## ADR-006 — Named-test runner

**Accepted; local pass reported.** Model testing on the previous `scene_core_tests.cpp` pattern: `vlm_planning_tests`, CTest registry, milestone `p2x_test_functions.inc`, helper `check()`. Test source stays **local-only** by explicit developer preference; GitHub CI cannot run the local named tests without that source.

## ADR-007 — No duplicate code

**Accepted.** Inspect existing file/function/type signatures before proposing new ones. `kmhToMps` should have only one authoritative implementation, with tests; prefer existing header-only `constexpr` form for simple arithmetic unless the developer selects another coherent design.

## ADR-008 — Research evidence first

**Accepted.** Build classical baselines before VLM; evaluate matched scenarios, keep ground truth separate from permitted inputs, report actual measurements and uncertainty, never fabricate progress or benchmarks.

## ADR-009 — Docs as session handoff

**Accepted.** Keep `docs/PROGRESS.md`, `docs/PROJECT_STATE.md` and `docs/SESSION_HANDOFF.md` current after every confirmed milestone. Changes to roadmap require recording rationale.

## ADR-010 — Local-only C++ tests

**Accepted by explicit developer request, 2026-10-26.** Do not upload `tests/` to the production GitHub repository. Continue local testing on WSL2; clean production checkouts must use `-DBUILD_TESTING=OFF` until the build design is refined. Tradeoff: independent developers and CI cannot reproduce local unit test evidence directly from GitHub. Do not misrepresent a local pass as remote CI verification.
