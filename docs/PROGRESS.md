# Progress and Evidence Log

Updated: **2026-10-26**. **Current lesson: P2.0.2D** — coordinate frames and CARLA adapter conventions; P2.0.2C unit verification remains deferred. Progress is not equal to completion of the entire P2.0 stage.

## Milestone board

| Milestone | Status | Evidence / limitation |
| --- | --- | --- |
| P2.0.1 — Original repository audit | Completed for GitHub baseline | Inspected `material_aware_embodied_ai` public/connected repository snapshot at `c6371de`; local implementation may be newer |
| P2.0.2A — C++20 + CMake smoke test | Locally reported passed | Developer supplied terminal output showing `1/1` CTest passing |
| P2.0.2B — Named-test framework | Locally reported passed | Developer reported resolving `SmokeCpp20` CTest command and passing test; test files intentionally local-only |
| P2.0.2C — Units contracts | Deferred verification | No named unit-test evidence; remote header declares a `constexpr` function without its definition visible to consumers |
| P2.0.2D — Frame and timing contracts | **Current** | Developer requested continuing; first frame-contract exercise pending |
| P2.0.3 — CARLA environment | Not started | Windows packaged server / WSL2 client planned |
| P2.0.4 — Robust CMake/test setup | Not started | Production build uses `-DBUILD_TESTING=OFF`; CTest suite stays local-only by design |
| P2.1 – P2.7 | Not started | Curriculum only; no experiments claimed |

## Confirmed activity

- 2026-10-26: Activated `vlm_guided_motion_planning` as a standalone project.
- 2026-10-26: Selected CARLA 0.9.16 as initial 3D simulator target; CommonRoad and FRENETIX reserved for later benchmarking; SUMO optional.
- 2026-10-26: Original project GitHub source audited read-only for geometry, camera transforms, image and inference code; no wholesale duplication approved.
- 2026-10-26: Developer created a local CMake C++20 project, debugged target-name and standard errors, then supplied a successful `1/1` smoke CTest run.
- 2026-10-26: Developer adopted a named-test runner modeled on the old `scene_core_tests.cpp` with `p20_test_functions.inc` and reported the renamed test passing after CTest registration correction.
- 2026-10-26: The developer pointed out a repeated `kmhToMps()` proposal; future lessons must inspect existing files before suggesting definitions.
- 2026-10-26: Developer explicitly requested keeping C++ tests local and not uploading them to the production repository; testing documentation updated accordingly.
- 2026-10-26: Earlier GitHub `4d63f7e` showed a `units.h` placeholder. Newer GitHub `02aa835` changed the header to a `constexpr` declaration without a definition; `src/units.cpp` defines the function, but CMake still exposes only an INTERFACE library. Consumers still lack a reliably linked definition. This remains open, without assuming the local checkout is identical.

## Current acceptance checklist

- [x] Separate new project exists and is connected through GitHub.
- [x] Existing project audit has reuse candidates (GitHub baseline, not all latest local code).
- [x] C++20 + CTest smoke run reported passing locally.
- [x] Named CTest registration reported passing locally.
- [x] Record the developer's policy: **do not upload tests to the production repository**. Keep using local tests.
- [ ] Resolve duplicate/inconsistent `kmhToMps` definitions with the developer; keep exactly one implementation.
- [ ] Confirm named unit conversion tests, including `36 km/h = 10 m/s`, zero and negative cases.
- [ ] Confirm clean-clone production configure/build with `-DBUILD_TESTING=OFF` and separately verify local-only CTest.
- [ ] Define CARLA ↔ planner coordinate/frame/timestamp contracts.
- [ ] Install and validate CARLA (not yet attempted).

## Next mentoring action

Proceed to **P2.0.2D coordinate-frame conventions**, numerical example, and a small local-only test exercise. Do not ask the developer to upload tests. Track the separate unit-definition issue without claiming it is verified; CARLA setup follows frame contracts.

## Previous repository context

`thickhoctin/material_aware_embodied_ai` reached P1.10 TODO 50B (RGB image → C++ preprocessing → ONNX material mask) as reported by the developer. TODO 50C (confidence-aware RGB-D/material fusion) was remaining at this handoff. That repo is **separate**, and no changes to it are implied by this project.
