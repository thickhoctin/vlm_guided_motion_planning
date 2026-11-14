# Engineering and Testing Standards

> **CURRENT STATUS (2026-11-14):** This document retains historical P2/Nov 2 material. The active feature branch is `feature/transfuser-shadow-inference`, and the current lesson is **P15.B.1A — standalone PySide6 four-panel dashboard** (not implemented). Live TransFuser-K1 shadow inference, aligned front RGB capture and Qwen one-shot/replay already exist. Read [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md) for current implementation, clear/blocked results, LiDAR/Qt plan and limitations. Do not treat old "no VLM" statements or old "P2.4 next" instructions below as the current state.


## Coding

- C++20, RAII, value semantics, STL containers, explicit ownership and const-correctness.
- Prefer simple, testable interfaces and separate compilation only where useful.
- Internal values use SI units. Validate external inputs, timestamps, tensor shapes and numerical finiteness.
- Include guards or `#pragma once`; headers should compile independently.
- Keep public headers under `include/vlm_planning/...` and use consistent `#include "vlm_planning/..."` paths.
- Respect the existing `constexpr` `kmhToMps` design; do not introduce duplicate declarations/definitions.
- Start with `-Wall -Wextra -Wpedantic` and later add sanitizers to Debug configurations, without claiming they have run until verified.
- Do not optimize before obtaining a functional and measurable baseline.

## Test framework adopted from the original C++ project

- One executable `vlm_planning_tests` with `main(int argc, char* argv[])`.
- Each test is `bool testExample()`, returning true on success and reporting failures with `check(condition, "message")`.
- A `TestCase { std::string_view name; bool (*run)(); }` registry dispatches the requested name.
- Keep milestone-specific test functions in `tests/p20_test_functions.inc`, `p21_test_functions.inc`, etc., included before the registry.
- CMake registers one CTest entry per name using `foreach` and `add_test(NAME ... COMMAND vlm_planning_tests "...")`.
- Make sure CMake's list of test names matches the C++ registry. Prefer `std::to_array<TestCase>(...)` for an automatically deduced count.
- Unknown test names should return nonzero; caught exceptions should print a useful message and fail the test.
- **Developer-approved policy:** tests remain **local-only**; do not upload files under `tests/` to the production repo. This sacrifices clean-clone CTest and remote CI reproducibility, which must be disclosed honestly.

## Local test commands

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j2
ctest --test-dir build --output-on-failure
ctest --test-dir build -R '^SmokeCpp20$' --output-on-failure
```

These commands run in the developer's **local** WSL checkout where test files exist. For a clean production checkout use `cmake -S . -B build -DBUILD_TESTING=OFF` before building; this policy intentionally keeps tests off GitHub. See [PROJECT_STATE.md](PROJECT_STATE.md).

## Mandatory review format

For every C++ code review: **Critical**, **Bug**, **Warning**, or **Improvement**; file path, line(s), root cause, minimal correction and test evidence. Say whether line numbers are verified against a particular GitHub commit/file or relative to a pasted snippet/screenshot. Never fabricate line numbers. The developer implements the TODO, then sends code and test output; only then advance.

## Scientific reproducibility

Record software versions, hardware, random seeds, scenario IDs, sensor settings, model checkpoints, training/validation/test splits, scripts and commands. Preserve raw failure logs. Do not market local test output as a remote CI pass, unmeasured latency as real-time, or simulated safety checks as a production safety guarantee.
