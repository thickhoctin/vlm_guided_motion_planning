# Project State — Audited GitHub Snapshot

As of **2026-10-26**, before this documentation commit:

- Repository: `thickhoctin/vlm_guided_motion_planning` (private), branch `main`.
- Source baseline SHA: `4d63f7eda22205f1163a2f01b46ee6dee42b619f` (commit message: "add units.cpp for km/h to m/s conversion function").
- Developer local checkout: `/home/thickhoctin/cpp_projects/vlm_guided_motion_planning` on WSL2 Ubuntu 24.04.
- Hardware: NVIDIA RTX 3070 Ti (8 GB); Windows host and Linux toolchain.
- These observations describe **GitHub**; recent local edits may differ.

## Tracked GitHub source files at the baseline

`.gitignore`  
`CMakeLists.txt`  
`README.md`  
`include/vlm_planning/common/units.h`  
`src/units.cpp`

No `tests/` files were present in the tracked GitHub tree. This is a major reproducibility discrepancy: locally reported CTest success cannot currently be reproduced from a clean clone of this GitHub revision.

## Verified source issues (line numbers are from GitHub at the SHA above)

| Severity | Location | Root cause and consequence | Recommended next action |
| --- | --- | --- | --- |
| **Bug** | `.gitignore:91–92` (`/tests/*`) | All new files directly inside `tests/` are ignored; named tests are missing from GitHub | Remove this ignore entry (or narrow it to generated output), then add test sources intentionally |
| **Bug** | `CMakeLists.txt:35` | Compiles `tests/vlm_planning_tests.cpp`, which is absent from GitHub; a clean clone cannot build with testing enabled | Track the runner and included test functions before claiming reproducibility |
| **Bug** | `include/vlm_planning/common/units.h:6–12` | A header-defined `constexpr kmhToMps` returns `0.0`, not a speed conversion | Reconcile with local source and implement correctly in exactly one place |
| **Warning** | `src/units.cpp:1–6` | Another `kmhToMps` definition exists and uses `#include "units.h"`, inconsistent with the current public include path | Prefer header-only `constexpr` for this small helper, or convert to one non-`constexpr` compiled definition; do not keep both |
| **Warning** | `CMakeLists.txt:15–21` | `vlm_planning_core` is an INTERFACE target; `src/units.cpp` is not compiled into any target | Decide whether the library is header-only (then remove/ignore the duplicate implementation) or compiled STATIC |
| **Improvement** | `CMakeLists.txt:8,12` | `CMAKE_CXX_EXTENSIONS OFF` is set twice | Delete the duplicate setting when cleaning CMake |
| **Improvement** | `CMakeLists.txt:14,33,44` | Legacy `vmp` naming persists in comments | Use `vlm_planning` consistently |

No code was modified by creating these documentation files. These findings are actionable but not evidence that the local checkout is currently broken. The user reported locally passing tests.

## What is implemented versus planned?

**Present in GitHub source:** a CMake C++20 scaffold, an INTERFACE core target, unit conversion declarations/definitions in conflicting locations, and documentation root README.

**Local-only / not yet inspected in connected repo:** `tests/vlm_planning_tests.cpp`, `tests/p20_test_functions.inc`, successful `SmokeCpp20` runner, and any newer unit test changes.

**Planned, not implemented:** C++ vehicle state and bicycle dynamics, trajectory candidates/collision checker/safety layer/controller, CARLA adapter, simulator install, VLM model/adapter, benchmarks, research results.

## Build invariant

A new engineer should eventually be able to clone `main` and execute:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

As of the audited snapshot, this invariant is **not satisfied** for `BUILD_TESTING=ON` because test files are absent. Do not claim an automated CI or clean-clone build passed until new evidence is recorded.
