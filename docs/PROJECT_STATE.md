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

No `tests/` files are tracked. **This is the developer's explicit production-repository policy**, not a request to upload them. Local CTest results cannot be reproduced from a clean GitHub checkout without the separately retained test files.

## Verified source issues (line numbers are from GitHub at the SHA above)

| Severity | Location | Root cause and consequence | Recommended next action |
| --- | --- | --- | --- |
| **Accepted policy** | `.gitignore:91–92` (`/tests/*`) | New test files are ignored as intended, so they remain local | Respect local-only tests; note the loss of remote CI test reproducibility |
| **Known build limitation** | `CMakeLists.txt:35` | The test executable refers to intentionally untracked files | Configure clean production checkouts with `-DBUILD_TESTING=OFF`; run CTest locally with local files present |
| **Bug (updated main)** | `include/vlm_planning/common/units.h:6–8` | At GitHub `02aa835`, the header declares `constexpr kmhToMps` without providing its definition; callers cannot rely on the definition being available | Choose one implementation strategy and test it locally; avoid duplicating this function |
| **Warning** | `src/units.cpp:1–6` | The function definition lives in a separate `.cpp` that the INTERFACE-only target does not compile; it also includes `"units.h"` rather than the public include path | Prefer one header-only `constexpr` definition, or switch to a compiled target with a non-`constexpr` header declaration |
| **Warning** | `CMakeLists.txt:15–21` | `vlm_planning_core` is an INTERFACE target; `src/units.cpp` is not compiled into any target | Decide whether the library is header-only (then remove/ignore the duplicate implementation) or compiled STATIC |
| **Improvement** | `CMakeLists.txt:8,12` | `CMAKE_CXX_EXTENSIONS OFF` is set twice | Delete the duplicate setting when cleaning CMake |
| **Improvement** | `CMakeLists.txt:14,33,44` | Legacy `vmp` naming persists in comments | Use `vlm_planning` consistently |

No code was modified by creating these documentation files. These findings are actionable but not evidence that the local checkout is currently broken. The user reported locally passing tests.

## What is implemented versus planned?

**Present in GitHub source:** a CMake C++20 scaffold, an INTERFACE core target, a `constexpr` units declaration and a separate uncompiled source definition, and the root README. The newest inspected source commit is `02aa835` (2026-10-26).

**Intentionally local-only / not inspected in connected repo:** `tests/vlm_planning_tests.cpp`, `tests/p20_test_functions.inc`, successful `SmokeCpp20` runner, and any newer unit test changes.

**Planned, not implemented:** C++ vehicle state and bicycle dynamics, trajectory candidates/collision checker/safety layer/controller, CARLA adapter, simulator install, VLM model/adapter, benchmarks, research results.

## Build invariant

For the **production-only** source tree, use:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=OFF
cmake --build build -j2
```

The local named CTest suite is intentionally maintained outside GitHub and can only be executed in the developer's WSL checkout containing its private test files. No remote CI pass is claimed. This separation limits reproducibility, and may be reconsidered only if the developer asks.
