# Project State — GitHub and Local Evidence

Updated: **2026-10-31**. Repository `thickhoctin/vlm_guided_motion_planning`, private, branch `main`.

## Source provenance

- GitHub source snapshot inspected **before this documentation update**: `2c27ac2782c8479210fcfd68c340879e5ff85a1f` (2026-10-31; message: `add stop with respone`).
- WSL2 checkout reported at `~/cpp_projects/vlm_guided_motion_planning`; Windows packaged **CARLA 0.9.16**, WSL2 Ubuntu 24.04 / Conda `carla-vlm`, Tesla Model 3 on `Town01_Opt`.
- User's local branch is **ahead of that inspected GitHub source in at least some lessons**: the 195-test result and most recent smoothness-aware steering CARLA run are confirmed by shared local output, **not verified as pushed code**. Do not silently equate local code with main.
- **No repository source files were changed by the 2026-10-31 docs refresh.**

## Implemented components present in GitHub

| File / subsystem | Implementation |
| --- | --- |
| `src/bicycle_model.cpp` | Euler / midpoint kinematic bicycle steps, speed/steering/acceleration and steering-rate validation |
| `src/control_sampling.cpp`, `src/candidate_trajectories.cpp` | 3×3 discrete candidate controls and trajectory simulation |
| `src/collision_check.cpp` | Circle collision and reference-route corridor feasibility checks |
| `src/trajectory_scoring.cpp`, `src/planner.cpp` | Weighted terminal-cost selection, feasibility filtering, braking fallback evaluation |
| `src/pure_pursuit.cpp`, `src/trajectory_tracking.cpp` | Pure Pursuit, lookahead, path metrics, speed controller and stop approach profile |
| `src/carla_adapter.cpp`, `src/carla_bridge.cpp` | CARLA/world-to-planner conversion, C ABI, Ackermann commands, shadow and guarded steering modes |
| `scripts/drive_carla_cpp.py` | CARLA startup/connection, route spawning, vehicle actuation, logging and stop reporting |

Local P2.3D.3C extends scoring with a measured-steering change penalty. **Verify that extension is pushed before claiming it is present in GitHub main.**

## Verified local outcomes (developer logs)

- **195/195 CTest passed locally** (2026-10-31). Test sources under `/tests/*` are intentionally ignored and unavailable in the GitHub repository.
- Mode 0 with steering-rate `0.4 rad/s`: CTE RMSE `0.141 m`; max command step `0.02289 rad`; RMS command step `0.00360 rad`; reported near-stop error `−0.43 m`.
- Mode 2 before steering-change cost: CTE RMSE `0.141 m`; RMS command step `0.00401 rad`; reported stop error `+0.03 m`; planner steering applied `179/227` steps.
- Mode 2 with steering-change cost `20.0`: CTE RMSE `0.137 m`; max command step `0.01267 rad`; RMS command step `0.00251 rad`; max physical wheel step `0.01267 rad`; near-stop error `−0.30 m`; planner steering applied `180/232` steps.
- These are **single scenario runs**, not repeats/held-out results; the C++ planner retains only **steering** actuation authority in mode 2.

## Open engineering risks and next work

1. **P2.3D.4A:** the planner sometimes proposes positive acceleration while the classical target speed is zero near a stopping point. Define longitudinal acceptance criteria and avoid direct application without independent checks.
2. CARLA's Ackermann `speed` is a setpoint; clarify and test how `acceleration` affects the simulated actuator. Do not treat the bicycle-model acceleration as measured CARLA acceleration.
3. Current plan horizon is 10 × 0.05 s = **0.5 s** and current candidate set is nine discrete constant-control variants. Neither is a comprehensive obstacle-avoidance solution.
4. Route corridor uses center-distance approximation; dynamic obstacle perception is not connected (CARLA planner currently receives an empty obstacle set).
5. Implement per-step forward-speed / actual-acceleration diagnostics, final stationary stopping measurement, repeated runs, latency profiling, curves and failure scenarios.
6. No VLM/camera-to-reasoning/behavior proposal integration has been demonstrated.

## Build and tests

In the WSL checkout **with the locally retained test files**:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

From a clean production clone without test files:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=OFF
cmake --build build -j2
```

The 195-test result is user-provided local evidence, not a remotely reproducible CI claim.
