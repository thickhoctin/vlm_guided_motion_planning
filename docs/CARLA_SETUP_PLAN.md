# CARLA 0.9.16 — Working Setup and Remaining Acceptance Checks

> **CURRENT STATUS (2026-11-14):** This document retains historical P2/Nov 2 material. The active feature branch is `feature/transfuser-shadow-inference`, and the current lesson is **P15.B.1A — standalone PySide6 four-panel dashboard** (not implemented). Live TransFuser-K1 shadow inference, aligned front RGB capture and Qwen one-shot/replay already exist. Read [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md) for current implementation, clear/blocked results, LiDAR/Qt plan and limitations. Do not treat old "no VLM" statements or old "P2.4 next" instructions below as the current state.


Updated: **2026-10-31**. **CARLA server/client connection and closed-loop C++ control have been demonstrated.** This file originally described a not-yet-installed simulator; installation is no longer pending.

## Environment (developer-reported)

- Packaged Windows **CARLA 0.9.16** server (Unreal Engine 4), typically launched at low graphics quality; simulator executable path provided to WSL through `CARLA_EXE`.
- WSL2 Ubuntu 24.04, Conda `carla-vlm`, Python CARLA client, C++20/CMake project at `~/cpp_projects/vlm_guided_motion_planning`.
- NVIDIA RTX 3070 Ti (8 GB). Prior low-quality settings reduced GPU memory pressure; do not assert universal performance.
- CARLA `Town01_Opt`, Tesla Model 3, synchronous ticks at `dt=0.05s`, map-derived ~14-waypoint route; CARLA spectator follows vehicle.
- Python driver: `scripts/drive_carla_cpp.py`, C++ shared bridge `build/libvlm_carla_bridge.so`.

## Commands

Set `CARLA_EXE` once in your WSL shell profile (`~/.bashrc`), using the exact path to `CarlaUE4.exe` on the mounted Windows drive; do not hard-code a presumed location. The script can also connect to an already running server via `CARLA_HOST`.

```bash
cd ~/cpp_projects/vlm_guided_motion_planning
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j2
ctest --test-dir build --output-on-failure
python -u scripts/drive_carla_cpp.py 2>&1 | tee outputs/carla/latest.log
```

The full CTest command requires the locally retained `tests/*` files; a clean GitHub clone must use `-DBUILD_TESTING=OFF` to configure production code.

## Acceptance status

- [x] CARLA Windows packaged server launches and Linux client connects, or attaches to existing server.
- [x] Synchronous world stepping and Tesla spawn/controller integration demonstrated.
- [x] Python-to-C++ shared bridge drives a map-derived waypoint route with logged CTE and stopping profile.
- [x] Control modes 0 (baseline), 1 (shadow), 2 (guarded planner steering) demonstrated by local developer logs.
- [x] Rate-limit and steering-smoothness experiments performed on the initial short route.
- [ ] Document exact CARLA wheel/client package hashes and full environment manifest in a reproducible run.
- [ ] Verify timestamped front RGB camera capture **for this repository**; prior visual spectator camera is not a verified perception feed.
- [ ] Record actual acceleration/wheel feedback at every tick, settling time and accurate final stopping pose.
- [ ] Add curved-road, obstacle, junction, vehicle-actor and sensor-frame experiments.
- [ ] Measure planning step wall-time and runtime stability.

## Known limitations

The spectator is a visualization camera, not a VLM-ready input. CARLA's vehicle dynamics differ from the simplified bicycle model. The current planner receives an empty obstacle set and cannot claim real-time object detection or collision avoidance. Independent VLM reasoning and controlled longitudinal actuation are future work.
