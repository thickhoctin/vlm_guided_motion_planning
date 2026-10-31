# Progress and Evidence Log

Updated **2026-10-31**. **Current stage: P2.3D.3C demonstrated locally; next: P2.3D.4A — guarded longitudinal control.** Do not conflate P2.3 driving integration with the planned P2.4 VLM stage.

## Milestones

| Milestone | Status | Evidence and qualification |
| --- | --- | --- |
| P2.0 — C++20, CMake, frames, CARLA setup | Completed for development prototype | CARLA 0.9.16 launches/connects; local C++ builds and tests; original units issue now historical, re-audit if needed |
| P2.1 — Vehicle dynamics | Completed locally | Bicycle Euler/midpoint and limits with named CTest cases |
| P2.2 — Classical candidate planner and safety primitives | Completed for prototype | Candidate simulation, scoring, circle checks, corridor filtering, braking fallback evaluation; no production-safety claim |
| P2.3 — CARLA integration | In progress | Real CARLA simulation uses scripted 14-waypoint reference and C++ bridge |
| P2.3D.1 — Shadow planning | Demonstrated | Planner evaluates nine candidates but baseline drives |
| P2.3D.2A/2B — Route corridor and planner integration | Completed locally | Corridor-constrained feasibility + tests and CARLA logs |
| P2.3D.2C — Stop-response compensation | Completed locally | 182/182 tests at that checkpoint; logged near-stop error −0.10 m in one CARLA run |
| P2.3D.3A — Guarded steering arbitration | Completed locally | 188/188 tests; mode-2 steering applied, Pure Pursuit fallback near route end |
| P2.3D.3B — Steering-rate validation and metrics | Completed locally | 192/192 tests; baseline-vs-planner rate-limited CARLA runs |
| P2.3D.3C — Smoothness-aware scoring | **Completed locally** | **195/195 tests**; mode-2 with steering-change weight 20.0, measured steering metrics |
| P2.3D.4A — Longitudinal control | **Next; not yet implemented** | Need API/actuator semantics, no-acceleration-at-stop guard, tests, safe fallback |
| P2.4 — VLM behavior proposals | Not started | No live VLM or learned driving decisions |
| P2.5–P2.7 — Learned trajectories, rigorous benchmarking, portfolio | Future | Protocols exist, not completed |

## Recorded CARLA comparison (single runs)

| Measurement | Mode 0, rate-limited | Mode 2, rate-limited | Mode 2 + steering-change cost |
| --- | ---: | ---: | ---: |
| CTE RMSE (m) | 0.141 | 0.141 | **0.137** |
| Max |CTE| (m) | 0.263 | 0.263 | 0.263 |
| RMS per-step steering command difference (rad) | 0.00360 | 0.00401 | **0.00251** |
| Maximum per-step steering command difference (rad) | 0.02289 | 0.02169 | **0.01267** |
| Max physical wheel-angle step (rad) | 0.01990 | 0.01989 | **0.01267** |
| Recorded stop error relative to 5 m buffer (m) | −0.43 | +0.03 | −0.30 |
| Planner steering accepted | 0/237 | 179/227 | 180/232 |
| Controller-source switches | 0 | 1 | 1 |

- The smoothness-cost experiment reduced mode-2 RMS steering change by ~37% relative to mode 2 without that penalty **in one run**. Do not extrapolate a general performance improvement.
- The recorded stop event uses speed ≤0.15 m/s; it is not always the final fully stationary pose. Physical deceleration behavior near the endpoint needs inspection.
- CARLA inputs use scripted map waypoints and simulator state, not camera-based perception. No dynamic obstacles were provided to planner.
- Local tests are deliberately excluded from GitHub; these numbers are developer-provided logs, **not GitHub CI results**.

## Immediate task

P2.3D.4A: design bounded planner longitudinal assistance, retain the baseline stop-speed envelope, reject positive acceleration at a zero speed target, and inspect CARLA Ackermann command vs observed vehicle response. Prefer a **separate, opt-in experimental mode** with deterministic unit/bridge tests before any new CARLA run.

No docs refresh is required every session unless the developer asks.
