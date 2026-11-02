# Progress and Evidence Log

Updated **2026-11-02**. **Current stage: freeze P2.3 as an MVP baseline and START P2.4 VLM integration**. See [MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md) (demo target November 15). Historical P2.3D details remain for evidence, not as a mandatory prerequisite to P2.4.

## Milestones

| Milestone | Status | Evidence and qualification |
| --- | --- | --- |
| P2.0 — C++20, CMake, frames, CARLA setup | Completed for development prototype | CARLA 0.9.16 launches/connects; local C++ builds and tests; original units issue now historical, re-audit if needed |
| P2.1 — Vehicle dynamics | Completed locally | Bicycle Euler/midpoint and limits with named CTest cases |
| P2.2 — Classical candidate planner and safety primitives | Completed for prototype | Candidate simulation, scoring, circle checks, corridor filtering, braking fallback evaluation; no production-safety claim |
| P2.3 — CARLA integration | **MVP baseline usable; full phase incomplete** | Real CARLA simulation uses scripted 14-waypoint reference and C++ bridge; complex scenarios deferred |
| P2.3D.1 — Shadow planning | Demonstrated | Planner evaluates nine candidates but baseline drives |
| P2.3D.2A/2B — Route corridor and planner integration | Completed locally | Corridor-constrained feasibility + tests and CARLA logs |
| P2.3D.2C — Stop-response compensation | Completed locally | 182/182 tests at that checkpoint; logged near-stop error −0.10 m in one CARLA run |
| P2.3D.3A — Guarded steering arbitration | Completed locally | 188/188 tests; mode-2 steering applied, Pure Pursuit fallback near route end |
| P2.3D.3B — Steering-rate validation and metrics | Completed locally | 192/192 tests; baseline-vs-planner rate-limited CARLA runs |
| P2.3D.3C — Smoothness-aware scoring | **Completed locally** | **195/195 tests**; mode-2 with steering-change weight 20.0, measured steering metrics |
| P2.3D.4A — Longitudinal control | **Deferred; not implemented** | Not a blocker for P2.4 MVP; no unguarded planner acceleration at zero-speed target |
| P2.3 stop-risk shadow (local, Nov 2) | **Experiment demonstrated, not obstacle avoidance** | Virtual obstacle: 1.70 s early braking-risk warning, stable stop, no AVOID decisions; 6 severe acceleration and 9 throttle-at-zero events; local tests reported passing with count unverified in log |
| **P2.4 — VLM behavior proposals** | **Next; not implemented yet** | Real RGB → pretrained VLM → typed `KEEP_LANE` / `STOP` → controlled behavior |
| P2.5–P2.7 — VLA learning, limited evaluation, portfolio | **Planned for Nov 9–15 MVP depth** | Full learned-trajectory implementation and research-grade benchmarks may remain deferred |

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

## New local evidence — November 2 stop-risk shadow

User-supplied `p23d5c2_stop_risk_shadow.log` shows `BRAKE_REQUIRED` at step 92, planner stop requested at step 126 (**1.70 s lead**), `CTE RMSE=0.143 m`, 20 stable stop ticks, `AVOID=0`, planner steering `0/235`, six severe acceleration ticks, and nine throttle events with target speed zero. The obstacle was **virtual** and the experiment was shadow-only: no actual visual obstacle avoidance or VLM guidance occurred. User reports all tests pass, but no updated test count is in this log. These observations do not establish generalized safe stopping.

## Immediate task — P2.4.1 (November 2 onward)

Preserve the existing CARLA/C++ code and move to **real CARLA RGB capture → genuine pretrained VLM inference → typed `KEEP_LANE` / `STOP`**. First demonstrate real image predictions, then a minimal validated link to existing speed/stop behavior, maintaining a deterministic fallback and avoiding direct VLM steering/acceleration. Two-scenario MVP due **November 8**; P2.7 demo target **November 15**. Record open controller issues as deferred unless they block safe simulator operation.

No docs refresh is required every session unless the developer asks.
