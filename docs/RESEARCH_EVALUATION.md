# Research Evaluation — Early Evidence and Future Protocol

> **CURRENT STATUS (2026-11-14):** This document retains historical P2/Nov 2 material. The active feature branch is `feature/transfuser-shadow-inference`, and the current lesson is **P15.B.1A — standalone PySide6 four-panel dashboard** (not implemented). Live TransFuser-K1 shadow inference, aligned front RGB capture and Qwen one-shot/replay already exist. Read [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md) for current implementation, clear/blocked results, LiDAR/Qt plan and limitations. Do not treat old "no VLM" statements or old "P2.4 next" instructions below as the current state.


Updated: **2026-11-02**. The current system is a **sampled classical C++ planner**, not a VLM reasoning system. Early CARLA drive traces exist; no scientific multi-scenario study or VLM benchmark has yet been completed.

## November 2–15 MVP evaluation override

See [MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md). Before any large study, first show **real image → real pretrained VLM → validated `KEEP_LANE` / `STOP` → CARLA behavior**, comparing clear and visibly blocked routes. Save input image, model prompt/response, parsed action, rejection/fallback reason, sim commands, trajectory/stop outcome and measured inference latency. Aim for three repeats per scenario if time permits; never treat these as statistical proof or claim real-time operation if frames were captured and processed sequentially. **November 2 virtual-obstacle stop-risk log:** 1.70 s lead between BRAKE_REQUIRED and STOP_REQUESTED, stable stop, `AVOID=0`, no planner steering in that shadow run; six severe acceleration and nine unexpected throttle events remain. The test count for this latest run is not in the log. Full dynamic scenarios, learned waypoint benchmarks and broad ablations stay deferred.

## Research questions

1. Does constrained candidate planning improve CARLA closed-loop behavior compared with Pure Pursuit + classical speed control?
2. Do hard steering-rate limits and soft steering-change costs improve stability without degrading tracking and stopping?
3. **Future:** does validated VLM guidance improve semantic maneuver choices compared with equally informed non-ML baselines?

## Available modes and baselines

| Mode | Description |
| --- | --- |
| B0 / control mode 0 | Pure Pursuit lateral + classical longitudinal controller |
| B1-shadow / control mode 1 | B0 actuates while C++ planner logs choices, no planner authority |
| B1-steer / control mode 2 | Candidate planner can command steering after guarded arbitration, classical speed/stop retained |
| B1-full | Planned: guarded longitudinal planner authority, **not implemented** |
| B2 | Planned: B1 + validated VLM-generated high-level maneuver proposal, **not implemented** |
| B3 | Planned: learned waypoint/action predictor + feasibility checking |

## Measured early CARLA runs (each one scenario)

| Metric | Mode 0 + rate limit | Mode 2 + rate limit | Mode 2 + rate + smoothness cost |
| --- | ---: | ---: | ---: |
| CTE RMSE (m) | 0.141 | 0.141 | **0.137** |
| Max abs CTE (m) | 0.263 | 0.263 | 0.263 |
| Maximum commanded steering step (rad) | 0.02289 | 0.02169 | **0.01267** |
| RMS commanded steering step (rad) | 0.00360 | 0.00401 | **0.00251** |
| Maximum physical wheel step (rad) | 0.01990 | 0.01989 | **0.01267** |
| Max command/feedback deviation (rad) | 0.02000 | 0.02000 | 0.01000 |
| Recorded stop error relative to 5-m buffer (m) | −0.43 | +0.03 | −0.30 |
| Controlled stop reported | Yes | Yes | Yes |
| Planner-assisted steering requests | 0/237 | 179/227 | 180/232 |
| Controller-source switches | 0 | 1 | 1 |

One comparison yields approximately **37% lower RMS steering command change** for smoothness-aware mode 2 versus earlier mode 2. It is *not* proof of robust improvement; initial acceleration transients, discrete candidate selection and simulator variation may affect results.

The stop event is reported at a speed threshold up to **0.15 m/s**, so report it as *near-stop* until post-settle final pose is measured.

## Required upcoming diagnostics

- Sample ego forward speed before/after each CARLA physics step; compute `a_measured ≈ (v_next−v_prev)/dt`. This is measured acceleration, not command acceleration; check finite values and interpretation around zero speed.
- Log baseline speed target, planner target/control, selected control source, rejection reason and braking fallback; distinguish a zero-speed setpoint from a positive planner acceleration candidate.
- Verify Ackermann `speed` setpoint and `acceleration` semantics for CARLA 0.9.16 before enabling planner-driven longitudinal commands.
- Measure actuator lag, near-stop deceleration spikes and stable final pose at zero speed.
- Repeat identical route/scenario configurations with controlled initialization and seeds. Compare failures, not only averages.
- Future: P50/P95 C++ planning latency, obstacle constraint violations, off-road rate, route completion, collisions, comfort/jerk and confidence intervals.

## Experimental rigor and safety scope

Use the same route geometry, vehicle model, driving speed, sampling cadence, stopping profile, weather, seeds and spawn location when comparing controllers. Keep raw logs and commit/config hashes. For a later VLM: compare oracle CARLA observations separately from camera-only inputs; evaluate schema failures, staleness and fallback. Simulator tests cannot certify real-world collision avoidance or safe deployment.
