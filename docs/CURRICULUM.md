# Curriculum — VLM-Guided Autonomous Motion Planning

Updated: **2026-11-02**. **Active target: demo-first P2.4–P2.7 MVP by November 15, 2026** using the current CARLA 0.9.16 + C++20 baseline. Full original research curriculum is preserved; advanced engineering is deferred, not falsely marked complete. See [MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md).

## Teaching contract

For new lessons: concept and why → numerical worked example → relevant C++20 constructs → targeted changes to existing files → locally runnable TestCase tests, registry entries and CMake keywords → developer implementation → review and CARLA evidence. Never treat a plan as implemented, or fabricated tests as passed. Check existing types, functions, and repo source before adding duplicates.

## Current status

- **P2.0/P2.1/P2.2**: C++ foundations, bicycle dynamics, sampled trajectory planning and safety primitives implemented for research prototype (local developer reports passing tests).
- **P2.3**: CARLA driving integration in progress. P2.3D.1 shadow planner, P2.3D.2 corridor + stopping, P2.3D.3A steering arbitration, P2.3D.3B rate limiting and P2.3D.3C smoothness scoring have been demonstrated.
- **Latest local evidence:** 195/195 CTest reported on October 31 for an earlier milestone. On November 2 the developer reports passing tests for the newer **virtual-obstacle stop-risk shadow** run (current count not in the uploaded log): warning **1.70 s** before planner stop request, CTE RMSE **0.143 m**, stable stop true. The run also reports **6 severe acceleration** and **9 throttle-at-zero-target** ticks; none of these results prove safe avoidance.
- **Next active lesson: P2.4.1 — CARLA RGB image → genuine pretrained VLM inference → validated `KEEP_LANE` / `STOP` output.** P2.3D.4A and other nonblocking CARLA control refinements are deferred.
- **P2.4–P2.7 are scheduled as an MVP learning/demo sprint** with honest reduced-depth P2.5/P2.6 work. No VLM or VLA has been implemented yet.

## November 2 sprint override — demo-first, not a new phase

**Scope:** see [MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md) for dated deliverables, acceptance gates and fallback paths. On November 2, **freeze P2.3 at 'baseline sufficient for MVP'**, move to P2.4 immediately and aim to finish a truthful end-to-end demo and interview portfolio by **November 15**. Do not invent more numbered P2.3D lessons for this sprint. Track deferred work separately. Full P2.3 dynamic avoidance and research-level P2.5–P2.7 remain future extensions, not erased.

**MVP exit gates:** real CARLA RGB inputs; genuine VLM predictions; validated maneuver output/fallback; observable controller behavior for clear and visibly blocked roads; logged evidence; conceptual VLA/learning exercise; small comparison; 2–3 minute demo and interview discussion. Sequential/paused inference is acceptable if clearly labeled. **No unvalidated text-to-actuator controls.**

## P2.0 — Repository foundations (prototype completed)

C++20 build; independent core; named CTest locally; SI units; coordinate frames (CARLA handedness vs right-handed planner); CARLA Windows server / WSL2 Linux client. Test source intentionally stays local and is not reproducible in a fresh production GitHub clone. Production-only build: `-DBUILD_TESTING=OFF`.

## P2.1 — Kinematic bicycle dynamics (prototype completed)

State and control representation; Euler/midpoint integration; stationary/straight/turn/brake dynamics; wheelbase, speed, acceleration, steering and steering-rate bounds; numerical invariants and tests. This is a simplified model, not a calibrated Tesla physics model.

## P2.2 — Classical C++ planning (prototype completed)

3×3 steering/acceleration sampling, ten-step prediction horizon, terminal position/speed scoring, steering-effort and steering-change costs, circle-obstacle collision support, centerline corridor filtering and braking fallback evaluation. Current CARLA runner **does not feed real detected obstacles** to planner.

## P2.3 — CARLA execution, control and scenario tests (in progress)

| Substep | Status / next gate |
| --- | --- |
| D.1 Shadow planning | Demonstrated: planner runs without actuation |
| D.2 Route corridor + stopping | Demonstrated on scripted route; response compensation improved a stop event |
| D.3A Steering authority arbitration | Demonstrated: opt-in mode 2 |
| D.3B Hard steering rate + logging | Demonstrated: 0.4 rad/s constraint and physical wheel metrics |
| D.3C Soft steering smoothness cost | **Locally complete:** 195 passing tests and CARLA run |
| D.4A Longitudinal arbitration | **Deferred after MVP:** do not grant planner braking authority until explicit stop guard and tests |
| D.4B Actuator-response evaluation | Future: compare commanded and measured acceleration, stop accuracy, stable fallback |
| D.5 More complex scenarios | Future: curves, dynamic obstacles, yields/intersections, repeatable benchmarks |

## P2.4 — VLM-guided behavior proposals (next MVP priority; not implemented yet)

Learn multimodal transformers and prompting, integrate a pretrained VLM with camera frames, produce bounded/typed maneuvers with validity timestamps, and pass validated proposals to C++ planning and safety layers. The VLM advises maneuvers; it cannot override hard safety constraints. Separate camera-only conditions from oracle simulator state.

## P2.5 — Learned trajectory generation (future)

Imitation learning and waypoint/action sequence prediction, appropriate data splits, waypoint ADE/FDE only where valid. Compare against classical planner without promising large-model training on an 8 GB GPU.

## P2.6 — Reproducible experiments (future)

Matched scenarios and seeds, collision/off-road/route completion rates, cross-track RMSE, stop error, steering/acceleration/jerk, controller switches, feasibility, fallback frequency, measured planning/inference latency, P50/P95 and reproducible logs.

## P2.7 — Portfolio and technical interview preparation (future)

Readable project story and architecture, benchmark evidence, bounded claims, recorded demonstration, interview questions on frames/dynamics/control/optimization/safety, and a reproducible public-facing artifact if the developer chooses.

## Evidence rules

195 CTest results and CARLA metrics are developer-provided **local** evidence. Tests are intentionally excluded from the private GitHub repo. Do not represent locally implemented features as pushed until inspected, or one CARLA run as generalized safe autonomous driving.
