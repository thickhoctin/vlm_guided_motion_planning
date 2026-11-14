# Architecture — Implemented Classical Planner and Planned VLM Layer

> **CURRENT STATUS (2026-11-14):** This document retains historical P2/Nov 2 material. The active feature branch is `feature/transfuser-shadow-inference`, and the current lesson is **P15.B.1A — standalone PySide6 four-panel dashboard** (not implemented). Live TransFuser-K1 shadow inference, aligned front RGB capture and Qwen one-shot/replay already exist. Read [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md) for current implementation, clear/blocked results, LiDAR/Qt plan and limitations. Do not treat old "no VLM" statements or old "P2.4 next" instructions below as the current state.


Updated: **2026-11-02**. This is a **C++20 classical motion-planning research prototype** running against CARLA 0.9.16. The VLM-guided behavior layer is not implemented yet.

## Current working CARLA architecture

```text
CARLA simulator state + map-derived 14-waypoint route
                       |
                Python ctypes bridge
                       |
            C++ CARLA adapter (frame conversion)
                       |
              BicycleState / reference path
                       |
        +--------------+--------------------+
        |                                   |
  Pure Pursuit lateral                  C++ sampled planner
  + classical speed/stop              3 steering × 3 accel
        |                              10 × 0.05-s prediction
        |                                   |
        |                            bicycle dynamics
        |                                   |
        |                          feasibility / corridor
        |                                   |
        |                          weighted score + smoothness
        |                                   |
        +---------------+-------------------+
                        |
                  Control arbiter
   0: baseline | 1: shadow | 2: guarded planner steering
                        |
          CARLA Ackermann speed / acceleration / steer
                        |
                    CARLA Tesla
```

- **Mode 0:** Pure Pursuit steers and a classical longitudinal controller follows a speed/stopping profile.
- **Mode 1:** planner proposes trajectories and logs them; baseline controller alone actuates.
- **Mode 2:** feasibility-gated planner steering may replace baseline steering when far from a stop and within deviation/steering-change gates; **speed and acceleration still come from the baseline controller**.
- Future **longitudinal planner assistance** will require separate authority and stopping guards. Not yet integrated.
- The 0.75-m corridor bound checks predicted **vehicle centerpoints** against the reference polyline; it is not a full drivable-area footprint check.

## Implemented source boundaries

- `dynamics/bicycle_model.h` and `src/bicycle_model.cpp`: bicycle dynamics / model limits.
- `planning/{control_sampling,candidate_trajectories,trajectory_scoring,planner}`: control grid, prediction, scoring and selection.
- `safety/collision_check`: point-path corridor and circle collision utilities.
- `control/{pure_pursuit,trajectory_tracking}`: lookahead, lateral steering, metrics, classical speed controller / stop profile.
- `adapters/carla/{carla_adapter,carla_bridge}`: conversion from CARLA conventions, C ABI and Ackermann mapping.
- `scripts/drive_carla_cpp.py`: Python CARLA client, route, observation loop, actuator calls and diagnostics.
- Latest **local** scoring exercise introduces `steering_change_weight` and `steering_reference_rad`. Confirm those changes are in GitHub main before considering them remotely implemented.

## Demo-first VLM layer — active next work (not yet implemented)

**Scope freeze:** P2.3 CARLA route/stop baseline is good enough to advance to VLM integration; advanced avoidance and planner longitudinal takeover are deferred. The November 2–15 plan in [MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md) requires two observable behaviors, `KEEP_LANE` and `STOP`, selected from **real camera observations and a genuine pretrained VLM**. Retain the current controller behind a typed, freshness-checked proposal + deterministic stop guard. A simulated physical obstacle must be visible in RGB; the previous virtual stop-risk obstacle is shadow-only and not a perception input. Sequential/paused inference is permitted if accurately described. No unvalidated VLM text may control actuators.

## Future VLM-guided architecture (not implemented)

```text
camera images + permitted sensed state
   -> vision/scene interpretation
   -> pretrained VLM (Python)
   -> validated BehaviorProposal (keep lane / yield / stop / turn)
   -> classical C++ candidate planning
   -> independent constraints + feasibility guard
   -> control + CARLA
```

The VLM proposes **what maneuver**, while the deterministic planner validates **how to execute**. Never allow semantic guidance to bypass safety checks. `BehaviorProposal`, live image processing, sensor-fusion and model calls are proposed contracts, not currently executed features.

## Frames, units and limitations

- Internal units: meters, seconds, m/s, m/s², radians.
- CARLA uses right-positive steering/yaw convention; adapter converts to the project's left-positive/right-handed planner convention (flip y/yaw/steering sign as required).
- Current short route comes from CARLA map waypoints; it is **not** a perception- or VLM-generated route.
- Bicycle model is an approximation; latency and actuator dynamics are not yet calibrated.
- Circle-obstacle logic exists but CARLA currently passes an **empty obstacle list** to the planner. No dynamic collision avoidance or physical vehicle safety certification.
- CARLA ground truth is allowed for prototype controls, but future camera-only/VLM experiments must separate privileged simulator state from permitted inputs.

## Reuse policy

Reuse existing `vlm_planning` types/functions rather than introduce duplicate definitions. Original `material_aware_embodied_ai` is a separate project; selectively audit any reused transforms/vision modules.
