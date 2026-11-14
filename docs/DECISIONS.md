# Architecture Decision Log

> **CURRENT STATUS (2026-11-14):** This document retains historical P2/Nov 2 material. The active feature branch is `feature/transfuser-shadow-inference`, and the current lesson is **P15.B.1A — standalone PySide6 four-panel dashboard** (not implemented). Live TransFuser-K1 shadow inference, aligned front RGB capture and Qwen one-shot/replay already exist. Read [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md) for current implementation, clear/blocked results, LiDAR/Qt plan and limitations. Do not treat old "no VLM" statements or old "P2.4 next" instructions below as the current state.


Updated: **2026-11-02**. Decisions reflect an evolving research prototype; record trade-offs and distinguish implemented systems from planned ones.

## ADR-001 — Separate project (accepted)

`thickhoctin/vlm_guided_motion_planning` remains separate from `material_aware_embodied_ai`. Audit reusable modules; do not duplicate definitions or modify the original repo without permission.

## ADR-002 — CARLA 0.9.16 Windows + WSL2 (accepted, now demonstrated)

Use the Windows packaged UE4 simulator and WSL2 Python/C++ bridge. Low rendering quality is preferred for 8 GB GPU. Town01_Opt, Tesla Model 3 and synchronous 0.05-s stepping work locally; full sensor/latency benchmarks remain future work. CommonRoad/FRENETIX/SUMO are optional later tools.

## ADR-003 — Classical C++ core controls physical constraints (accepted)

Kinematic bicycle dynamics, sampling, scoring, feasibility, and control live in independent C++20 components. Future VLM proposals advise maneuvers only; they cannot override independent physical constraints. Do not mistake a scoring function for learned decision intelligence.

## ADR-004 — CARLA and ML adapters stay outside core (accepted)

Core builds without CARLA/PyTorch/ONNX. CARLA adapter owns coordinate conversion and C ABI. Python simulator script provides observations and actuator calls.

## ADR-005 — Naming consistency (accepted)

Use `vlm_guided_motion_planning` for repository, `vlm_planning` for C++ namespace/header/targets.

## ADR-006 — CTest registry and developer-local tests (accepted)

Named `TestCase` runner, milestone `.inc` files, CTest entries; developer requests `tests/*` remain local-only. This limits remote CI reproducibility. Latest developer output reports **195/195 passing tests locally**; do not call it remote CI.

## ADR-007 — Reuse before adding files/types (accepted)

Inspect existing headers, source functions and CMake before suggesting duplicate types/files. Prefer minimal changes to tested modules.

## ADR-008 — Experiment before claims (accepted)

Quantify CTE, stopping, steering variation, fallback and failures. Single CARLA traces are preliminary evidence, not generalized autonomous-driving validation.

## ADR-009 — Documentation cadence (updated)

Documentation is updated on explicit developer request or agreed milestones, rather than changed automatically every lesson. Keep `PROGRESS.md`, `PROJECT_STATE.md` and `SESSION_HANDOFF.md` consistent when doing so.

## ADR-010 — Keep tests off production GitHub (accepted)

User instruction: do not commit local `tests/` folder. Clean-clone production builds use `-DBUILD_TESTING=OFF` until policy changes. Preserve raw logs locally.

## ADR-011 — Separate controller authority modes (accepted and demonstrated)

Mode 0: Pure Pursuit baseline; mode 1: parallel shadow planner without actuation; mode 2: guarded planner steering only. Baseline longitudinal controller continues to govern speed and braking. This enables comparative experiments and a fallback.

## ADR-012 — Hard steering-rate + soft steering-change scoring (accepted, locally demonstrated)

Hard rate limiting uses observed steering and a bound in rad/s. Soft cost penalizes candidate steering changes relative to measured steering; default zero preserves earlier scoring behavior. Developer's latest CARLA run at smoothness weight 20.0 achieved RMS steering command step 0.00251 rad versus 0.00401 rad without penalty. These are one-off measurements, not proof of general superiority; newest scoring code must still be checked in remote main.

## ADR-013 — Longitudinal authority gated, never direct by default (planned)

P2.3D.4A will design a separate opt-in control mode. Enforce stopping-speed envelope and independent guards, validate CARLA Ackermann speed setpoint/acceleration mapping and physical response, and preserve baseline fallback. Planner-selected positive acceleration at zero requested speed must not be actuated.

## ADR-014 — Demo-first P2.4–P2.7 sprint; P2.3 freeze (accepted 2026-11-02)

The user needs a demonstrable end-to-end VLM-guided CARLA research prototype and interview narrative by **November 15, 2026**, not an open-ended production-quality controller. Freeze P2.3 as *MVP baseline usable; full scenarios incomplete*. Defer P2.3D.4A, broad obstacle avoidance, PID refinement and comprehensive dynamic-agent validation unless a narrowly demonstrated defect blocks safe simulated execution. Start P2.4.1 with genuine RGB observations, pretrained VLM and validated `KEEP_LANE`/`STOP` proposals. VLM text never directly controls steering or acceleration. A physical visible obstacle, conservative guard, logs and explicit inference timing/fallback are mandatory for the proposed demo. Sequential/checkpoint inference is acceptable if labeled as such. P2.5 learning, P2.6 evaluation and P2.7 portfolio are covered at MVP/interview depth rather than represented as completed research-grade phases. Detailed acceptance gates and a fallback ladder: [MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md).
