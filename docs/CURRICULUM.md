# Curriculum — VLM-Guided Autonomous Motion Planning

Version: 2026-10-26. Project target: a credible **3D CARLA + C++20 autonomous-driving research prototype** informed by pretrained vision-language models (VLMs) and benchmarked against non-ML baselines.

## The teaching contract

For every new topic: (1) what/why/when; (2) math and algorithms; (3) worked numerical example; (4) relevant C++20/Python constructs; (5) skeletal code with TODOs, using existing files where possible; (6) runnable tests and exact commands; (7) developer implementation; (8) review with file names and verified/pasted line-number distinction, severity Critical/Bug/Warning/Improvement; (9) progress only on confirmed passing evidence. Do not rewrite working code when a targeted correction suffices.

## P2.0 — Repository foundations, integration readiness

Goal: isolated, testable C++20 foundation with a documented plan for CARLA.

| Checkpoint | Outcome | Current status |
| --- | --- | --- |
| P2.0.1 | Read-only source audit of prior `material_aware_embodied_ai`; reuse decisions | GitHub baseline audited; newer local changes acknowledged |
| P2.0.2A | New repo, C++20 CMake configuration, a compiling smoke test | Local build + smoke CTest reported passed |
| P2.0.2B | Single named-test executable using `.inc` files and CTest registry | Local named test reported passed; test files intentionally local-only |
| P2.0.2C | Units contracts, conversion tests, one authoritative function definition | Verification deferred; current remote implementation not build-linked |
| P2.0.2D | Coordinate frames, handedness, timing, error contracts, interface diagrams | **Current** — teaching started |
| P2.0.3 | CARLA packaged server on Windows, WSL2 client, RGB camera and test tick | Not started |
| P2.0.4 | Warnings/sanitizers, local deterministic tests, and production build instructions | Not started |

Gate: clean **production** build with `-DBUILD_TESTING=OFF`, **local-only** named CTest cases passing when local test sources are present, reviewed unit/frame contracts, and CARLA client/server smoke exercise. Do not claim remote CI tests are reproducible while test sources are intentionally not uploaded.

## P2.1 — Vehicle dynamics

- Kinematic bicycle state: position, heading, longitudinal velocity, acceleration, steering angle.
- Learn wheelbase, slip-angle simplification, steering limits, integration timestep, explicit Euler versus improved integration, and validity assumptions.
- Implement forward stepping with deterministic C++20 tests: stationary, straight, fixed-turn, reverse/signed-speed policy, limits, numerical stability.
- Gate: verified invariants, numerical examples, expected trajectories and convergence checks.

## P2.2 — Classical C++ motion planning and control

- Time-parameterized trajectory states, candidate sampling, horizon and objective functions.
- Braking distance, collision geometry, lane/road boundaries, dynamic feasibility and comfort/jerk.
- Deterministic safety rejection and safe fallback when no candidate is feasible.
- Add a trajectory-following controller (e.g., lateral steering and longitudinal control); a planned trajectory is not automatically a driven trajectory.
- Gate: passing scenario tests and documented safety assumptions, with profiling for planner latency.

## P2.3 — Driving scenarios and 3D simulation

- Repeatable CARLA scenes: lane follow, static obstacle, crossing pedestrian, emergency stop, intersection/yield.
- Synchronous simulation, sensor timestamps, ego tracking, traffic actors, deterministic seeds where supported.
- Separate oracle-state perception for planner debugging from true camera-based experiments.
- Study CommonRoad scenario representation and FRENETIX planner, without assuming that scenarios transfer losslessly between simulators.
- Gate: repeatable runs, controlled ego vehicle executing our trajectory, recorded observations and outcomes.

## P2.4 — VLM-guided reasoning

- Multimodal transformer fundamentals: image tokens, prompts, grounding, uncertainty, structured output.
- Compact pretrained VLMs, quantization and offline-frame experiments appropriate to 8 GB VRAM.
- Design `BehaviorProposal` with a maneuver class, bounded target speed, timestamps and schema checks; reject malformed or stale responses.
- VLM recommends behavior; deterministic C++ planner and independent safety layer decide executable motion.
- Gate: reproducible VLM proposal → validation → planner integration, failures handled, latency measured.

## P2.5 — Learning-based trajectory generation

- Imitation-learning dataset design, expert trajectories, coordinate alignment, sequence horizons.
- Waypoint/action prediction, losses (including ADE/FDE where valid), held-out splits and generalization.
- Compare high-level VLM guidance with a lightweight learned waypoint predictor; study VLA-style action generation as a research extension.
- Gate: a reproducible trained or pretrained predictor with appropriate independent evaluation; do not promise large-scale VLA training on 8 GB VRAM.

## P2.6 — Scientific benchmarking and ablations

- Collision, off-road, route completion, constraint violations, comfort, jerk, safety fallbacks.
- Planner + inference latency (P50/P95), distribution across repeated seeds/scenarios.
- ADE/FDE only for tasks that have paired reference trajectories.
- Fair baseline comparison under matched observations, maps, constraints, budgets and scenario seeds.
- Gate: scripts, manifests, logs and tables reproducible from frozen configs; honest uncertainty and failure-case analysis.

## P2.7 — Portfolio and TUM-style interview preparation

- 3D CARLA demo with RGB camera, planned trajectory overlay, behavior proposal and validation explanation.
- Architecture diagrams, trade-off documents, reproducible setup, performance profiling.
- Explain bicycle model, Cartesian/Frenet coordinates, safety layer, VLM latency, planner scoring, controller behavior, open-loop vs closed-loop, and experimental methodology.
- Gate: demo + clean-clone instructions + technically defensible evaluation and walkthrough.

## Cross-cutting rules

Never fabricate pass counts, speedups, job relevance, safety guarantees, model accuracy or experimental findings. Keep original code repository untouched absent explicit permission. Reuse selected components only after their actual interfaces/tests and dependencies are inspected. Work within RTX 3070 Ti (8 GB), WSL2 Ubuntu 24.04, Windows CARLA server, C++20 and Python/PyTorch.
