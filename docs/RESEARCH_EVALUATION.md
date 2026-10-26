# Research Evaluation Protocol (Planned)

## Research question

Under identical observed scenarios, can VLM guidance improve planning decisions (especially interaction and ambiguity handling) over classical rules without compromising deterministic feasibility or practical inference cost?

## Planned methods

| ID | Method | What it isolates |
| --- | --- | --- |
| B0 | Simple lane-keeping and rule-based braking | Basic control baseline |
| B1 | Our C++ classical candidate planner + safety filter | Planner quality without learned guidance |
| B2 | Same C++ planner + validated high-level VLM maneuver proposal | Incremental value of VLM guidance |
| B3 | Lightweight learned waypoint/action predictor + safety filter (later) | Direct trajectory-prediction alternative |

Use the same dynamics, collision checking, constraints, controller, planning budget, and permitted observations for B1 versus B2 wherever possible. If a baseline receives additional scene information, disclose that fact and compare in a separate stratum.

## Metrics and definitions

- **Collision rate**: fraction of scenarios with ≥1 recorded ego collision; define collision threshold/sensor source.
- **Off-road rate**: fraction of scenarios violating the defined drivable-road envelope.
- **Route completion**: normalized route progress or success under a fixed termination rule.
- **Dynamic feasibility**: fraction of proposed trajectory states/sequences satisfying model/limit contracts.
- **Comfort**: longitudinal/lateral acceleration, jerk and thresholds at a fixed sample rate.
- **Safety fallback frequency**: fallbacks divided by planning requests or scenarios, explicitly state denominator.
- **Latency**: separate VLM inference, schema validation, C++ planning, safety and control; report P50/P95 and sample sizes.
- **ADE/FDE**: only for aligned prediction/reference trajectories and a clearly specified horizon and coordinate frame.

## Experiment design

1. Freeze scenario set, sampling seeds, ego initial state, sensors, maps, weather, goals and version manifests.
2. Separate development, validation and held-out test scenarios where learned components are trained.
3. Compare oracle-perception and camera-based observation protocols separately; do not leak hidden simulator state.
4. Evaluate **open-loop** trajectories and **closed-loop** outcomes separately.
5. Repeat stochastic VLM runs and report variation/uncertainty; capture malformed/uncertain/stale outputs.
6. Run ablations on VLM present/absent, prompt format, image resolution, update frequency and fallback behavior.
7. Preserve failure cases with reproducible replays and root-cause hypotheses.

## Safety scope

The safety filter is a deterministic software guard subject to imperfect state estimates, vehicle model mismatch, finite planning horizon and uncertain actors. A passing simulation experiment does not certify real-road safety.

## Current evidence

**No experiment has been conducted in this new project.** No collision rate, throughput, inference latency, benchmark outcome or VLM accuracy is reported.
