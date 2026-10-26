# Target Architecture (Design, Not Implemented)

## Research problem

Can a pretrained VLM improve driving behavior decisions in ambiguous scenarios while a separately tested, deterministic C++20 planner enforces feasibility and safety constraints? The proposed research demonstration uses CARLA 3D simulation, with CommonRoad/FRENETIX as optional independent planning benchmarks.

## Planned data flow

```text
CARLA world + permitted ego state + RGB sensors
  -> scene observation / perception adapter (timestamps and frames)
  -> validated scene snapshot
       |                                  |
       +-> Python VLM -> BehaviorProposal |
       |                                  v
       +---------------------------> C++ trajectory generator
                                        |
                                   candidate trajectories
                                        |
                               deterministic safety checker
                                  /                 \
                              accepted          none feasible
                                  |                  |
                           trajectory choice     safe fallback
                                  \                 /
                                tracking controller
                                        |
                                  CARLA vehicle actuation
                                        |
                              simulation logs and evaluation
```

The VLM has **no unrestricted control authority**. It proposes maneuvers (e.g., yield, keep lane, stop, change lane when permitted); C++ validates the schema, age, constraints, and trajectory choices. A safe fallback is conditional on the physical scenario and uncertainty; it is not a guarantee of collision-free driving.

## Proposed independent core modules

| Module | Responsibility | Dependencies |
| --- | --- | --- |
| `common` | Units, timestamps, validation and basic geometry contracts | Standard library |
| `dynamics` | Kinematic bicycle state/integration and limits | `common` |
| `planning` | Time-indexed trajectories, sampling, scoring | `common`, `dynamics` |
| `safety` | Obstacles, road-boundary and dynamics rejection, fallback | `common`, `planning` |
| `control` | Steering/throttle/brake trajectory tracking | `dynamics`, `planning` |
| `adapters/carla` | Simulator inputs and actuation, frame conversion | CARLA API; calls core |
| `python/vlm` | Pretrained model, structured VLM output, optional IPC | Python/PyTorch |
| `benchmarks` | Scenario runners, metrics and log analysis | Adapters and config |

The C++ core must be buildable and testable **without CARLA, OpenCV, Python, CUDA, or PyTorch**. Optional perception modules and ONNX integrations are consumers or adapters, not mandatory dependencies of the planner.

## First proposed contracts (names not yet implemented)

- `SceneObservation`: timestamp, frame ID, ego pose and twist, lane/road context, tracked dynamic actors, confidence/unknown fields.
- `BehaviorProposal`: maneuver enum, target speed or interval, validity timestamp/TTL, justification metadata for debugging (not control authority).
- `TrajectoryState`: time relative to plan epoch, position, heading, signed longitudinal velocity if supported, acceleration and steering.
- `Trajectory`: ordered time-indexed states and provenance.
- `SafetyReport`: feasibility result and explicit reason codes.
- `PlannerResult`: selected safe trajectory or fallback status with latency.

## Coordinate and time conventions (to be finalized and tested)

- Internal SI: meters, seconds, m/s, m/s², radians.
- Prefer a documented **right-handed planner frame** for geometry/math; define the world/ego/road frames explicitly.
- CARLA uses a different handedness convention; implement and unit-test conversions at the adapter boundary.
- Do not silently mix camera optical coordinates, ego vehicle coordinates, world coordinates, or Frenet (`s,d`) coordinates.
- Include timestamps and sensor freshness; reject stale VLM proposals.
- Keep simulator ground truth for evaluation separate from camera-only experimental inputs. Oracle-state debugging is a distinct baseline, not a camera-only result.

## Reuse from the prior repository

Potential future reusable interfaces: `Vec3f`, `Mat3f`, `RigidTransform`, `backProject`, `transformPoint`, RGB preprocessing and the tested ONNX workflow. Audit each latest local implementation before copying it; never duplicate type/function names, never import the whole original `scene_core` dependency graph blindly, and never modify the original repository without explicit permission.

## Design validation milestones

1. Pure C++ unit conversion and coordinate conversion tests.
2. Bicycle-model determinism and integration tests.
3. Candidate trajectory and safety constraints with analytic scenarios.
4. Closed-loop CARLA control with oracle observations.
5. VLM advisories on recorded frames, then live controlled experiments.
6. Matched baselines and reproducible benchmark reports.
