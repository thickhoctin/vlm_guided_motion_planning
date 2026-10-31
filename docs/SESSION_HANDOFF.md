# Session Handoff — 2026-10-31

## Current checkpoint

**P2.3D.3C is completed locally. The next lesson is P2.3D.4A: guarded longitudinal-control integration.**

- User reports **195/195 local CTest passed**; latest CARLA mode-2 driving log with steering-change weight 20.0: CTE RMSE **0.137 m**, max CTE **0.263 m**, RMS per-step steering command change **0.00251 rad**, max command change **0.01267 rad**, recorded near-stop error **−0.30 m**, planner steering used **180/232** steps.
- Earlier rate-limited mode-2 (without smoothness penalty): RMS steering change **0.00401 rad**. Mode-0 Pure Pursuit rate-limited baseline: **0.00360 rad**.
- This is a small set of manually observed runs on a 14-waypoint CARLA route, not general validation.
- The planner is **deterministic sampling + scoring**, not an intelligent/VLM decision model. It generates nine constant-control candidates, predicts 10 steps at 0.05 s, rejects infeasible/corridor-violating results and scores feasible ones.
- In modes 0/1, Pure Pursuit steers; in mode 2, the planner can steer subject to arbiter gates, but baseline speed controller still controls longitudinal commands.
- **No VLM, learned waypoint predictor, or live obstacle feed exists yet**. These remain planned.

## Repository and provenance

- Private GitHub: `thickhoctin/vlm_guided_motion_planning`; GitHub `main` source inspected at `2c27ac2782c8479210fcfd68c340879e5ff85a1f` **before the docs-only update**. Local source is newer in at least the latest scoring exercise, so fetch/reconcile code before editing.
- Local WSL2 path: `~/cpp_projects/vlm_guided_motion_planning`, Conda environment `carla-vlm`; Windows CARLA 0.9.16, `Town01_Opt`, Tesla Model 3.
- Core C++ headers and sources are already implemented: `bicycle_model`, `candidate_trajectories`, `planner`, `trajectory_scoring`, `collision_check`, `pure_pursuit`, `trajectory_tracking`, `carla_adapter`, `carla_bridge`.
- **Do not create duplicate types/modules**. User keeps `tests/*` **local only**; do not ask to upload, commit or add CI test sources without explicit changed preference.
- User asks not to update docs automatically each lesson; update when requested.

## P2.3D.4A teaching sequence

1. Explain longitudinal control vs the CARLA Ackermann speed-setpoint interface and why applying `planner_acceleration_mps2` directly is insufficient or dangerous near a stop.
2. Worked numerical example: ego speed, target speed, bounded acceleration and stopping-distance guard.
3. Decide a new opt-in longitudinal-assist control mode; preserve modes 0/1/2 and baseline fallback.
4. Introduce an independent guard that validates **selected steering + selected longitudinal command** and enforces target-speed / stopping constraints.
5. Add focused bridge/unit tests (including positive acceleration near stop, rejection/fallback, invalid settings, and backward compatibility), CMake name registration and exact local test commands.
6. Add per-tick observation of speed and acceleration response; only run CARLA after passing local tests. If necessary isolate a dry-run before actuation.
7. Compare controller behavior to mode-2 baseline on same route, then test curves and failure cases.

## Accepted behavior for this bootcamp

Beginner-friendly explanation → concrete worked example → C++20 TODOs integrated with existing files → TestCase registry + CMake names + executable commands. Preserve existing passing functionality; distinguish local evidence from GitHub implementation. Do not assert production safety.
