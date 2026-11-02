# Session Handoff — 2026-11-02 (demo-first sprint)

**Next lesson: P2.4.1 — CARLA RGB frame → real pretrained VLM → typed `KEEP_LANE` / `STOP`.** Do **not** continue P2.3D.4A or invent new numbered P2.3D substeps unless a demonstrable blocker prevents the MVP.

The active scope and dates are in [MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md). **Goal: by November 15, a truthful working VLM-guided CARLA MVP, evaluation notes, 2–3 minute demo and technical-interview explanation.** User wants to learn end-to-end VLM/VLA and return to perception/material-aware robotics afterward, **not** finish a production AV controller.

## State and evidence

- Existing CARLA 0.9.16 / WSL2 Python + C++20 bridge, Tesla Model 3, `Town01_Opt`, local `~/cpp_projects/vlm_guided_motion_planning`, Conda `carla-vlm`.
- Classical kinematic bicycle model, nine candidate controls, 0.5 s horizon, scoring, collision circles, corridor, Pure Pursuit, guarded steering modes 0/1/2 and stopping baseline exist. No live camera-to-VLM-to-control loop yet.
- GitHub `main` source previously inspected at `2c27ac2782c8479210fcfd68c340879e5ff85a1f` (Oct 31). Local source and tests may be newer. Re-audit relevant files before changes; **documentation updates are not proof source was pushed**.
- Earlier (Oct 31) local developer report: **195/195 CTest passed**, mode-2 smoothness run CTE RMSE **0.137 m**, RMS steering step **0.00251 rad**, near-stop error **−0.30 m** on a single route.
- New user log (Nov 2) `p23d5c2_stop_risk_shadow.log`: virtual obstacle shadow, risk warning 1.70 s before planner stop request; stable 20-tick stop; CTE RMSE **0.143 m**; `AVOID=0`, planner steering **0/235**. Observed **6 severe acceleration** and **9 zero-target throttle** ticks. User says tests pass; new total not supplied.
- No physical obstacle avoidance, real RGB-to-VLM inference, VLA, or robust benchmark has been demonstrated. Stop-risk shadow log is *not* an avoidance or perception demo.

## First task: P2.4.1 (do this next)

1. Inspect existing CARLA camera/sensor logic, `scripts/drive_carla_cpp.py`, Python/C++ bridge and local-vs-remote differences. Reuse current structure; avoid new duplicate types and unnecessary C++ control changes.
2. Capture two **real RGB frames** from CARLA: clear lane; **physically spawned, visible** stationary obstacle. The previous virtual obstacle was diagnostic only and not visible in camera images.
3. Teach VLM basics with a concrete visual prompt/structured-output example. Select a small pretrained or quantized VLM appropriate for 8 GB VRAM. Test actual image inference first, without CARLA competing for GPU if necessary.
4. Produce typed JSON proposals limited initially to `KEEP_LANE` and `STOP`; validate schema, timestamp/freshness, timeout and fallback. Save raw model output, accepted proposal and rejection reason.
5. Next integration lesson: pass the accepted proposal through an independent safety guard to existing controller functionality. A `STOP` must result in safe deceleration/no positive acceleration at zero target; no direct free-text steering or unvalidated actuator changes.
6. Demonstrate clear-route continuation and physical-obstacle stopping. If running VLM and CARLA together is too costly, use **paused/checkpoint or sequential genuine inference**, label it honestly and record provenance.
7. Record a short video plus input/output/log evidence. Keep the Nov 8 demo checkpoint and Nov 15 portfolio target visible; defer unrelated controller tuning.

## Remaining MVP stages

| Time | Focus | Enough for this sprint |
| --- | --- | --- |
| Nov 3–8 | P2.4 | Real VLM predictions and validated behavior influencing CARLA; two scenarios |
| Nov 9–10 | P2.5 | Explain VLM vs VLA/action prediction; tiny offline imitation exercise if feasible, otherwise explicitly deferred |
| Nov 11–12 | P2.6 | Matched scenario comparison and short evaluation with failures, timing, stop/route outcomes |
| Nov 13–15 | P2.7 | Reproducible demo, 2–3 minute video, architecture diagram, honest claims, interview Q&A |

## Deferred, not forgotten

Full static bypass/path replanning; dynamic agents/pedestrians; planner longitudinal mode P2.3D.4A; actuator-response calibration and zero-target throttle debugging; robust benchmarks and full learned trajectory training. **Do not mark these complete.** A safety-critical actuation defect that blocks the scenario still needs a bounded fix or a more conservative demo fallback.

## Teaching and repository rules

Use beginner-friendly concept → small example → relevant Python/C++20 explanation → minimal existing-file TODOs → local tests/commands → developer implementation → review. Include named TestCase, registration and CMake keywords when C++ tests are changed; user keeps `tests/*` local only. Cite file/verified lines for code review; don't fabricate testing. Do not update docs each lesson unless asked. Original `material_aware_embodied_ai` stays separate.
