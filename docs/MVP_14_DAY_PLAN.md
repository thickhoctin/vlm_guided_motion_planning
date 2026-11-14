# November 2–15, 2026 — Demo-First MVP Sprint (P2.3 → P2.7)

> **CURRENT STATUS (2026-11-14):** This document retains historical P2/Nov 2 material. The active feature branch is `feature/transfuser-shadow-inference`, and the current lesson is **P15.B.1A — standalone PySide6 four-panel dashboard** (not implemented). Live TransFuser-K1 shadow inference, aligned front RGB capture and Qwen one-shot/replay already exist. Read [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md) for current implementation, clear/blocked results, LiDAR/Qt plan and limitations. Do not treat old "no VLM" statements or old "P2.4 next" instructions below as the current state.


**Decision date:** 2026-11-02 (Europe/Berlin)  
**Demo target:** 2026-11-15 (14 calendar days, approximate budget 30–50 focused hours; estimates, not guarantees)  
**Priority:** Build **one truthful, working end-to-end VLM-guided CARLA demonstration** that is memorable in a technical interview. Understand VLM vs VLA, produce evidence and a short portfolio story, then return to the separate perception/material-aware robotics project.

**This document is the active sprint plan.** It supersedes older `P2.3D.*` "next lesson" language in historical docs; it does **not** imply the original research-grade P2.3–P2.7 requirements are fully implemented.

## 1. Scope decision: freeze P2.3 at an MVP baseline

- **P2.0–P2.2:** existing classical C++20 planner, bicycle model, collision checks, trajectory scoring and tests are a usable *prototype baseline*.
- **P2.3:** CARLA 0.9.16 driving, route following, C++ bridge, guarded steering experiments and controlled stops have been demonstrated in limited local scenarios. **P2.3 is sufficient to start P2.4, not fully complete**.
- The latest **2026-11-02 user-provided** `p23d5c2_stop_risk_shadow.log` is a **shadow-only** virtual-obstacle experiment: first `BRAKE_REQUIRED` at step 92, planner `STOP_REQUESTED` at step 126, early warning **1.70 s**; stable stop true (20 ticks), CTE RMSE **0.143 m**, `AVOID=0`, planner steering **0/235**. It also reports **6 severe acceleration ticks** and **9 throttle-at-zero-target ticks**. Those are unresolved diagnostics, not production safety evidence.
- Developer reports all local tests pass for that run; **the uploaded log does not contain a current CTest count**. The last documented count is 195/195 on October 31. GitHub source may lag the local checkout; do not claim the latest implementation is pushed.

**Stop the P2.3D substep expansion.** Defer open-ended PID tuning, general obstacle bypass, pedestrian prediction, advanced longitudinal planner authority, generalized dynamics validation, full drivable-area collision geometry and broad scenario coverage. Retain existing working tests and log the limitations. Investigate a defect **only when it prevents the demo, corrupts evidence, or creates unsafe simulator actuation**.

## 2. Minimum viable end-to-end demonstration

```text
Real CARLA camera frame (+ navigation instruction)
  -> small pretrained VLM runs actual image inference
  -> typed and timestamped maneuver: KEEP_LANE or STOP
  -> validate schema, freshness, allowed maneuver and constraints
  -> existing C++ planning/control boundary + deterministic stop guard
  -> CARLA vehicle drives or stops
  -> record image, prediction, controller source, vehicle behavior and metrics
```

**Two mandatory scenarios:**

| Scenario | Visual input | VLM proposal | Observable vehicle outcome |
| --- | --- | --- | --- |
| A. Clear route | Real CARLA RGB frame, clear lane | `KEEP_LANE` | Continues along existing route using baseline controller |
| B. Blocked route | Real CARLA RGB frame with **visible, physically spawned** stationary obstacle | `STOP` | Stops before obstacle at low speed, with independent collision/stop guard |

For the first MVP, it is acceptable to **pause the simulator or use recorded CARLA frames for VLM inference**, then resume with a logged, validated decision. Label this honestly as *checkpoint inference / sequential integration*, **not real-time autonomous perception**. On an 8 GB GPU, favor a small/quantized pretrained VLM, one-frame inference and reuse of the existing Python/C++ bridge. Never replace an actual model prediction with a hard-coded scene label while calling it VLM inference.

**Model authority is limited:** no raw steering/acceleration from language text; reject invalid, stale, timed-out or contradictory model proposals; use a conservative deterministic fallback. For any safety-critical stop, obey a known safe speed envelope and validate the observed CARLA response. The virtual obstacle from the prior shadow test is **not** visible in RGB and cannot substitute for a physical actor in Scenario B. Ground-truth simulator state may be used by a separate safety guard, but must be clearly distinguished from camera inputs given to the VLM.

**Optional only if the above works:** a **prevalidated static bypass route** selected by a `PASS_LEFT`/ `PASS_RIGHT` proposal. **Not** general obstacle avoidance or an invented learned planner.

## 3. Fourteen-day schedule and exit gates

| Date (2026) | Phase | Minimum output / exit criterion |
| --- | --- | --- |
| **Nov 2** | P2.3 freeze | Save working baseline and known issues; confirm local-vs-GitHub state; no further nonblocking controller refinements |
| **Nov 3–4** | **P2.4 — Vision and model basics** | Capture real clear/blocked CARLA RGB frames; run a real pretrained VLM; save raw predictions; validate JSON `KEEP_LANE`/`STOP` schema |
| **Nov 5–7** | **P2.4 — End-to-end integration** | Validated VLM choice changes existing controller behavior; handle invalid/stale/timeout output; run both scenarios without unguarded actuation |
| **Nov 8** | **Demo checkpoint** | First recorded image → model → decision → vehicle result, with logs and honest offline/online labeling |
| **Nov 9–10** | **P2.5 — VLA understanding** | Explain VLM high-level behavior vs VLA action/waypoint prediction; small offline imitation/waypoint experiment **if feasible**; otherwise a reproducible conceptual/notebook exercise explicitly labeled non-trained |
| **Nov 11–12** | **P2.6 — Small evaluation** | Repeat scenarios (aim 3 runs each if practical), save outputs, outcomes, inference latency, stopping/route metrics, failure notes; compare baseline to VLM-guided decision on matched scenes |
| **Nov 13–15** | **P2.7 — Portfolio/interview** | 2–3 minute honest video, readable README/diagram, small results table, limitations, reproducible commands, and technical interview Q&A |

**Milestone semantics:** completing this sprint means **P2.0–P2.7 covered at MVP/learning/interview depth**, *not* full production-grade or full original research-grade completion. P2.5 implementation and advanced P2.6 are allowed to remain explicitly deferred.

## 4. Demo Definition of Done (no goalpost moving)

- [ ] Real CARLA RGB data captured and archived, including a visible physical obstacle for the blocked-road scene.
- [ ] A **real pretrained VLM** produces recorded maneuver predictions from those images (not mocked).
- [ ] Typed/freshness validation and explicit fail-safe behavior are tested; no direct free-text control of actuators.
- [ ] Two end-to-end scenarios show **model-influenced** `KEEP_LANE` versus `STOP` behavior. If only sequential/checkpoint inference works, label that accurately.
- [ ] Evidence includes input frame, raw model output, parsed decision, controller source, CARLA outcome and limitations. Avoid calling a shadow run closed-loop VLM guidance.
- [ ] At least one small matched comparison, basic inference timing, failures and a short reproducibility guide.
- [ ] A 2–3 minute video + portfolio summary and ability to explain VLM, VLA, classical planning, safety constraints, latency and tradeoffs without overclaiming.

**Hiring goal:** demonstrate credible engineering judgment and actual integration work, not claim that a two-week prototype is a certified autonomous-driving stack or that it guarantees an offer.

## 5. Time-pressure fallback ladder

1. **Primary:** small local pretrained VLM + camera checkpoint + actual CARLA behavior selection.
2. **If GPU conflicts with CARLA:** record a frame, run VLM separately, replay its genuine output into CARLA in a new run; preserve timestamp/source and label the *sequential* demonstration.
3. **If VLM integration blocks:** finish genuine offline image → VLM → JSON inference and show the existing controller in a separate **clearly labeled** demo. Mark end-to-end control **not achieved**, rather than presenting two disconnected clips as integrated.
4. Cut optional bypass, learned trajectory training, extra scenarios and visual polish **before** cutting real inference, output validation, evidence or explanation.

**No more named P2.3D.* substeps for this sprint.** Keep a simple blocker list and spend time only on the demo-critical path.

## 6. Evidence, interview story and later backlog

Keep existing `tests/*` local by developer choice; only commit documentation now. Source code remains unchanged by this plan.

Suggested portfolio claim *only after the demo really works*:
> Built a CARLA + C++20 motion-planning prototype in which a pretrained VLM reads RGB observations and proposes typed high-level driving behavior; a deterministic controller validates and executes it. Demonstrated clear-road continuation and obstacle stopping in controlled simulation, with recorded inference timing, limitations and failures.

Interview topics: VLM image-text reasoning vs VLA policy learning; behavior proposals vs trajectories; imitation learning/behavior cloning; kinematic bicycle model; sampling/collision constraints; CARLA handedness and actuator dynamics; structured outputs and hallucination/fallback; model latency and GPU budgets; oracle simulator state vs camera-only inputs; ablations and reproducible evaluation.

**Deferred backlog (after demo, only if needed):** P2.3D.4A longitudinal arbitration, physical stop-response calibration and throttle-at-zero investigation; true static bypass and multi-control trajectories; dynamic/pedestrian scenarios, full footprint/corridor checks, repeated robust benchmarks; P2.5 full waypoint model; P2.6 statistically meaningful ablations. Return to `material_aware_embodied_ai` after the deadline rather than letting this project consume indefinite time.

## 7. Next lesson (start now)

**P2.4.1 — Real CARLA RGB frame → pretrained VLM → validated `KEEP_LANE` / `STOP` JSON.**

Read existing CARLA camera/sensor code and Python bridge before adding files. Explain model inputs/outputs and failure handling, give a small worked example and TODOs, let the developer implement, then test. Avoid changing bicycle dynamics, Pure Pursuit or PID unless a demonstrated blocker requires it.
