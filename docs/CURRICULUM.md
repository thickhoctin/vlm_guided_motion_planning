# Curriculum — active P15 and legacy P2

**Updated 2026-11-14. The active lesson is P15.B.1A.** The older P2.0–P2.7 curriculum/Nov 2 sprint remains historical; see [MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md). Current state: [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md).

| Milestone | What we will learn / implement | Status |
| --- | --- | --- |
| P15.A | Exact-frame camera, 2 Hz TransFuser shadow recorder, persistent model inference, 64 poses and visual comparison | Limited implementation complete; no learned control |
| **P15.B.1A** | **Standalone native Qt four-panel shell + mock BEV centered ego** | **NEXT, not built** |
| P15.B.1B | CARLA semantic LiDAR, bounded thread-safe buffer, heading-up 2D projection | Planned |
| P15.B.1C | Overlay C++ reference, TF proposal, timestamps and model status | Planned |
| P15.B.1D | Existing front RGB, metrics, reserved full Qwen raw text | Planned |
| P15.B.1E | CARLA off-screen RGB rendering and measured 8 GB VRAM impact | Planned |
| P15.B.2 | Trajectory validation, moving-obstacle clearance, replan hysteresis, safe-stop shadow checks | Planned |
| P15.B.3 | Guarded low-speed C++ tracking of accepted TF trajectories | Planned |
| P15.B.4 | Persistent, asynchronous Qwen for exceptional events | Planned |

**Teaching contract:** Inspect code and avoid duplicates. Teach a small concept with code explanation, perform one testable change at a time, let developer run and push, review evidence, then advance. No spurious safety claims.
