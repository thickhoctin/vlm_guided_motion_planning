# Progress and Evidence Log — P15 current checkpoint

**Updated 2026-11-14. Current lesson P15.B.1A (not started).** Full implementation and experimental caveats: [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md).

| Milestone | Status | Evidence |
| --- | --- | --- |
| P2 classical C++20 planner + CARLA integration | Prototype implemented | Historical CTest and CARLA runs; old P2 lesson numbering superseded |
| Persistent front RGB sensor, aligned history | Implemented | `scripts/sensor_manager.py`; developer reported 10/10 tests |
| TransFuser 2 Hz recording + live inference | **Implemented shadow only** | `scripts/transfuser_observation.py`, `scripts/transfuser_live_shadow.py` |
| Red TF proposal + white classical route visualization | Implemented | CARLA debug drawing (does not actuate TF) |
| Qwen3.5-2B LoRA trained and one-shot/replay | Demonstrated limited tasks | `scripts/vlm_decision.py` saves full `raw_output`; no persistent Qwen worker |
| Blocked/clear physical comparison | Developer-provided | 69/46 observations; 41/18 processed; 28/28 skipped; zero errors |
| 12 s TF preload countdown | Implemented fixed wall wait | Readiness / warm inference not guaranteed |
| **P15.B.1A PySide6 native dashboard shell** | **NEXT; not implemented** | User reports PySide6 installed, `DISPLAY=:0` |
| P15.B.1B Semantic LiDAR visualization | Planned | Sensor not attached |
| P15.B.1C–E dashboard telemetry/offscreen benchmark | Planned | No live native dashboard yet |
| P15.B.2 trajectory validation and temporal consistency | Planned | No TF control authority or moving-obstacle safety validation |
| P15.B.3 guarded TF-to-C++ tracking | Planned | No active learned driving |
| P15.B.4 persistent asynchronous Qwen | Planned | GPU coexistence unverified |

**Historical evidence (preserved in P15 status):** earlier 195/195 developer-reported C++ tests, sensor 10/10, stopping 7/7, VLM demo 10/10, metrics 17/17; local tests not rerun for this doc update. Nov 2 virtual obstacle stop-risk warning 1.70 s before planner stop, and unresolved acceleration/throttle diagnostics. Treat all as prototype/locally reported.
