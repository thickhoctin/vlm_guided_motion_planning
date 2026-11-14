# VLM-Guided Motion Planning — Documentation Hub

**Updated 2026-11-14.** Current repository branch: `feature/transfuser-shadow-inference`. **Active lesson: P15.B.1A — native PySide6 four-panel dashboard shell, NOT implemented yet.**

**Start with [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md)** for an audited current implementation report, TransFuser/K1 + Qwen status, clear-versus-blocked experiment findings, limitations and the next steps.

## Current status

- CARLA 0.9.16 Windows + WSL2 C++20 classical control at 20 Hz; persistent RGB sensor.
- TransFuser-K1 68M live **shadow** predictions at 2 Hz, JSONL and CARLA red trajectory visualization; **no TF control takeover**.
- Qwen3.5-2B LoRA training and one-shot/replay typed decisions; full raw output available in `vlm_decision.py`. **No persistent Qwen+TF joint inference yet**.
- Physical blocked vehicle ~50 m ahead; current driver uses 12 s pre-drive sleep after TF process starts, no guaranteed model readiness.
- Native dashboard design selected: PySide6 window, ego-centered 2D semantic LiDAR map, live RGB, full Qwen text placeholder (left blank now), TF diagnostic panel. User has `DISPLAY=:0` and PySide6 installed, but GUI has **not been built yet**.
- Recorded clear/blocked comparisons: 41/18 processed TF observations, 28/28 skipped, 0 errors; details and caveats in the P15 file.

## Documents

| File | Purpose |
| --- | --- |
| [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md) | **Authoritative P15 progress, audit, architecture and lesson scope** |
| [SESSION_HANDOFF.md](SESSION_HANDOFF.md) | Immediate next lesson P15.B.1A |
| [PROGRESS.md](PROGRESS.md) | P15 summary and historical P2 milestone status |
| [PROJECT_STATE.md](PROJECT_STATE.md) | Source provenance and open risks |
| [CURRICULUM.md](CURRICULUM.md) | P15 teaching sequence and historical P2 |
| [ARCHITECTURE.md](ARCHITECTURE.md) | Code/system architecture (legacy snapshot; current changes in P15 document) |
| [RESEARCH_EVALUATION.md](RESEARCH_EVALUATION.md) | Experiments (legacy; current matched comparison in P15 document) |
| [CARLA_SETUP_PLAN.md](CARLA_SETUP_PLAN.md) | CARLA and GPU environment |
| [DECISIONS.md](DECISIONS.md) | Architecture decisions |
| [ENGINEERING_STANDARDS.md](ENGINEERING_STANDARDS.md) | Testing and source review |
| [MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md) | **Historical Nov 2–15 plan, superseded for next-lesson selection** |

**Evidence rule:** distinguish GitHub-inspected code, developer-reported local tests and future proposals; never assert a test was rerun when it was not. On this branch you can pull docs directly with `git pull --ff-only origin feature/transfuser-shadow-inference` (safeguard any local uncommitted edits).
