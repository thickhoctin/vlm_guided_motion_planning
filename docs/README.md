# VLM-Guided Motion Planning — Documentation Hub

Updated: **2026-10-26** (Europe/Berlin)  
Repository: `thickhoctin/vlm_guided_motion_planning`  
Curriculum phase: **P2.0 — Foundations**; current lesson: **P2.0.2D — coordinate-frame conventions**; unit-implementation verification remains open..

This directory is the project handoff and research-engineering record. The project is a separate continuation of the existing C++ Bootcamp and of `thickhoctin/material_aware_embodied_ai`. It is **not** a replacement for the original repository.

## Start here

| Document | Purpose |
| --- | --- |
| [CURRICULUM.md](CURRICULUM.md) | P2.0–P2.7 milestones, topics, gates, and interview preparation |
| [PROGRESS.md](PROGRESS.md) | Confirmed milestones, evidence, remaining TODOs, and learning log |
| [PROJECT_STATE.md](PROJECT_STATE.md) | Actual GitHub code snapshot, discrepancies, known issues, environment |
| [ARCHITECTURE.md](ARCHITECTURE.md) | Target subsystem boundaries, interfaces, safety rules, and coordinate frames |
| [ENGINEERING_STANDARDS.md](ENGINEERING_STANDARDS.md) | C++20, testing, code review, and reproducibility conventions |
| [CARLA_SETUP_PLAN.md](CARLA_SETUP_PLAN.md) | Planned Windows/WSL CARLA installation and acceptance tests |
| [RESEARCH_EVALUATION.md](RESEARCH_EVALUATION.md) | Baselines, metrics, experimental design, and ablations |
| [DECISIONS.md](DECISIONS.md) | Architecture decision record and rationale |
| [SESSION_HANDOFF.md](SESSION_HANDOFF.md) | Short context to resume the next mentoring session |

## Evidence policy

- **Verified in GitHub**: checked against the repository tree/content at commit `4d63f7eda22205f1163a2f01b46ee6dee42b619f` (before this docs-only update).
- **Locally reported**: terminal output or screenshots shared by the developer, but not independently reproduced in this environment.
- **Planned**: not yet implemented or tested. Do not infer completion from a roadmap entry or scaffold.
- Test names being registered do **not** prove the tests execute successfully.
- The developer explicitly keeps test sources **local-only**, not in this production GitHub repo. A clean remote checkout cannot reproduce the local named CTest suite without those local files; see [PROJECT_STATE.md](PROJECT_STATE.md).

## Working agreement

Teach concepts, mathematical foundations and numerical examples first. Provide TODO skeletons and tests, let the developer implement them, review small corrections by file/line and severity, and advance only after the developer confirms tests pass.

Only update milestone checkboxes after evidence. Treat failed runs and limitations as first-class records. This repo documents a research prototype, **not** production vehicle-safety certification.
