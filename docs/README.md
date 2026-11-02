# VLM-Guided Motion Planning — Documentation Hub

Updated: **2026-11-02 (Europe/Berlin)**. Repository: `thickhoctin/vlm_guided_motion_planning` (private).

**Current learning checkpoint:** **P2.3 baseline frozen for MVP; P2.4.1 next.** The priority is genuine CARLA RGB → pretrained VLM → validated `KEEP_LANE`/`STOP` → observable controller behavior, with a hiring-oriented end-to-end demo and interview portfolio targeted for **November 15, 2026**. Previous controller work is retained, not required to be perfected before advancing. See [MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md).

## What exists now

- C++20 kinematic bicycle dynamics, candidate generation, trajectory scoring, feasibility and route-corridor checking, braking fallback evaluation, and Pure Pursuit tracking.
- CARLA Windows simulator + WSL2 Python driver + C++ shared bridge; route is built from CARLA waypoints, not learned from images.
- Modes: **0 baseline** (Pure Pursuit + classical speed controller), **1 shadow planner** (plans without actuation), **2 planner-assisted steering** (guarded steering takeover, classical speed/braking retained).
- A soft steering-change penalty and a hard steering-rate limit have been experimentally evaluated; current longitudinal planner **does not control the car**.
- **No VLM inference, learned behavior planning, dynamic perception, or live obstacle feed is integrated yet.** Safety checks are prototype-level and do not imply road safety.

## Start here

| Document | Purpose |
| --- | --- |
| **[MVP_14_DAY_PLAN.md](MVP_14_DAY_PLAN.md)** | **Active 14-day scope, dates, demo definition of done and fallback priorities** |
| [PROGRESS.md](PROGRESS.md) | Milestones and observed CARLA / CTest evidence |
| [PROJECT_STATE.md](PROJECT_STATE.md) | Latest inspected GitHub snapshot, local/remote distinction, risks |
| [SESSION_HANDOFF.md](SESSION_HANDOFF.md) | Exact context to start P2.4.1 |
| [CURRICULUM.md](CURRICULUM.md) | Original P2.0–P2.7 roadmap with demo-first sprint override |
| [ARCHITECTURE.md](ARCHITECTURE.md) | Implemented components versus proposed VLM architecture |
| [RESEARCH_EVALUATION.md](RESEARCH_EVALUATION.md) | Matched baselines, results, metrics, and limitations |
| [CARLA_SETUP_PLAN.md](CARLA_SETUP_PLAN.md) | Installed CARLA environment, reproduction notes and open camera checks |
| [DECISIONS.md](DECISIONS.md) | Architecture decision record |
| [ENGINEERING_STANDARDS.md](ENGINEERING_STANDARDS.md) | Coding, testing, provenance and review conventions |

## Evidence convention

- **GitHub inspected:** source in `main` inspected through GitHub at `2c27ac2782c8479210fcfd68c340879e5ff85a1f` on 2026-10-31, **before this docs-only commit**. Newer local edits may not be pushed.
- **Locally reported:** developer-provided terminal outputs and CARLA logs, including the 195 passing tests and the P2.3D.3C measurements. They were **not rerun by the documentation editor**.
- **Planned:** anything not yet coded, integrated, or demonstrated. Never describe VLM-guided behavior or planner-driven braking as complete.
- By explicit developer preference, `/tests/*` is not committed; local CTest pass is not remote CI evidence. A fresh checkout uses `-DBUILD_TESTING=OFF` until testing policy changes.

**New November 2 evidence:** the virtual-obstacle shadow run reported a 1.70-second early stop-risk warning, stable stop, no `AVOID` decisions, six severe acceleration ticks and nine throttle-at-zero-target ticks; it does not constitute actual obstacle avoidance. Developer reports passing tests, but no current test count is in the log. Read [PROGRESS.md](PROGRESS.md) for context.

Docs are refreshed on developer request or at agreed handoff checkpoints; preserve honest distinctions between results and aspirations.
