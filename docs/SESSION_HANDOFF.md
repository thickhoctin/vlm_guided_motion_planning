# Session Handoff — 2026-10-26

## Where we are

- New research bootcamp: `vlm_guided_motion_planning`.
- Current curriculum checkpoint: **P2.0.2D**, CARLA↔planner coordinate-frame and heading conventions. Unit implementation verification remains open.
- C++20/CMake smoke and named runner tests have been **reported passing locally** (at least one test); developer explicitly requests no test source uploads to production GitHub.
- CARLA install and P2.1 bicycle model **not started**.

## GitHub snapshot inspected

- Private repository `thickhoctin/vlm_guided_motion_planning`.
- Branch `main` baseline `4d63f7eda22205f1163a2f01b46ee6dee42b619f` before docs update.
- Root tracked code: `CMakeLists.txt`, `README.md`, `.gitignore`, `include/vlm_planning/common/units.h`, `src/units.cpp`.
- Intentional policy: `.gitignore` ignores `/tests/*`; test source stays local even though CMake references it with testing enabled. Build production from a clean checkout with `-DBUILD_TESTING=OFF`.
- In source commit `02aa835`, `units.h` declares `constexpr kmhToMps` but doesn't define it in the header; `src/units.cpp` defines the function, but CMake's INTERFACE target does not compile it. Do not assume local files match; do not duplicate definitions.

## Immediate next TODO (teaching-first)

1. Teach **P2.0.2D** coordinate frames (CARLA left-handed X-forward/Y-right/Z-up; planner right-handed X-forward/Y-left/Z-up; yaw degrees ↔ radians). Provide a concrete worked numerical example and one small implementation TODO.
2. Inspect existing local paths before proposing new code; keep the core independent of CARLA headers and place conversions at the adapter boundary.
3. Continue using local named-test runner; **do not ask the developer to upload or commit tests**.
4. Track the unresolved units declaration/definition issue separately. Mark P2.0.2C complete only after relevant code/test evidence.
5. Proceed to CARLA Windows/WSL setup after coordinate-frame contract review.

## Workflow reminders

- One TODO at a time; provide math + numeric example + C++ language explanation + code skeleton + exact test commands.
- Developer implements; review with severity and explicit file/line source.
- No silent rewriting of existing code or original repository.
- No invented results or claims of runtime performance.
- Relevant long-term outcome: professional C++/robotics engineering and credible TUM AVS VLM planning research portfolio.

## If the local Git checkout is clean

```bash
cd ~/cpp_projects/vlm_guided_motion_planning
git status
git remote -v
git branch --show-current
git pull --ff-only origin main
```

If the working tree has uncommitted modifications, **do not use** destructive resets. Commit or temporarily stash changes deliberately before pulling; inspect `git status` and divergence first.
