# Session Handoff — 2026-10-26

## Where we are

- New research bootcamp: `vlm_guided_motion_planning`.
- Current curriculum checkpoint: **P2.0.2C**, unit conversion and engineering contracts; no evidence yet of passing unit conversion tests.
- C++20/CMake smoke and named runner tests have been **reported passing locally** (at least one test); GitHub does not yet contain tracked test sources.
- CARLA install and P2.1 bicycle model **not started**.

## GitHub snapshot inspected

- Private repository `thickhoctin/vlm_guided_motion_planning`.
- Branch `main` baseline `4d63f7eda22205f1163a2f01b46ee6dee42b619f` before docs update.
- Root tracked code: `CMakeLists.txt`, `README.md`, `.gitignore`, `include/vlm_planning/common/units.h`, `src/units.cpp`.
- Key discrepancy: `.gitignore` ignores `/tests/*` and test sources are absent on remote although CMake references them.
- `units.h` defines `kmhToMps` but returns `0.0`; `src/units.cpp` also defines the function; the CMake core is INTERFACE and does not compile that source. Do not assume local working tree matches.

## Immediate next TODO (teaching-first)

1. Confirm the developer has pulled the new `docs/` commit without losing local edits. Run `git status` before pull.
2. Inspect the local `units.h`/`units.cpp` and test runner before proposing any changes. Avoid creating duplicate functions or additional test systems.
3. Explain why ignore rules matter; guide the developer to track their existing `tests/` files and to choose a single correct unit conversion definition.
4. Verify named tests for 36 km/h → 10 m/s, 0 → 0 and -18 → -5 m/s; obtain local CTest output and inspect code. Mark P2.0.2C passed only then.
5. Teach frame/time/unit contracts, followed by CARLA Windows/WSL setup.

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
