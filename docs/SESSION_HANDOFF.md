# Session Handoff — P15.B.1A (2026-11-14)

**Next lesson: P15.B.1A — standalone PySide6 four-panel native UI skeleton.** Read [P15_CURRENT_STATUS_AND_DASHBOARD.md](P15_CURRENT_STATUS_AND_DASHBOARD.md) first. Do not continue older P2.4.1 handoff.

## User's selected output

A **single standalone native Qt window** (not browser, not embedded Unreal). Main large left panel is **2D heading-up ego-centered BEV** with centered car, eventually Semantic LiDAR points and TF/reference trajectories. Right stack: front RGB image, **complete Qwen raw-response text** (leave blank for now), TF trajectory/latency. User said WSLg `DISPLAY=:0` and PySide6 installed; a real application window has not yet been opened.

## Immediate scope — do only this first

1. Inspect active feature branch for UI implementation before adding file; reuse current sensor manager when later connecting.
2. Create minimal PySide6 `QApplication` + `QMainWindow` + resizable splitter/layout.
3. Draw static 2D center ego car, lane lines, and one mock obstacle in the large pane using `QPainter`. Explain widget coordinates, lifecycle, layouts and GUI thread.
4. Upper-right RGB placeholder, middle scrollable **blank** Qwen text widget, lower-right TF placeholder. No live inference/camera at P15.B.1A.
5. Run an actual WSLg GUI smoke test and inspect screenshot; resizing works; closes cleanly; no browser and no CARLA tick/control modifications.

## Later

P15.B.1B Semantic LiDAR sensor/bounded buffer and BEV point projection; B.1C white reference/red TF proposed overlays and frame/time reconciliation; B.1D real RGB + metrics, Qwen kept blank until requested; B.1E optional CARLA off-screen and measured VRAM. Then P15.B.2 safety/continuity checks in shadow and only later guarded C++ trajectory tracking. Qwen worker persistence is not yet implemented.

Current feature source uses `drive_carla_cpp.py` 20 Hz and a 12 s fixed pre-drive countdown with TF worker spawned beforehand. TF shadow worker produces 64 ego-frame poses. Clear/blocked user-uploaded experiments produced 41/18 processed, 28/28 skipped, and 0 errors; those are observation counts, **not waypoints**. Model rig mismatch, VRAM concurrency and safety remain open.

**Teaching requirements:** concept then code explained line by line, minimal TODOs, local tests, review the user's push before next lesson. Do not claim the existing code is a complete AV or GUI.
