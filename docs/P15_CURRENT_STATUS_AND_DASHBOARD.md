# P15 — Current State and Native Four-Panel Dashboard

**Updated:** 2026-11-14 (Europe/Berlin). **Branch:** `feature/transfuser-shadow-inference`. **Inspected source head before documentation update:** `663da6e4b85b99b5c9aba9992f2e79f8aff2a004`.

**ACTIVE CHECKPOINT: P15.B.1A — PySide6 native dashboard shell (not implemented yet).** Earlier P2 milestones are historical; do not mistake the Nov 2 documents' old "P2.4 next" text for the current project status.

## Project objective

Develop a convincing, truthful 500 m–2 km CARLA autonomous driving demonstration with a C++20 controller, TransFuser-K1 proposing continuous trajectories, and Qwen3.5-2B for unusual visual/high-level decisions. Current learned trajectories remain **shadow-only**; C++ commands actually steer/brake. The end-to-end 500 m–2 km demonstration is **not yet complete**. Keep learning-first, one module and test per lesson, audit existing code before adding types/files.

## Current architecture — inspected feature branch

- CARLA **0.9.16** Windows packaged simulator, `Town01_Opt`, Tesla Model 3; Python orchestration in WSL2, `carla-vlm-kernels`, C++ shared library via `ctypes`, synchronous **20 Hz** (`DT=0.05`). `scripts/drive_carla_cpp.py` exclusively owns `world.tick()` and physical vehicle control. `PLANNER_MODE=0` uses classical baseline route tracking.
- `scripts/sensor_manager.py`: existing persistent front RGB sensor and thread-safe, bounded `CameraBuffer`; frame/timestamp exact history. Camera 640×360, FOV 90, mounted at (x=1.5,y=0,z=2.4), pitch −10°.
- `scripts/transfuser_observation.py`: records a complete observation **every 10 simulation ticks (2 Hz)**, using RGB frames **20 frames/1 second apart**; speed, pose, 40/60/80 m navigation targets. Background writer saves `samples.jsonl` plus `frames/*_now.jpg` and `*_past.jpg`; unviable 80 m horizon is skipped.
- `scripts/transfuser_live_shadow.py`: separate persistent GPU policy worker; takes newest available manifest observation, drops backlogged observations, predicts 64 future time-indexed ego-frame `(forward,left,yaw)` poses covering ~6.4 s. Writes `predictions.jsonl` plus atomically replaced `latest_prediction.json`. Checkpoint `outputs/checkpoints/v0.2.0/ltf-base-waypoints-68M/posttrain/model_2.pth`. **No TF actuation**. `model_sensor_rig_matched=false` because our camera rig differs from the model's intended sensor setup.
- `scripts/drive_carla_cpp.py`: white rolling C++ reference line and red TF proposed trajectory drawn in CARLA. TF proposal is not an accepted plan. Currently `DEMO_OBSTACLE_INDEX=25` (~50 m physical parked vehicle ahead), `DEMO_STOP_ENDPOINT_INDEX=23` (~46 m shortened stop route), and full navigation route saved separately as `tf_navigation_reference` for TF's 40/60/80 m target requirements.
- **Startup:** TF worker starts before a **12 second fixed wall-time pre-drive countdown**, `drive_start_wall` resets before the main loop. This helps initialization but is NOT a readiness/warm-up guarantee, does not preload Qwen, and sleeping while CARLA synchronous is stopped does not provide one second of sensor frames.
- **Qwen:** `scripts/vlm_decision.py` runs Qwen3.5-2B with trained LoRA in a separate `qwen-lora` environment; generates and validates typed `STOP` or `KEEP_LANE` for a one-shot image, and saves full decoded model output as `raw_output`. `scripts/vlm_demo.py` supports file replay. It is **not** a persistent live Qwen worker running alongside TF. Note driver typo `sys.excutable` in the one-shot environment fallback (should be `sys.executable`).
- **GPU**: RTX 3070 Ti 8 GB; Qwen environment and TF environment differ. Simultaneous model residency and concurrent inference are not yet verified. TF first inference slower than steady-state; Qwen takes much longer. Never block live 20 Hz control awaiting text inference.

## Experiments — developer-supplied logs and uploaded JSONL (Nov 14)

The clear/blocked experiment used **synthetic maneuver replay fixtures**, not new Qwen inference decisions. The blocked scenario spawned an actual stationary CARLA vehicle ~50 m ahead. Files uploaded: `clear/blocked_predictions.jsonl` and `clear/blocked_samples.jsonl`, plus replay JSON.

| Metric | Clear | Blocked |
| --- | ---: | ---: |
| Recorded observations | 69 | 46 |
| TF processed observation→trajectory | 41 | 18 |
| Worker skipped observations | 28 | 28 |
| Inference errors | 0 | 0 |
| Median inference time (processed) | 0.103 s | 0.108 s |
| First inference duration | 2.222 s | 2.038 s |
| First sample to first predicted capture timestamp | 12.0 simulator s | 12.5 simulator s |

- `processed` counts **observations that generated trajectories**, not waypoints; each generated trajectory contains 64 future poses. `skipped` counts observations dropped for backlog or invalid inputs, not skipped road waypoints. Worker favors latest frames.
- Comparing 17 blocked predictions with nearby clear predictions at distance <=3 m and speed difference <=0.4 m/s (some clear matches may be reused): mean predicted **forward coordinate at ~6 s** = **29.36 m clear** versus **14.39 m blocked**. This suggests the TF predictions change substantially when a parked vehicle is present, likely lower forward motion. It does **NOT** demonstrate actual safe bypass, verified stopping or collision-free motion. Developer saw lateral bending in the rendered line but that alone is not collision evidence.
- The ~12 s sample-to-prediction capture gap includes startup/backlog effects, NOT proven 12 s model initialization wall time. The recently moved 12 s countdown has not been shown to completely remove initial inference delay.
- Historical developer-reported checks: sensor manager 10/10, stopping 7/7, VLM demo 10/10, drive metrics 17/17. Prior early C++ milestone 195/195 CTest at Oct 31; these were **not rerun for this documentation change**.
- Earlier C++ stopping risk tests were shadow-only; near-stop acceleration/throttle issues remain. No closed-loop neural driving or real-world road-safety claims.

## Accepted dashboard design: one native Qt window

User selected **Option A — PySide6 Qt**, not a browser, not embedding the real Unreal viewport, and not rewriting the CARLA Unreal UI. User confirmed PySide6 installed and WSLg `DISPLAY=:0`. A Qt application window has not yet been opened; **do not report dashboard implemented**.

Layout:
1. **Large left (about 2/3)**: heading-up, ego-centered **2D bird's-eye sensor view**, centered car. Display lane/road geometry, static obstacles, moving vehicles, and separate reference/TF/accepted trajectories later.
2. **Top right:** existing front RGB camera image.
3. **Middle right:** reserved scrollable **complete Qwen `raw_output`**, initially **blank/not connected**, not merely the parsed decision.
4. **Bottom right:** TF trajectory data: frame, age, latency and selected `(forward,left,yaw)` poses; later validator acceptance/rejection.

Proposed sensor for large view: CARLA `sensor.lidar.ray_cast_semantic` at an initially tentative ~80 m range, 32 channels, 56k points/s, ~10 Hz. Render ego-relative (heading-up) 2D points with CPU Qt painting. Label semantic tags and actor transforms as **CARLA privileged simulator ground truth**, not camera-based detector results. Sensor, buffers and Qt view are NOT implemented yet. Reuse existing `CameraBuffer`; any new LiDAR buffer should be bounded, thread-safe, and added only after auditing current modules.

**GPU/rendering:** An inexpensive Qt BEV viewer does not itself eliminate Unreal's GPU load. CARLA off-screen rendering (`-RenderOffScreen`) may eliminate its visible window while retaining RGB; test on Windows package and benchmark actual VRAM. Do **not** use CARLA no-rendering mode with TF/Qwen RGB inputs. The existing CARLA launcher still uses `-windowed -ResX=800 -ResY=450 -quality-level=Low`.

## Lesson plan / acceptance

- **P15.B.1A NOW**: build ONE static standalone PySide6 window in the existing branch; correct resizable ~2:1 layout; draw ego-centered car and mock lane/obstacle using Qt painter; right-side front-camera placeholder, **blank Qwen full-text widget**, TF placeholder. No CARLA connection, sensor spawning, web server, or changes to existing control code. Teach all code step by step. Test Qt window opens on WSLg, resizing, closing, no extra browser/Unreal viewer.
- **P15.B.1B**: attach Semantic LiDAR in existing sensor architecture, thread-safe bounded snapshots, ego-relative 2D point projection with timestamp correctness; main loop remains sole `world.tick()` owner.
- **P15.B.1C**: reference + TF trajectories in same world/ego coordinates with timestamps and proper labels; maintain separation of proposed and accepted trajectories.
- **P15.B.1D**: front RGB and live state/latency metrics; Qwen full raw-response text integration postponed at user request.
- **P15.B.1E**: opt-in CARLA off-screen launch and measured GPU VRAM/latency versus existing windowed mode.
- **P15.B.2+**: validate trajectory freshness, feasibility, static/moving obstacle clearance, replan consistency/hysteresis and independent safe stop IN SHADOW; only then P15.B.3 cautious active TF tracking; P15.B.4 persistent asynchronous Qwen.

## Control and safety design (future work)

Consecutive 2 Hz TF proposals can conflict during a bypass. Do not execute a one-second segment unconditionally. Keep a time-indexed active accepted plan; transform ego-relative plans from different poses into common CARLA coordinates/time; compare proposals for continuity; prefer consistent safe maneuvers but allow emergency override. Track at 20 Hz with separate safety checks (moving vehicle predicted occupancy, feasibility, stop fallback). Qwen high-level advice must never override collision checks. These capabilities are not implemented.

## Resume instructions

Read this file and `docs/SESSION_HANDOFF.md` on feature branch. Start with **P15.B.1A**; use teacher-first small changes, confirm code exists before new files, and ask developer to run a Qt smoke test and report screenshot. Do not duplicate camera buffers, model loaders or physical obstacle spawn logic.

```bash
conda activate carla-vlm-kernels
python -c "from PySide6.QtWidgets import QApplication; print('PySide6 OK')"
echo "$DISPLAY"
# Current branch, when doc update is present:
git pull --ff-only origin feature/transfuser-shadow-inference
```
