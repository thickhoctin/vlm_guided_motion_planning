# VLM-Guided Motion Planning for Autonomous Driving

An autonomous driving research prototype built in **C++20 and Python**, using CARLA to investigate the integration of learned motion planning, vision-language reasoning, and classical vehicle control.

The project combines **TransFuser-K1** for trajectory prediction and tuned **Qwen3.5-2B** for visual scene understanding. Both learned models have been integrated into a live shadow-mode pipeline, allowing their predictions to be inspected alongside a classical driving baseline before granting them control authority.

**Current milestone:** Live TransFuser and Qwen-VL shadow inference implemented.  
**Next milestone:** Camera calibration and input alignment with TransFuser's training sensor configuration.

<p align="center">
  <img src="docs/media/dashboard.gif" alt="Live driving dashboard">
</p>

<!-- ## Motivation

Learned driving models can provide useful trajectory proposals and semantic understanding, but integrating them into a control system requires more than successful inference. Model predictions must be evaluated for timing, geometric consistency, reliability, and failure behavior before they can be used for actuation.

This project explores a modular architecture in which classical control provides a baseline, a learned model proposes future trajectories, and a vision-language model provides additional context about the driving scene. Shadow mode makes it possible to develop and evaluate these components without immediately coupling their outputs to vehicle control.

The longer-term objective is to investigate a hybrid planning system in which learned trajectory proposals and high-level VLM reasoning are subject to explicit, independently validated constraints. -->

## Car-ahead warning on real dashcam video

A camera-only forward collision warning, tested on real driving with the car's radar as the answer key. It finds the vehicle in the lane in 92% of frames up to 60 m, with a median distance error of 5%. It still gives too many false warnings to be a product. See [results, limits and how to run it](forward_warning/README.md).

<p align="center">
  <img src="docs/media/car_ahead_warning.gif" alt="Car-ahead warning on real dashcam video">
</p>

## System architecture

```mermaid
flowchart TD
    CARLA[CARLA simulator] --> RGB[Front RGB camera]
    CARLA --> LIDAR[Semantic LiDAR]
    CARLA --> STATE[Ego state and navigation route]

    RGB --> OBS[Time-aligned observations]
    STATE --> OBS
    OBS --> TF[TransFuser-K1 shadow worker]
    RGB --> QWEN[Qwen-VL shadow worker]

    STATE --> PID[Classical CARLA PID controller]
    PID --> ACT[Vehicle actuation]
    ACT --> CARLA

    TF --> DASH[Live PySide6 dashboard]
    QWEN --> DASH
    RGB --> DASH
    LIDAR --> DASH

    TF -. Future integration .-> VALIDATE[Trajectory and safety validation]
    QWEN -. Future integration .-> VALIDATE
    CPP[C++20 planning and safety modules] -. Future integration .-> VALIDATE
```

In the default shadow configuration, neither learned model commands the vehicle. The classical CARLA PID controller retains actuation authority. The repository also contains an experimental opt-in TransFuser tracking backend; it is not a validated autonomous driving solution and is not enabled in the recommended configuration.

### Core components

| Component | Implementation |
| --- | --- |
| Simulation | CARLA, synchronous 20 Hz simulation in the configured driving modes, route generation and ScenarioRunner integration |
| Classical control | CARLA LocalPlanner/PID baseline for route following |
| C++20 planning library | Kinematic bicycle model, candidate control sampling, trajectory generation and scoring, collision checks, Pure Pursuit and trajectory tracking; C ABI bridge for Python integration |
| TransFuser-K1 | Persistent trajectory inference worker using time-aligned RGB observations, ego state and navigation targets |
| Qwen-VL | Persistent vision-language inference worker, model warm-up, structured vehicle visibility/ahead predictions and latest raw response publication |
| Sensor pipeline | Buffered front RGB and Semantic LiDAR capture, frame timestamps, collision and lane-invasion events |
| Interprocess communication | File-based latest snapshots, JSON/JSONL predictions, atomic replacement, and producer completion markers |
| Visualization | Native PySide6 dashboard for bird's-eye LiDAR, front RGB, predicted trajectories and VLM output |

The C++ library contains planning and safety primitives developed earlier in the project. These are not currently a mandatory safety gate for learned predictions in the shadow-mode driving path.


### TransFuser-K1 — learned trajectory prediction

TransFuser processes paired camera observations, ego state and route targets to propose future ego-relative poses. The integration samples observations at approximately 2 Hz in the 20 Hz simulator, with the two RGB frames separated by one simulation second. A separate persistent inference process consumes the newest available observation, avoiding an indefinitely growing backlog.

The predicted poses can be visualized and recorded with their source frame, timing and inference latency. The current camera configuration is not yet matched to the model's expected sensor rig, so trajectory quality remains under investigation.

### Qwen-VL — semantic scene understanding

A persistent Qwen3.5-2B vision-language worker loads a LoRA-adapted model once, performs a warm-up, and follows the latest RGB snapshots. The current task is deliberately narrow: identify vehicle visibility and whether a vehicle is ahead, accompanied by a reason.

The worker records structured predictions, raw model output, source frame information and generation latency. Qwen currently provides observational output only; it does not issue vehicle commands. The longer-term goal is to explore high-level behavior reasoning for unusual or ambiguous traffic situations.

### Live dashboard

The PySide6 dashboard provides a frame-stamped diagnostic view of the driving pipeline:

- Ego-centric bird's-eye visualization of Semantic LiDAR points and proposed trajectories.
- Front-facing RGB camera preview.
- Qwen structured predictions and raw model responses.
- TransFuser trajectory coordinates, source frames and inference timing.

Streams update independently and can have different ages. The Semantic LiDAR class labels are privileged CARLA simulator information, not the output of a learned real-world object detector.

## Getting started

### Requirements

- C++20-compatible compiler and CMake 3.20 or newer for the C++ library.
- CARLA 0.9.16, matching Python API, and CARLA navigation agents on `PYTHONPATH`.
- Python environment with PyTorch, NumPy, Pillow, and PySide6.
- A compatible CUDA environment for the learned-model workers.
- TransFuser-K1 evaluation dependencies (including `py123d_garage`), a compatible checkpoint and its accompanying `config.yaml`.
- Qwen3.5-2B inference dependencies (Transformers and Unsloth) and a compatible LoRA adapter. The current Qwen loader requires an adapter.
- A compatible ScenarioRunner checkout and route definition for scenario mode.

Development environment: Ubuntu 24.04 under WSL2, CARLA 0.9.16, and an NVIDIA RTX 3070 Ti (8 GB). Simultaneous model residency and throughput depend on the available GPU memory and environment.

The repository does not currently provide a locked environment file or bundle the model checkpoints, datasets, CARLA installation, ScenarioRunner checkout, or private test sources. Install external dependencies and obtain authorized model artifacts separately. The following commands document the available entry points rather than a one-command installation.

### 1. Build the C++ library

```bash
git clone https://github.com/thickhoctin/vlm_guided_motion_planning.git
cd vlm_guided_motion_planning

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
cmake --build build -j2
```

The build produces the C++ planning library and the CARLA shared-library bridge. The current PID shadow-mode workflow is separate from active C++ planning control.

If the local test sources are available, configure a separate build with `-DBUILD_TESTING=ON` and run CTest. Tests are not currently included in the public-facing source tree, so a clean clone should use `BUILD_TESTING=OFF`.

### 2. Configure CARLA

Start a compatible CARLA server and make sure its RPC port (2000 by default) is reachable. Alternatively, the driver can launch the simulator if `CARLA_EXE` points to the executable accessible from the Python environment.

```bash
export CARLA_HOST=127.0.0.1
# Optional: export CARLA_EXE=/path/to/CarlaUE4.exe
```

### 3. Run the shadow-mode pipeline with ScenarioRunner

Run the commands from the repository root, with the relevant Python environment activated in each terminal. Use a single, fresh, absolute run directory for all processes.

```bash
# Create once, then use this exact path in every terminal.
export RUN_DIR="$PWD/outputs/transfuser_shadow/run_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$RUN_DIR"
echo "$RUN_DIR"
```

In each additional terminal, export `RUN_DIR` using the exact path printed above (do not generate a second timestamp).

**Terminal 1 — TransFuser inference worker**

```bash
export TF_CHECKPOINT=/absolute/path/to/model_2.pth

python -u -m scripts.transfuser_live_shadow \
    --run-dir "$RUN_DIR" \
    --checkpoint "$TF_CHECKPOINT" \
    --device cuda --follow
```

The checkpoint must have its compatible `config.yaml` beside it.

**Terminal 2 — Qwen inference worker**

```bash
export VLM_MODEL_ID=/absolute/path/to/qwen_lora_adapter

python -u -c 'import os; from pathlib import Path; from scripts.qwen_live_shadow import run_qwen_live; run_qwen_live(Path(os.environ["RUN_DIR"]), os.environ["VLM_MODEL_ID"])'
```

Wait for `[QWEN READY]` before starting the driving scenario. Use a separate compatible environment for Qwen if necessary. This worker is currently invoked through its Python function, not a dedicated command-line interface.

**Terminal 3 — Dashboard**

```bash
python -m scripts.live_dashboard --run-dir "$RUN_DIR"
```

**Terminal 4 — CARLA driving scenario**

```bash
export SCENARIO_RUNNER_ROOT=/absolute/path/to/scenario_runner

DRIVE_MODE=scenario \
SCENARIO_RUN_DIR="$RUN_DIR" \
DASHBOARD=1 \
TF_SHADOW_LIVE=1 \
QWEN_SHADOW=1 \
TF_ACTIVE_CONTROL=0 \
python -m scripts.drive_carla_cpp
```

The current scenario entry point expects `srunner/data/routes_town10.xml` and route ID `0` in the ScenarioRunner checkout. Ensure that this route exists in your setup; custom route assets are not bundled here. ScenarioRunner owns the simulation ticks in this mode.

For TransFuser-only experiments, omit the Qwen worker and set `QWEN_SHADOW=0`. To run the classical baseline with dashboard sensors but neither model, set both learned shadow flags to `0` and keep `TF_ACTIVE_CONTROL=0`.

### Run artifacts

The following files are produced in the shared run directory when their corresponding components are enabled:

| File | Purpose |
| --- | --- |
| `latest_rgb.bin` | Latest front-camera frame with metadata |
| `latest_lidar.bin` | Latest Semantic LiDAR scan |
| `samples.jsonl` and `frames/` | Recorded TransFuser observations and paired RGB images |
| `predictions.jsonl` | TransFuser trajectory prediction history |
| `latest_prediction.json` | Latest TransFuser trajectory for visualization or experimental tracking |
| `latest_qwen.json` | Latest Qwen result and inference metadata |
| `qwen_ready` | Qwen model initialization and warm-up completion |
| `producer_done` | Perception producer completion marker |

Runtime outputs are excluded from version control. Use a new run directory for each experiment to avoid mixing recordings or reading stale predictions.

<!-- ## Next phase — TransFuser camera alignment

The immediate priority is to improve input fidelity before additional closed-loop neural driving experiments.

The current front camera is configured in `scripts/sensor_manager.py` with a resolution of 640 × 360, horizontal FOV of 90°, a vehicle-relative mounting position of `(1.5, 0.0, 2.4)` meters and pitch of −10°. These settings were chosen for the CARLA prototype, not verified against TransFuser's training sensor geometry. The observation metadata currently marks the sensor rig as unmatched.

The next phase will:

1. Inspect the checkpoint configuration and upstream sensor specification for the expected camera intrinsics, extrinsics, image dimensions and temporal sampling.
2. Align the CARLA camera mounting position, rotation, field of view, and preprocessing with those assumptions, accounting for coordinate conventions.
3. Verify RGB ordering, resize/crop behavior, normalization, frame spacing and the ego reference point used for navigation and trajectory outputs.
4. Compare predictions before and after calibration on identical routes and controlled scenarios (clear road, curves, intersections and obstacles).
5. Evaluate trajectory geometry, speed consistency, lateral deviation, obstacle clearance, prediction age and repeatability while keeping learned models in shadow mode.

Only after improved prediction quality and independently validated constraints should learned control be promoted beyond experimental tracking. -->

## Limitations and evaluation

- This is a simulator-based research prototype, not production or road-certified autonomous driving software.
- Camera/model domain mismatch is an open issue. Live trajectory prediction does not imply accurate or safe trajectories.
- The current Qwen task is limited in scope and can produce incorrect visual judgments. It is not a safety-critical detector or traffic-rule decision engine.
- A 20 Hz simulation tick rate is not a claim that either learned model runs at 20 Hz; worker inference and sensor/prediction freshness must be measured separately.
- The classical PID baseline is a route follower, not a comprehensive collision avoidance or traffic-rule compliance system.
- Experimental learned tracking exists, but robust closed-loop performance, collision avoidance and generalization have not been established.
- No standardized benchmark or reproducible aggregate success rate is claimed at this stage.

## Technology stack

C++20 · Python · CMake · CARLA · ScenarioRunner · PyTorch · TransFuser-K1 · Qwen3.5-2B · Unsloth · PySide6

## Acknowledgments and licensing

This project builds on the CARLA and ScenarioRunner ecosystems, TransFuser-K1, and Qwen. External libraries, model checkpoints, adapters and datasets remain subject to their respective licenses and usage conditions.

The repository is a research and engineering portfolio project. A repository-wide license has not yet been specified; publication alone does not grant unrestricted rights to reuse or redistribute the source code.

For further information about the fine-tuned Qwen model or questions regarding licensing, please contact me.