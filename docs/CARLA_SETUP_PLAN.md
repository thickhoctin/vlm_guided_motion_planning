# CARLA 3D Simulator — Planned Setup and Acceptance

**Status: Not installed or verified in this project.** No CARLA simulation results exist yet. This is an installation plan, not proof of working integration.

## Chosen starting stack

- Windows host: CARLA **0.9.16** packaged Unreal Engine 4 simulator (chosen to be more realistic for 8 GB VRAM than UE5-line builds).
- WSL2 Ubuntu 24.04: Python 3.11 CARLA client in a **separate** environment, C++20/CMake compiler toolchain.
- GPU: NVIDIA RTX 3070 Ti (8 GB); monitor GPU memory, GPU contention, and frame latency.
- Preserve the original material-aware project and its Conda environment.

## Planned step-by-step acceptance

1. Verify Windows GPU driver, free disk, available RAM and exact packaged CARLA version. Prefer official CARLA release/build documentation for the chosen version.
2. Install/extract the packaged simulator on Windows; boot with reduced graphics settings and a known map/town.
3. In WSL2 create a project-specific Python environment; install a CARLA Python client version compatible with the packaged server and Python ABI. Verify with `python -c "import carla; print(carla.__file__)"`.
4. Check Windows ↔ WSL networking and server RPC/streaming ports (default CARLA RPC 2000, streaming commonly 2001). In NAT WSL2 networking, the Windows host may need an explicit IP; do not assume `localhost` works in every configuration.
5. Connect client, inspect server/client versions, load one town, spawn one ego vehicle and perform a controlled synchronous tick. Keep one tick authority.
6. Attach a low-resolution front RGB camera (start at 640×360 or similar), retrieve one image and verify timestamp and image format; save only small test artifacts.
7. Drive one simple route with the simulator-provided reference behavior/controller, then substitute our own C++ planner/controller later. Do not claim planner integration at this step.
8. Log environment versions, server launch flags, client connection parameters, frames-per-second and memory observations before changing performance settings.

## Risk controls

- Rendering and VLM inference on the same 8 GB GPU can cause OOM/latency contention. Start by running the VLM on **recorded** CARLA frames.
- CARLA no-rendering mode is unsuitable for RGB camera experiments.
- FPS in simulation is not the same as hard real-time planning latency.
- Do not feed simulator future/privileged object states into a camera-only VLM benchmark; oracle-perception runs must be labeled.
- Avoid simulator upgrades and SUMO integration during first core-planner lessons.

## Success gate

A reproducible checklist with version info, a startup command, a successful client/server handshake, one synced ego state and one timestamped camera frame. Only then mark CARLA setup passed.

Useful project links: CARLA docs `https://carla.readthedocs.io/`; CARLA GitHub `https://github.com/carla-simulator/carla`. Verify exact binary and wheel compatibility on installation day.
