# AetherSafe-3D

**Zero-Dependency, Caller-Buffer C++17 & CUDA 3D Spatial Tracking & Risk Evaluation Kernel** for real-time SE(3) ego-motion compensation, Joseph-form covariance filtering, polynomial lane corridor gating, and SOTIF-inspired collision risk estimation.

> **Disclaimer:** Research & engineering prototype. Risk indicators and thresholds are illustrative and inspired by ISO 21448 (SOTIF) concepts; this software is **not** certified for production automotive deployment.

![AetherSafe-3D nuScenes Replay](assets/nuscenes_demo.gif)

*Visual replay on **nuScenes v1.0-mini (`scene-0061`)**: Front camera (`CAM_FRONT`, left) alongside ego-frame BEV filtering driven by nuScenes ground-truth 3D object annotations (center) and per-step kernel evaluation metrics (right).*

## Measured Performance & Memory Footprint

Measured on **Apple Silicon (Clang 17, `-O3`)** using static caller-supplied memory (**23,568 bytes** fixed state buffer, zero external runtime dependencies):

| Benchmark / Workload | Scope Measured | Mean Latency | Throughput | Memory Footprint | Notes |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **Full Kernel Cycle** (`aethersafe_benchmark`) | `stepMotion` (SE(3)) + `ingestObservation` (Joseph-Cov) + `evaluate` (10,000 iterations) | **1.42 µs** | **701,908 Hz** | **23,568 B** (Static) | End-to-end single-object cycle |
| **Risk Evaluation Step** (`nuScenes scene-0061`) | `as_kernel_evaluate()` per keyframe (38 frames, up to 10 tracked objects) | **0.05 µs** | **> 18 MHz** | **23,568 B** (Static) | Evaluation call only (excludes I/O) |

## Technical Architecture
- **Caller-Supplied Static Memory (Zero-Heap Design):** Core C++17 engine (`kernel.hpp`, `kernel.cpp`) operates inside a caller-provided aligned buffer (`as_kernel_init`) without `new`/`malloc` during steady-state execution.
- **SE(3) Lie Group Kinematics & Joseph-Form Filter:** Rigid-body ego-motion compensation (`math_se3.hpp`) paired with Joseph-form covariance updates and sensor-modality anisotropic noise models (Camera / LiDAR / Radar).
- **Polynomial Lane Corridor & RSS Kinematic Envelope:** Cubic lane-center modeling ($y(x) = c_0 + c_1 x + c_2 x^2 + c_3 x^3$) to distinguish in-lane hazards from adjacent-lane traffic, combined with physical stopping-distance evaluation ($d_{\text{stop}} = v t_{\text{react}} + \frac{v^2}{2a_{\max}}$).
- **SOTIF-Inspired Risk & Anomaly Indicators:** Constant-velocity 3-second collision probability estimation, chi-square innovation gating, and configurable illustrative risk thresholds.
- **CUDA Volumetric Risk Kernel:** Parallel 3D occupancy grid risk evaluation (`cuda_occupancy_risk.cu`) for GPU-accelerated spatial queries.
- **Zero-Dependency C ABI:** Pure standard-library C/C++ interface (`aethersafe.h`, `c_api.cpp`) for integration into C++, Python, Rust, or ROS 2 pipelines.

## Build & Run

```bash
# 1. Clone the repository
git clone https://github.com/b-dlmnnn/AetherSafe-3D.git
cd AetherSafe-3D

# 2. Configure and build (Zero external dependencies required)
mkdir -p build && cd build
cmake ..
cmake --build . -j

# 3. Run unit & numerical verification tests
ctest --output-on-failure

# 4. Run cycle benchmark & synthetic telemetry generator
./aethersafe_benchmark
./generate_telemetry
```

## Dataset Attribution & License
- **nuScenes Visualization:** Replay frames use the [nuScenes v1.0-mini](https://nuscenes.org) dataset by Motional (CC BY-NC-SA 4.0). BEV bounding boxes shown in the replay are sourced from nuScenes ground-truth annotations to validate filter kinematics and latency rather than 3D object detector accuracy.
- **Code License:** Licensed under the terms of the [LICENSE](LICENSE) file.
