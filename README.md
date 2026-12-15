# AetherSafe-3D

**Zero-Dependency, Caller-Buffer C++17 & CUDA 3D Spatial Tracking & Deterministic Safety Kernel** for SE(3) ego-motion compensation, Joseph-form covariance filtering, occlusion blind-spot modeling, and surface-aware collision risk evaluation.

> **Disclaimer:** Research & engineering prototype. Risk indicators, friction models, and thresholds are illustrative and inspired by ISO 21448 (SOTIF) and RSS concepts; this software is **not** certified for production automotive deployment.

![AetherSafe-3D nuScenes Replay](assets/nuscenes_demo.gif?v=2?v=2)

*Visual replay on **nuScenes v1.0-mini (`scene-0061`)**: Front camera (`CAM_FRONT`, left), ego-frame BEV physics guard showing wet-asphalt RSS stopping line (`Wet μ=0.51`, yellow dotted) and roadside truck blind-spot shadow cones (orange dashed, center), alongside real-time lane & occlusion ghost risk curves (`1.97 µs` mean latency, right).*

## Measured Performance & Memory Footprint

Measured on **Apple Silicon (Clang 17, `-O3`)** using static caller-supplied memory (**23,568 bytes** fixed state buffer, zero external runtime dependencies):

| Benchmark / Workload | Scope Measured | Mean Latency | Throughput | Memory Footprint | Notes |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **Full Kernel Cycle** (`aethersafe_benchmark`) | `stepMotion` (SE(3)) + `ingestObservation` (Joseph-Cov) + `evaluate` (10,000 iterations) | **1.42 µs** | **701,908 Hz** | **23,568 B** (Static) | End-to-end single-object cycle |
| **Risk Evaluation Step** (`nuScenes scene-0061`) | `as_kernel_evaluate()` per keyframe (38 frames, up to 10 tracked objects) | **0.05 µs** | **> 18 MHz** | **23,568 B** (Static) | Evaluation call only (excludes I/O) |

## Technical Architecture (100% Deterministic Physics & Geometry — Zero AI Dependency)
- **Caller-Supplied Static Memory (Zero-Heap Design):** Core C++17 engine (`kernel.hpp`, `kernel.cpp`) operates inside a caller-provided aligned buffer (`as_kernel_init`) without `new`/`malloc` during steady-state execution.
- **Vision-Physics Consistency & Dropout Coasting:** Cross-checks perception updates against SE(3) rigid-body kinematics and Mahalanobis (`chi-square`) gating to reject unphysical ghost jumps while coasting verified physical targets through brief detector dropouts.
- **Experimental NLOS Penumbra & Headlight Corner Cue (`penumbra_radar.hpp` / `as_kernel_ingest_penumbra`):** Inspired by passive corner-camera radiometry (Bouman et al., *Turning Corners into Cameras*, ICCV 2017), tracks `0.3%–2%` temporal luminance shifts on visible road strips using Anscombe variance stabilization, 3-tap temporal median filtering, and a `0.8–15.0 m/s` directional velocity search band as a secondary speed-capping cue in zero-heap C++17.
- **Occlusion Blind-Spot & Ghost Hazard Guard (`computeOcclusionGhostRisk`):** Models blind-spot shadow zones behind stopped/slow roadside vehicles and computes safe approach speed limits (`recommended_max_speed_mps`) against occluded pedestrian emergence.
- **Surface-Aware Friction & RSS Stopping Envelope (`as_kernel_set_surface`):** Derates effective tire-road friction (`μ`) under wet/icy conditions or high specular road glare and dynamically scales physical stopping distance ($d_{\text{stop}} = v t_{\text{react}} + \frac{v^2}{2 \mu g}$).
- **Polynomial Lane Corridor & Multi-Sensor R-Matrices:** Cubic lane-center modeling ($y(x) = c_0 + c_1 x + c_2 x^2 + c_3 x^3$) paired with anisotropic noise covariance models for Camera, LiDAR, and Radar.
- **CUDA Volumetric Risk Kernel & Zero-Dependency C ABI:** Parallel 3D occupancy grid risk evaluation (`cuda_occupancy_risk.cu`) and pure C interface (`aethersafe.h`, `c_api.cpp`).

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

## Experimental Scope & Physical Limitations
- **Latency Boundary:** Reported `~1.97 µs` C++17 cycle times measure deterministic state estimation (`as_kernel_evaluate`) and `128-bin` 1D road luminance ingestion; full-frame image decoding and ROI downsampling occur upstream in the vision/ISP pipeline.
- **NLOS Corner Cue Constraints:** Passive penumbra and headlight-glow cues are experimental secondary risk indicators. Performance depends on directional lighting (sunlight, streetlights, or vehicle headlights) and can degrade under diffuse overcast skies, severe vehicle pitch/vibration, or textured road surfaces.
