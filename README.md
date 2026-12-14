# AetherSafe-3D

**Zero-Dependency, Zero-Heap C++17 & CUDA 3D Safety World Kernel** for real-time spatial object tracking, SE(3) ego-motion compensation, and ISO 21448 (SOTIF) deterministic collision risk evaluation.

![AetherSafe-3D nuScenes Demo](assets/aethersafe_demo.gif?v=2)

## Empirical Performance & Validation Benchmarks

All metrics below are measured directly from the compiled C++17 safety kernel (`-O3`) with **zero external runtime dependencies** and **zero dynamic heap allocations** during execution:

| Evaluation Suite | Workload / Dataset | Mean Latency | Throughput | Memory Footprint | Integrity / Fault Isolation |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Synthetic Stress Benchmark** (`aethersafe_benchmark`) | 10,000 full cycles (SE(3) + Joseph-Cov + SOTIF) | **1.42 µs** | **701,908 Hz** | **23,568 B** (Static) | `0.94` score / `1,400` faults isolated |
| **Real-World Urban Driving** (`nuScenes v1.0-mini`) | `scene-0061` (38 keyframes, multi-object BEV + `CAM_FRONT`) | **0.05 µs** | **> 18 MHz** (eval) | **23,568 B** (Static) | Nominal SOTIF compliance |

## Core Architecture
- **Zero-Dependency & Zero-Heap Determinism:** Pure C++17 standard library implementation (`kernel.hpp`, `kernel.cpp`) operating entirely within a caller-supplied pre-allocated buffer—eliminating `malloc`/`new` jitter for safety-critical automotive targets.
- **ISO 21448 (SOTIF) Risk & MRM Triggering:** Continuous 3-second collision probability estimation, sensor fault isolation, and Minimum Risk Maneuver (MRM) threshold monitoring.
- **SE(3) Lie Group Kinematics:** Exact 3D rigid-body ego-motion compensation (`math_se3.hpp`) with Joseph-form covariance updates for numerical stability.
- **CUDA Occupancy Risk Engine:** GPU-accelerated 3D spatial risk assessment (`cuda_occupancy_risk.cu`) for parallel volumetric hazard evaluation.
- **Clean C ABI Layer:** Cross-language C interface (`aethersafe.h`, `c_api.cpp`) for seamless integration into C++, Python, Rust, or ROS 2 autonomy stacks.

## Build & Run

```bash
# 1. Clone the repository
git clone https://github.com/b-dlmnnn/AetherSafe-3D.git
cd AetherSafe-3D

# 2. Configure and build (Zero external dependencies required)
mkdir -p build && cd build
cmake ..
cmake --build . -j

# 3. Run deterministic verification tests
ctest --output-on-failure

# 4. Run real-time benchmark & telemetry generator
./aethersafe_benchmark
./generate_telemetry
```

## License
Licensed under the terms of the [LICENSE](LICENSE) file.
