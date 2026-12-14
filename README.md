# AetherSafe-3D

**Zero-Heap C++17 & CUDA 3D Safety World Kernel** for real-time spatial tracking, SE(3) ego-motion compensation, and ISO 21448 (SOTIF) deterministic occupancy risk evaluation.

![AetherSafe-3D Demo](assets/aethersafe_demo.gif)

## Key Features
- **Zero-Heap Deterministic Core:** Real-time safe C++17 architecture (`kernel.hpp`, `kernel.cpp`) designed without dynamic memory allocations during execution.
- **ISO 21448 (SOTIF) Risk & MRM Triggering:** Continuous 3s collision probability estimation and Minimum Risk Maneuver (MRM) threshold monitoring.
- **SE(3) Lie Group Kinematics:** Exact 3D rigid-body motion compensation (`math_se3.hpp`) for ego-vehicle velocity and angular rate updates.
- **CUDA Occupancy Risk Engine:** GPU-accelerated 3D spatial risk assessment (`cuda_occupancy_risk.cu`) for high-throughput collision avoidance.
- **Clean C API:** Cross-language integration layer (`aethersafe.h`, `c_api.cpp`) ready for robotics and autonomous systems pipelines.

## Repository Structure
```text
├── apps/                  # Demo applications & telemetry runners
├── assets/                # Simulation visuals (aethersafe_demo.gif) & telemetry traces
├── include/aethersafe/    # Public C/C++ headers (aethersafe.h, kernel.hpp, math_se3.hpp)
├── src/                   # Core kernel, C API, and CUDA implementation
├── tests/                 # Unit & safety kernel verification tests
└── CMakeLists.txt         # CMake build configuration
```

## Build & Run
```bash
mkdir -p build && cd build
cmake ..
cmake --build . -j
ctest --output-on-failure
```

## License
Licensed under the terms of the [LICENSE](LICENSE) file.
