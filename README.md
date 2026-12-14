# AetherSafe-3D

**Zero-Heap C++17 & CUDA 3D Safety World Kernel** for real-time spatial tracking, SE(3) ego-motion compensation, and ISO 21448 (SOTIF) deterministic collision risk evaluation.

![AetherSafe-3D Demo](assets/aethersafe_demo.gif)

## Key Features
- **Zero-Heap Deterministic Core:** Real-time safe C++17 kernel (`kernel.hpp`, `kernel.cpp`) engineered with zero dynamic memory allocations during execution.
- **ISO 21448 (SOTIF) Risk & MRM Triggering:** Continuous 3s collision probability estimation, fault isolation, and Minimum Risk Maneuver (MRM) threshold monitoring.
- **SE(3) Lie Group Kinematics:** Exact 3D rigid-body motion compensation (`math_se3.hpp`) for ego-vehicle velocity and angular rate updates.
- **CUDA Occupancy Risk Engine:** GPU-accelerated 3D spatial risk assessment (`cuda_occupancy_risk.cu`) for high-throughput collision avoidance.
- **Clean C ABI Layer:** Cross-language C interface (`aethersafe.h`, `c_api.cpp`) ready for robotics and autonomous driving stacks.

## Repository Structure
```text
├── apps/
│   ├── aethersafe_benchmark.cpp   # Deterministic latency & throughput benchmark
│   └── generate_telemetry.cpp     # Telemetry scenario generator
├── assets/
│   ├── aethersafe_demo.gif        # Live BEV kernel & risk simulation preview
│   └── telemetry_trace.csv        # Sample ego-motion & obstacle trace
├── include/aethersafe/
│   ├── aethersafe.h               # Public C ABI header
│   ├── kernel.hpp                 # SafetyWorldKernel C++17 class definition
│   └── math_se3.hpp               # SE(3) Lie group & matrix operations
├── src/
│   ├── c_api.cpp                  # C ABI wrapper implementation
│   ├── cuda_occupancy_risk.cu     # CUDA 3D occupancy risk kernel
│   └── kernel.cpp                 # Core tracking & SOTIF logic
├── tests/
│   └── test_safety_kernel.cpp     # Safety & determinism verification suite
└── CMakeLists.txt                 # CMake build configuration
```

## Build & Run

```bash
# 1. Clone the repository
git clone https://github.com
cd AetherSafe-3D

# 2. Configure and build
mkdir -p build && cd build
cmake ..
cmake --build . -j

# 3. Run verification tests
ctest --output-on-failure

# 4. Run benchmark and telemetry generator
./aethersafe_benchmark
./generate_telemetry
```

## License
Licensed under the terms of the [LICENSE](LICENSE) file.
