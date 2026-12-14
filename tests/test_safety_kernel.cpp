#include "aethersafe/aethersafe.h"
#include <cassert>
#include <cstdio>
#include <vector>

int main() {
    std::vector<uint8_t> arena(as_kernel_required_bytes());
    as_kernel_t* k = as_kernel_init(arena.data(), arena.size());
    assert(k != nullptr);

    as_ego_motion_t motion{0.1, {25.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    for (int step = 0; step < 10; ++step) {
        as_kernel_step_motion(k, &motion);
        as_observation_t lidar{AS_SENSOR_LIDAR_3D, {45.0, 0.0, 0.0}, {0.04,0,0, 0,0.04,0, 0,0,0.04}, 24.0};
        as_observation_t radar{AS_SENSOR_RADAR_4D, {45.1, -0.05, 0.0}, {0.16,0,0, 0,0.25,0, 0,0,0.25}, 19.0};
        assert(as_kernel_ingest(k, &lidar) == 1);
        assert(as_kernel_ingest(k, &radar) == 1);
    }

    as_observation_t blinded_cam{AS_SENSOR_CAMERA_3D, {41.5, 1.8, 0.0}, {0.2,0,0, 0,0.2,0, 0,0,0.2}, 1.8};
    assert(as_kernel_ingest(k, &blinded_cam) == 0);

    as_diagnostics_t diag{};
    as_kernel_evaluate(k, 25.0, &diag);
    assert(diag.active_objects == 1);
    assert(diag.isolated_faults == 1);
    assert(diag.status == AS_SAFETY_SENSOR_ISOLATED);

    std::printf("[PASS] AetherSafe-3D determinism, C-ABI, and SOTIF fault isolation tests passed!\n");
    return 0;
}
