#include "aethersafe/aethersafe.h"
#include <chrono>
#include <cstdio>
#include <vector>

int main() {
    std::vector<uint8_t> static_pool(as_kernel_required_bytes());
    as_kernel_t* kernel = as_kernel_init(static_pool.data(), static_pool.size());

    std::printf("=== AetherSafe-3D Deterministic Safety & World Kernel Benchmark ===\n");
    std::printf("Pre-allocated Static Footprint: %zu bytes (Zero runtime heap allocation)\n\n", as_kernel_required_bytes());

    constexpr int TOTAL_CYCLES = 10000;
    const auto t_start = std::chrono::high_resolution_clock::now();

    as_diagnostics_t last_diag{};
    for (int c = 0; c < TOTAL_CYCLES; ++c) {
        as_ego_motion_t motion{0.05, {30.0, 0.0, 0.0}, {0.0, 0.0, 0.01}};
        as_kernel_step_motion(kernel, &motion);

        const double dist_x = 55.0 - (c % 40) * 0.85;
        const double lat_y  = 3.2 - (c % 40) * 0.08;

        as_observation_t lidar{AS_SENSOR_LIDAR_3D, {dist_x, lat_y, 0.0}, {0.05,0,0, 0,0.05,0, 0,0,0.05}, 22.0};
        as_observation_t radar{AS_SENSOR_RADAR_4D, {dist_x + 0.1, lat_y - 0.05, 0.0}, {0.15,0,0, 0,0.20,0, 0,0,0.20}, 18.5};
        as_kernel_ingest(kernel, &lidar);
        as_kernel_ingest(kernel, &radar);

        if (c % 25 == 0) {
            as_observation_t glare_fault{AS_SENSOR_CAMERA_3D, {dist_x - 3.5, lat_y + 2.1, 0.0}, {0.2,0,0, 0,0.2,0, 0,0,0.2}, 2.1};
            as_kernel_ingest(kernel, &glare_fault);
        }

        as_kernel_evaluate(kernel, 30.0, &last_diag);
    }

    const auto t_end = std::chrono::high_resolution_clock::now();
    const double total_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
    const double avg_us = (total_ms * 1000.0) / TOTAL_CYCLES;

    std::printf("Executed %d full fusion + SE(3) + Joseph-Covariance + SOTIF risk cycles\n", TOTAL_CYCLES);
    std::printf("Total Wall Time   : %.2f ms\n", total_ms);
    std::printf("Mean Cycle Latency: %.2f us (%.0f Hz throughput)\n", avg_us, 1e6 / avg_us);
    std::printf("Isolated Faults   : %u | Max 3s Collision Prob: %.2f | Integrity: %.2f\n",
                last_diag.isolated_faults, last_diag.max_collision_prob, last_diag.integrity_score);
    return 0;
}
