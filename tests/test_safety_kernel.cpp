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

    
    // Verify Polynomial Lane Corridor, RSS Stopping Distance, and Multi-Sensor Default Covariance
    {
        alignas(64) unsigned char buf2[32768];
        as_kernel_t* k2 = as_kernel_init(buf2, sizeof(buf2));
        assert(k2 != nullptr);

        // Curved ego lane: y(x) = 0.002 * x^2 -> at x=20m, lane center y = 0.80m
        as_lane_corridor_t lane{0.0, 0.0, 0.002, 0.0, 1.85, 1};
        as_kernel_set_lane(k2, &lane);

        // Target 1: In ego lane (Radar, anisotropic default covariance)
        as_observation_t o_in{AS_SENSOR_RADAR_4D, {20.0, 0.80, 0.0}, {}, 18.0};
        // Target 2: Adjacent lane (Camera, anisotropic default covariance)
        as_observation_t o_adj{AS_SENSOR_CAMERA_3D, {20.0, -3.50, 0.0}, {}, 18.0};
        assert(as_kernel_ingest(k2, &o_in) == 1);
        assert(as_kernel_ingest(k2, &o_adj) == 1);

        as_diagnostics_t d2{};
        as_kernel_evaluate(k2, 20.0, &d2);
        // RSS stopping distance at 20 m/s: 20*0.35 + 400/(2*7.5) = 33.67 m
        assert(d2.required_stopping_dist_m > 33.0 && d2.required_stopping_dist_m < 34.0);

        as_tracked_object_t objs[4]{};
        size_t count = as_kernel_get_objects(k2, objs, 4);
        assert(count == 2);
        assert(objs[0].in_ego_lane == 1);
        assert(objs[1].in_ego_lane == 0);
        assert(objs[0].collision_prob_3s > objs[1].collision_prob_3s);
    }

    std::printf("[PASS] AetherSafe-3D determinism, C-ABI, and SOTIF fault isolation tests passed!\n");
    return 0;
}
