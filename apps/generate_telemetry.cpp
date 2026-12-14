#include "aethersafe/aethersafe.h"
#include <cstdio>
#include <vector>
#include <cmath>

// Exports real-time kernel telemetry (covariance, Chi-Square faults, 3s collision risk) to CSV
int main() {
    std::vector<uint8_t> arena(as_kernel_required_bytes());
    as_kernel_t* k = as_kernel_init(arena.data(), arena.size());

    FILE* fp = std::fopen("assets/telemetry_trace.csv", "w");
    std::fprintf(fp, "step,time_s,ego_speed,obj_x,obj_y,std_x,std_y,collision_prob_3s,integrity_score,isolated_faults,status\n");

    const double dt = 0.05;
    for (int step = 0; step < 80; ++step) {
        const double t = step * dt;
        const double ego_v = 30.0; // 108 km/h highway cruise
        as_ego_motion_t motion{dt, {ego_v, 0.0, 0.0}, {0.0, 0.0, 0.0}};
        as_kernel_step_motion(k, &motion);

        // Scenario: Highway cut-in vehicle + heavy fog/camera glare fault burst between t=1.2s..2.4s
        const double target_x = 62.0 - step * 0.42;
        const double target_y = (step < 45) ? (3.6 - step * 0.078) : 0.08;

        as_observation_t lidar{AS_SENSOR_LIDAR_3D, {target_x, target_y, 0.0}, {0.04,0,0, 0,0.04,0, 0,0,0.04}, 23.5};
        as_observation_t radar{AS_SENSOR_RADAR_4D, {target_x + 0.08, target_y - 0.04, 0.0}, {0.14,0,0, 0,0.18,0, 0,0,0.18}, 19.2};
        as_kernel_ingest(k, &lidar);
        as_kernel_ingest(k, &radar);

        // Inject severe camera glare / fog ghost anomalies
        if (step >= 20 && step <= 48 && step % 2 == 0) {
            as_observation_t faulty_cam{AS_SENSOR_CAMERA_3D, {target_x - 4.2, target_y + 2.4, 0.0}, {0.25,0,0, 0,0.25,0, 0,0,0.25}, 2.2};
            as_kernel_ingest(k, &faulty_cam);
        }

        as_diagnostics_t diag{};
        as_kernel_evaluate(k, ego_v, &diag);

        as_tracked_object_t objs[8]{};
        size_t n = as_kernel_get_objects(k, objs, 8);
        if (n > 0) {
            std::fprintf(fp, "%d,%.2f,%.1f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%u,%d\n",
                         step, t, ego_v, objs[0].state_6d[0], objs[0].state_6d[1],
                         objs[0].pos_std_xyz[0], objs[0].pos_std_xyz[1],
                         objs[0].collision_prob_3s, diag.integrity_score,
                         diag.isolated_faults, static_cast<int>(diag.status));
        }
    }
    std::fclose(fp);
    std::printf("[OK] Generated 80-step real kernel telemetry trace -> assets/telemetry_trace.csv\n");
    return 0;
}
