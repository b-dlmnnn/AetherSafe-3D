#ifndef AETHERSAFE_H
#define AETHERSAFE_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef enum { AS_SENSOR_CAMERA_3D = 0, AS_SENSOR_LIDAR_3D = 1, AS_SENSOR_RADAR_4D = 2 } as_sensor_type_t;
typedef enum { AS_SAFETY_NOMINAL = 0, AS_SAFETY_SENSOR_ISOLATED = 1, AS_SAFETY_CRITICAL_MRM = 2 } as_safety_status_t;

typedef struct { as_sensor_type_t sensor; double pos_xyz[3]; double cov_3x3[9]; double snr_db; } as_observation_t;
typedef struct { double dt_sec; double ego_vel_xyz[3]; double ego_omega_xyz[3]; } as_ego_motion_t;
typedef struct { double c0; double c1; double c2; double c3; double half_width_m; uint8_t valid; } as_lane_corridor_t;
typedef struct { uint32_t id; double state_6d[6]; double pos_std_xyz[3]; double existence_prob; double collision_prob_3s; uint32_t fault_strikes; uint8_t in_ego_lane; } as_tracked_object_t;
typedef struct { as_safety_status_t status; double integrity_score; uint32_t active_objects; uint32_t isolated_faults; double max_collision_prob; double required_stopping_dist_m; double cycle_latency_us; } as_diagnostics_t;
typedef struct as_kernel_context as_kernel_t;

size_t as_kernel_required_bytes(void);
as_kernel_t* as_kernel_init(void* preallocated_buffer, size_t buffer_size);
void as_kernel_set_lane(as_kernel_t* ctx, const as_lane_corridor_t* lane);
void as_kernel_step_motion(as_kernel_t* ctx, const as_ego_motion_t* motion);
int  as_kernel_ingest(as_kernel_t* ctx, const as_observation_t* obs);
void as_kernel_evaluate(as_kernel_t* ctx, double ego_speed_mps, as_diagnostics_t* out_diag);
size_t as_kernel_get_objects(const as_kernel_t* ctx, as_tracked_object_t* out_array, size_t max_count);

#ifdef __cplusplus
}
#endif
#endif
