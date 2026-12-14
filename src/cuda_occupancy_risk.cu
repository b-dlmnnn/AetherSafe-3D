#include <cuda_runtime.h>
#include <math.h>
#include <stdint.h>

extern "C" {

// GPU-accelerated 4D Spatio-Temporal Occupancy & Collision Risk Field Kernel
// Evaluates probabilistic Gaussian risk across a 160m x 64m BEV grid over 3.0s horizon
__global__ void compute_bev_risk_kernel(
    const double* __restrict__ states_6d,   // [N * 6] -> px, py, pz, vx, vy, vz
    const double* __restrict__ pos_std_xyz, // [N * 3] -> sx, sy, sz
    const double* __restrict__ exist_prob,  // [N]
    int num_objects,
    double ego_speed_mps,
    int grid_x,
    int grid_y,
    double cell_size_m,
    double* __restrict__ out_risk_grid      // [grid_x * grid_y]
) {
    int gx = blockIdx.x * blockDim.x + threadIdx.x;
    int gy = blockIdx.y * blockDim.y + threadIdx.y;
    if (gx >= grid_x || gy >= grid_y) return;

    double cell_x = (gx + 0.5) * cell_size_m;
    double cell_y = ((gy - grid_y * 0.5) + 0.5) * cell_size_m;

    double max_cell_risk = 0.0;
    for (int i = 0; i < num_objects; ++i) {
        double p_exist = exist_prob[i];
        if (p_exist < 0.15) continue;

        double px = states_6d[i * 6 + 0];
        double py = states_6d[i * 6 + 1];
        double vx = states_6d[i * 6 + 3];
        double vy = states_6d[i * 6 + 4];
        double sx = fmax(0.5, pos_std_xyz[i * 3 + 0]);
        double sy = fmax(0.4, pos_std_xyz[i * 3 + 1]);

        for (int step = 0; step <= 15; ++step) {
            double t = step * 0.2;
            double pred_x = px + (vx - ego_speed_mps) * t;
            double pred_y = py + vy * t;

            double var_x = (sx * sx) + 0.35 * t * t + 1.8;
            double var_y = (sy * sy) + 0.20 * t * t + 0.9;

            double dx = cell_x - pred_x;
            double dy = cell_y - pred_y;
            double prob = p_exist * exp(-0.5 * ((dx * dx) / var_x + (dy * dy) / var_y));
            if (prob > max_cell_risk) max_cell_risk = prob;
        }
    }
    out_risk_grid[gx * grid_y + gy] = fmin(1.0, max_cell_risk);
}

void launch_cuda_bev_risk_field(
    const double* d_states_6d, const double* d_pos_std, const double* d_exist_prob,
    int num_objects, double ego_speed_mps, int grid_x, int grid_y, double cell_size_m,
    double* d_out_risk_grid, cudaStream_t stream
) {
    dim3 block(16, 16);
    dim3 grid((grid_x + block.x - 1) / block.x, (grid_y + block.y - 1) / block.y);
    compute_bev_risk_kernel<<<grid, block, 0, stream>>>(
        d_states_6d, d_pos_std, d_exist_prob, num_objects, ego_speed_mps,
        grid_x, grid_y, cell_size_m, d_out_risk_grid
    );
}

}
