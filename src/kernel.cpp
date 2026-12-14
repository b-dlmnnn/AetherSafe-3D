#include "aethersafe/kernel.hpp"
#include <chrono>
#include <cmath>
#include <algorithm>

namespace aethersafe {

void SafetyWorldKernel::reset() noexcept {
    for (auto& t : tracks_) t = Track{};
    next_id_ = 1; total_obs_ = 0; isolated_faults_ = 0;
}

void SafetyWorldKernel::stepMotion(const as_ego_motion_t& motion) noexcept {
    const double dt = motion.dt_sec;
    Mat<3, 1> v{}, w{};
    v(0,0)=motion.ego_vel_xyz[0]; v(1,0)=motion.ego_vel_xyz[1]; v(2,0)=motion.ego_vel_xyz[2];
    w(0,0)=motion.ego_omega_xyz[0]; w(1,0)=motion.ego_omega_xyz[1]; w(2,0)=motion.ego_omega_xyz[2];
    const SE3 inv_ego = SE3::fromTwist(v, w, dt).inverse();

    Mat<6, 6> Q = Mat<6, 6>::zero();
    for (std::size_t i = 0; i < 3; ++i) { Q(i, i) = 0.12 * dt * dt; Q(i + 3, i + 3) = 1.60 * dt; }

    Mat<6, 6> F = Mat<6, 6>::identity();
    F(0, 3) = dt; F(1, 4) = dt; F(2, 5) = dt;

    Mat<6, 6> R6 = Mat<6, 6>::identity();
    for (std::size_t r = 0; r < 3; ++r)
        for (std::size_t c = 0; c < 3; ++c) { R6(r, c) = inv_ego.R(r, c); R6(r + 3, c + 3) = inv_ego.R(r, c); }

    const Mat<6, 6> M = R6 * F;
    const Mat<6, 6> MT = M.transpose();

    for (auto& tr : tracks_) {
        if (!tr.active) continue;
        Mat<3, 1> p{}, vel{};
        p(0,0)=tr.x(0,0)+tr.x(3,0)*dt; p(1,0)=tr.x(1,0)+tr.x(4,0)*dt; p(2,0)=tr.x(2,0)+tr.x(5,0)*dt;
        vel(0,0)=tr.x(3,0); vel(1,0)=tr.x(4,0); vel(2,0)=tr.x(5,0);

        const Mat<3, 1> p_new = (inv_ego.R * p) + inv_ego.t;
        const Mat<3, 1> v_new = inv_ego.R * vel;
        tr.x(0,0)=p_new(0,0); tr.x(1,0)=p_new(1,0); tr.x(2,0)=p_new(2,0);
        tr.x(3,0)=v_new(0,0); tr.x(4,0)=v_new(1,0); tr.x(5,0)=v_new(2,0);

        tr.P = (M * tr.P * MT) + Q;
        tr.existence_prob *= 0.985;
        if (tr.existence_prob < 0.15) tr.active = false;
    }
}

bool SafetyWorldKernel::ingestObservation(const as_observation_t& obs) noexcept {
    total_obs_++;
    if (obs.snr_db < 4.0) { isolated_faults_++; return false; }

    Mat<3, 1> z{};
    z(0,0)=obs.pos_xyz[0]; z(1,0)=obs.pos_xyz[1]; z(2,0)=obs.pos_xyz[2];
    Mat<3, 3> R_meas{};
    for (std::size_t i = 0; i < 9; ++i) R_meas.m[i] = obs.cov_3x3[i];

    Mat<3, 6> H = Mat<3, 6>::zero();
    H(0,0)=1.0; H(1,1)=1.0; H(2,2)=1.0;
    const Mat<6, 3> HT = H.transpose();

    int best_idx = -1;
    double best_nis = 1e9;
    Mat<3, 3> best_S_inv{};
    Mat<3, 1> best_y{};

    for (std::size_t idx = 0; idx < MAX_TRACKS; ++idx) {
        if (!tracks_[idx].active) continue;
        Mat<3, 1> z_hat{};
        z_hat(0,0)=tracks_[idx].x(0,0); z_hat(1,0)=tracks_[idx].x(1,0); z_hat(2,0)=tracks_[idx].x(2,0);
        const Mat<3, 1> y = z - z_hat;
        Mat<3, 3> S = R_meas;
        for (std::size_t r = 0; r < 3; ++r)
            for (std::size_t c = 0; c < 3; ++c) S(r, c) += tracks_[idx].P(r, c);

        Mat<3, 3> S_inv{};
        if (!invert3x3(S, S_inv)) continue;
        const double nis = (y.transpose() * S_inv * y)(0, 0);
        if (nis < best_nis) { best_nis = nis; best_idx = static_cast<int>(idx); best_S_inv = S_inv; best_y = y; }
    }

    constexpr double CHI2_GATE = 11.345;
    if (best_idx >= 0 && best_nis <= CHI2_GATE) {
        Track& tr = tracks_[static_cast<std::size_t>(best_idx)];
        const Mat<6, 3> K = tr.P * HT * best_S_inv;
        tr.x = tr.x + (K * best_y);
        const Mat<6, 6> I_KH = Mat<6, 6>::identity() - (K * H);
        tr.P = (I_KH * tr.P * I_KH.transpose()) + (K * R_meas * K.transpose());
        tr.existence_prob = std::min(0.999, tr.existence_prob + 0.16);
        return true;
    }

    if (best_idx >= 0 && best_nis > CHI2_GATE && best_nis < 90.0) {
        tracks_[static_cast<std::size_t>(best_idx)].fault_strikes++;
        isolated_faults_++;
        return false;
    }

    for (auto& tr : tracks_) {
        if (!tr.active) {
            tr = Track{}; tr.id = next_id_++; tr.active = true;
            tr.x(0,0)=z(0,0); tr.x(1,0)=z(1,0); tr.x(2,0)=z(2,0);
            tr.P = Mat<6, 6>::identity() * 2.0; tr.existence_prob = 0.65;
            return true;
        }
    }
    return false;
}

double SafetyWorldKernel::computeCollisionProb3s(const Track& tr, double ego_speed_mps) const noexcept {
    double max_p = 0.0;
    for (int step = 1; step <= 15; ++step) {
        const double t = step * 0.2;
        const double rx = tr.x(0,0) + (tr.x(3,0) - ego_speed_mps) * t;
        const double ry = tr.x(1,0) + tr.x(4,0) * t;
        const double vx = std::max(0.6, tr.P(0,0) + tr.P(3,3) * t * t + 4.5);
        const double vy = std::max(0.4, tr.P(1,1) + tr.P(4,4) * t * t + 1.8);
        const double p = tr.existence_prob * std::exp(-0.5 * ((rx*rx)/vx + (ry*ry)/vy));
        if (p > max_p) max_p = p;
    }
    return std::clamp(max_p, 0.0, 1.0);
}

void SafetyWorldKernel::evaluate(double ego_speed_mps, as_diagnostics_t& diag) noexcept {
    const auto t0 = std::chrono::steady_clock::now();
    diag = as_diagnostics_t{};
    for (auto& tr : tracks_) {
        if (!tr.active) continue;
        diag.active_objects++;
        tr.collision_prob_3s = computeCollisionProb3s(tr, ego_speed_mps);
        if (tr.collision_prob_3s > diag.max_collision_prob) diag.max_collision_prob = tr.collision_prob_3s;
    }
    diag.isolated_faults = isolated_faults_;
    const double fault_rate = (total_obs_ > 0) ? (static_cast<double>(isolated_faults_) / total_obs_) : 0.0;
    diag.integrity_score = std::clamp(1.0 - 0.85 * fault_rate, 0.0, 1.0);

    if (diag.max_collision_prob > 0.72 || diag.integrity_score < 0.55) diag.status = AS_SAFETY_CRITICAL_MRM;
    else if (isolated_faults_ > 0) diag.status = AS_SAFETY_SENSOR_ISOLATED;
    else diag.status = AS_SAFETY_NOMINAL;

    const auto t1 = std::chrono::steady_clock::now();
    diag.cycle_latency_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
}

std::size_t SafetyWorldKernel::exportObjects(as_tracked_object_t* out, std::size_t max_count) const noexcept {
    if (!out || max_count == 0) return 0;
    std::size_t n = 0;
    for (const auto& tr : tracks_) {
        if (!tr.active || n >= max_count) continue;
        as_tracked_object_t obj{};
        obj.id = tr.id;
        for (std::size_t i = 0; i < 6; ++i) obj.state_6d[i] = tr.x(i, 0);
        obj.pos_std_xyz[0] = std::sqrt(std::max(0.0, tr.P(0,0)));
        obj.pos_std_xyz[1] = std::sqrt(std::max(0.0, tr.P(1,1)));
        obj.pos_std_xyz[2] = std::sqrt(std::max(0.0, tr.P(2,2)));
        obj.existence_prob = tr.existence_prob;
        obj.collision_prob_3s = tr.collision_prob_3s;
        obj.fault_strikes = tr.fault_strikes;
        out[n++] = obj;
    }
    return n;
}

} // namespace aethersafe
