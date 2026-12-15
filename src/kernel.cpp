#include "aethersafe/kernel.hpp"
#include <chrono>
#include <cmath>
#include <algorithm>

namespace aethersafe {

void SafetyWorldKernel::reset() noexcept {
    for (auto& t : tracks_) t = Track{};
    lane_ = as_lane_corridor_t{0.0, 0.0, 0.0, 0.0, 1.85, 0};
    surface_ = as_road_surface_t{AS_SURFACE_DRY, 0.85, 0.0};
    penumbra_radar_.reset();
    last_penumbra_prob_ = 0.0;
    next_id_ = 1; total_obs_ = 0; isolated_faults_ = 0;
}

void SafetyWorldKernel::setLaneCorridor(const as_lane_corridor_t& lane) noexcept {
    lane_ = lane;
}

void SafetyWorldKernel::setRoadSurface(const as_road_surface_t& surface) noexcept {
    surface_ = surface;
}

double SafetyWorldKernel::evalLaneCenterY(double x) const noexcept {
    if (!lane_.valid) return 0.0;
    const double x2 = x * x;
    return lane_.c0 + lane_.c1 * x + lane_.c2 * x2 + lane_.c3 * x2 * x;
}

double SafetyWorldKernel::computeEffectiveFriction() const noexcept {
    double base_mu = surface_.friction_mu;
    if (base_mu <= 0.05) {
        if (surface_.condition == AS_SURFACE_ICE_SNOW) base_mu = 0.22;
        else if (surface_.condition == AS_SURFACE_WET) base_mu = 0.52;
        else base_mu = 0.85;
    }
    // Specular glare on road surface indicates water film / black ice risk -> derate friction
    const double glare_penalty = std::clamp(surface_.specular_glare_ratio * 0.45, 0.0, 0.35);
    return std::clamp(base_mu * (1.0 - glare_penalty), 0.12, 1.0);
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
        // Vision-Physics Consistency: high-confidence physical targets coast gracefully through detector dropouts
        tr.coasting_frames++;
        const double decay = (tr.existence_prob > 0.75 && tr.coasting_frames <= 6) ? 0.992 : 0.980;
        tr.existence_prob *= decay;
        if (tr.existence_prob < 0.15) tr.active = false;
    }
}

double SafetyWorldKernel::ingestPenumbraProfile(const double* profile, std::size_t count) noexcept {
    const auto res = penumbra_radar_.update(profile, count);
    last_penumbra_prob_ = res.hidden_motion_prob;
    return last_penumbra_prob_;
}

bool SafetyWorldKernel::ingestObservation(const as_observation_t& obs) noexcept {
    total_obs_++;
    if (obs.snr_db < 4.0) { isolated_faults_++; return false; }

    Mat<3, 1> z{};
    z(0,0)=obs.pos_xyz[0]; z(1,0)=obs.pos_xyz[1]; z(2,0)=obs.pos_xyz[2];
    Mat<3, 3> R_meas = Mat<3, 3>::zero();
    const bool has_cov = (obs.cov_3x3[0] > 0.0 && obs.cov_3x3[4] > 0.0 && obs.cov_3x3[8] > 0.0);
    if (has_cov) {
        for (std::size_t i = 0; i < 9; ++i) R_meas.m[i] = obs.cov_3x3[i];
    } else {
        const double snr_scale = std::clamp(20.0 / std::max(4.0, obs.snr_db), 0.5, 3.0);
        if (obs.sensor == AS_SENSOR_CAMERA_3D) {
            R_meas(0,0) = 0.65 * snr_scale; R_meas(1,1) = 0.12 * snr_scale; R_meas(2,2) = 0.25 * snr_scale;
        } else if (obs.sensor == AS_SENSOR_RADAR_4D) {
            R_meas(0,0) = 0.14 * snr_scale; R_meas(1,1) = 0.45 * snr_scale; R_meas(2,2) = 0.50 * snr_scale;
        } else {
            R_meas(0,0) = 0.08 * snr_scale; R_meas(1,1) = 0.08 * snr_scale; R_meas(2,2) = 0.10 * snr_scale;
        }
    }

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
        tr.coasting_frames = 0;
        return true;
    }

    // Reject unphysical jumps / phantom ghost detections near existing tracks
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
            tr.coasting_frames = 0;
            return true;
        }
    }
    return false;
}

double SafetyWorldKernel::computeCollisionProb3s(const Track& tr, double ego_speed_mps, double stop_dist_m, bool& out_in_lane) const noexcept {
    double max_p = 0.0;
    out_in_lane = false;
    const double half_w = lane_.valid ? std::max(0.8, lane_.half_width_m) : 1.85;

    for (int step = 1; step <= 15; ++step) {
        const double t = step * 0.2;
        const double rx = tr.x(0,0) + (tr.x(3,0) - ego_speed_mps) * t;
        const double ry = tr.x(1,0) + tr.x(4,0) * t;
        const double lane_y = evalLaneCenterY(std::max(0.0, rx));
        const double lat_offset = ry - lane_y;

        if (rx > 0.0 && std::abs(lat_offset) <= half_w) {
            out_in_lane = true;
        }

        const double vx = std::max(0.6, tr.P(0,0) + tr.P(3,3) * t * t + 4.5);
        const double vy = std::max(0.4, tr.P(1,1) + tr.P(4,4) * t * t + 1.8);
        double p = tr.existence_prob * std::exp(-0.5 * ((rx*rx)/vx + (lat_offset*lat_offset)/vy));

        if (rx > 0.0 && std::abs(lat_offset) <= half_w && rx < stop_dist_m) {
            const double rss_factor = 1.0 + 0.35 * (1.0 - rx / std::max(1.0, stop_dist_m));
            p *= rss_factor;
        } else if (lane_.valid && std::abs(lat_offset) > half_w * 1.35) {
            p *= 0.35;
        }

        if (p > max_p) max_p = p;
    }
    return std::clamp(max_p, 0.0, 1.0);
}

double SafetyWorldKernel::computeOcclusionGhostRisk(double ego_speed_mps, double eff_mu, double& out_rec_speed) noexcept {
    double max_ghost_risk = 0.0;
    constexpr double G = 9.81;
    constexpr double T_REACT = 0.35;
    constexpr double GHOST_PED_SPEED = 1.5;
    const double a_brake = std::max(1.2, eff_mu * G);
    const double half_w = lane_.valid ? std::max(0.8, lane_.half_width_m) : 1.85;
    out_rec_speed = std::max(0.0, ego_speed_mps);

    for (auto& tr : tracks_) {
        tr.casts_occlusion = false;
        if (!tr.active) continue;
        const double ox = tr.x(0,0);
        const double oy = tr.x(1,0);
        const double ovx = tr.x(3,0);
        const double lane_y = evalLaneCenterY(std::max(0.0, ox));
        const double lat_dist = std::abs(oy - lane_y);

        if (ox > 3.0 && ox < 45.0 && std::abs(ovx) < 2.5 && lat_dist > half_w * 0.8 && lat_dist < half_w + 3.2) {
            tr.casts_occlusion = true;
            const double lateral_gap = std::max(0.2, lat_dist - half_w);
            const double t_emerge = lateral_gap / GHOST_PED_SPEED;
            const double t_ego_reach = (ego_speed_mps > 0.5) ? (ox / ego_speed_mps) : 99.0;

            const double v_safe = a_brake * (-T_REACT + std::sqrt(T_REACT * T_REACT + (2.0 * ox) / a_brake));
            if (v_safe < out_rec_speed) out_rec_speed = std::max(2.0, v_safe);

            if (ego_speed_mps > v_safe && std::abs(t_ego_reach - t_emerge) < 2.2) {
                const double speed_excess = (ego_speed_mps - v_safe) / std::max(1.0, ego_speed_mps);
                const double risk = tr.existence_prob * std::clamp(0.45 + 0.85 * speed_excess, 0.0, 1.0);
                if (risk > max_ghost_risk) max_ghost_risk = risk;
            }
        }
    }
    return std::clamp(max_ghost_risk, 0.0, 1.0);
}

void SafetyWorldKernel::evaluate(double ego_speed_mps, as_diagnostics_t& diag) noexcept {
    const auto t0 = std::chrono::steady_clock::now();
    diag = as_diagnostics_t{};
    constexpr double T_REACT_SEC = 0.35;
    constexpr double G = 9.81;
    const double eff_mu = computeEffectiveFriction();
    const double a_max_brake = std::max(1.2, eff_mu * G);
    const double v_pos = std::max(0.0, ego_speed_mps);

    diag.effective_friction_mu = eff_mu;
    diag.required_stopping_dist_m = (v_pos * T_REACT_SEC) + (v_pos * v_pos) / (2.0 * a_max_brake);

    for (auto& tr : tracks_) {
        if (!tr.active) continue;
        diag.active_objects++;
        tr.collision_prob_3s = computeCollisionProb3s(tr, ego_speed_mps, diag.required_stopping_dist_m, tr.in_ego_lane);
        if (tr.collision_prob_3s > diag.max_collision_prob) diag.max_collision_prob = tr.collision_prob_3s;
    }

    const double geom_ghost = computeOcclusionGhostRisk(ego_speed_mps, eff_mu, diag.recommended_max_speed_mps);
    diag.occlusion_ghost_risk = std::max(geom_ghost, last_penumbra_prob_);
    if (last_penumbra_prob_ > 0.45) diag.recommended_max_speed_mps = std::min(diag.recommended_max_speed_mps, 6.0);

    diag.isolated_faults = isolated_faults_;
    const double fault_rate = (total_obs_ > 0) ? (static_cast<double>(isolated_faults_) / total_obs_) : 0.0;
    diag.integrity_score = std::clamp(1.0 - 0.85 * fault_rate, 0.0, 1.0);

    const double combined_risk = std::max(diag.max_collision_prob, diag.occlusion_ghost_risk);
    if (combined_risk > 0.72 || diag.integrity_score < 0.55) diag.status = AS_SAFETY_CRITICAL_MRM;
    else if (isolated_faults_ > 0 || diag.occlusion_ghost_risk > 0.45) diag.status = AS_SAFETY_SENSOR_ISOLATED;
    else diag.status = AS_SAFETY_NOMINAL;

    const auto t1 = std::chrono::steady_clock::now();
    diag.cycle_latency_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
}

std::size_t SafetyWorldKernel::exportObjects(as_tracked_object_t* out, std::size_t max_count) const noexcept {
    if (!out || max_count == 0) return 0;
    std::size_t n = 0;
    for (const auto& tr : tracks_) {
        if (!tr.active) continue;
        if (n >= max_count) break;
        as_tracked_object_t o{};
        o.id = tr.id;
        for (int i = 0; i < 6; ++i) o.state_6d[i] = tr.x(i, 0);
        o.pos_std_xyz[0] = std::sqrt(std::max(0.0, tr.P(0, 0)));
        o.pos_std_xyz[1] = std::sqrt(std::max(0.0, tr.P(1, 1)));
        o.pos_std_xyz[2] = std::sqrt(std::max(0.0, tr.P(2, 2)));
        o.existence_prob = tr.existence_prob;
        o.collision_prob_3s = tr.collision_prob_3s;
        o.fault_strikes = tr.fault_strikes;
        o.coasting_frames = tr.coasting_frames;
        o.in_ego_lane = tr.in_ego_lane ? 1 : 0;
        o.casts_occlusion = tr.casts_occlusion ? 1 : 0;
        out[n++] = o;
    }
    return n;
}

} // namespace aethersafe
