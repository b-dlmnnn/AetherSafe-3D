#pragma once
#include "aethersafe/aethersafe.h"
#include "aethersafe/math_se3.hpp"
#include "aethersafe/penumbra_radar.hpp"
#include <array>
#include <cstdint>

namespace aethersafe {
class SafetyWorldKernel {
public:
    static constexpr std::size_t MAX_TRACKS = 64;
    struct Track {
        uint32_t id = 0; bool active = false;
        Mat<6, 1> x{}; Mat<6, 6> P = Mat<6, 6>::identity();
        double existence_prob = 0.0; double collision_prob_3s = 0.0;
        uint32_t fault_strikes = 0; uint32_t coasting_frames = 0;
        bool in_ego_lane = false; bool casts_occlusion = false;
    };
    void reset() noexcept;
    void setLaneCorridor(const as_lane_corridor_t& lane) noexcept;
    void setRoadSurface(const as_road_surface_t& surface) noexcept;
    void stepMotion(const as_ego_motion_t& motion) noexcept;
    bool ingestObservation(const as_observation_t& obs) noexcept;
    double ingestPenumbraProfile(const double* profile, std::size_t count) noexcept;
    void evaluate(double ego_speed_mps, as_diagnostics_t& diag) noexcept;
    std::size_t exportObjects(as_tracked_object_t* out, std::size_t max_count) const noexcept;
private:
    std::array<Track, MAX_TRACKS> tracks_{};
    as_lane_corridor_t lane_{0.0, 0.0, 0.0, 0.0, 1.85, 0};
    as_road_surface_t surface_{AS_SURFACE_DRY, 0.85, 0.0};
    PenumbraCornerRadar penumbra_radar_{};
    double last_penumbra_prob_ = 0.0;
    uint32_t next_id_ = 1, total_obs_ = 0, isolated_faults_ = 0;
    double evalLaneCenterY(double x) const noexcept;
    double computeEffectiveFriction() const noexcept;
    double computeCollisionProb3s(const Track& tr, double ego_speed_mps, double stop_dist_m, bool& out_in_lane) const noexcept;
    double computeOcclusionGhostRisk(double ego_speed_mps, double eff_mu, double& out_rec_speed) noexcept;
};
}
