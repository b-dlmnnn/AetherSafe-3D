#pragma once
#include "aethersafe/aethersafe.h"
#include "aethersafe/math_se3.hpp"
#include <array>
#include <cstdint>

namespace aethersafe {
class SafetyWorldKernel {
public:
    static constexpr std::size_t MAX_TRACKS = 64;
    struct Track {
        uint32_t id = 0; bool active = false;
        Mat<6, 1> x{}; Mat<6, 6> P = Mat<6, 6>::identity();
        double existence_prob = 0.0; double collision_prob_3s = 0.0; uint32_t fault_strikes = 0;
    };
    void reset() noexcept;
    void stepMotion(const as_ego_motion_t& motion) noexcept;
    bool ingestObservation(const as_observation_t& obs) noexcept;
    void evaluate(double ego_speed_mps, as_diagnostics_t& diag) noexcept;
    std::size_t exportObjects(as_tracked_object_t* out, std::size_t max_count) const noexcept;
private:
    std::array<Track, MAX_TRACKS> tracks_{};
    uint32_t next_id_ = 1, total_obs_ = 0, isolated_faults_ = 0;
    double computeCollisionProb3s(const Track& tr, double ego_speed_mps) const noexcept;
};
}
