#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace aethersafe {

struct PenumbraDiagnostics {
    double penumbra_energy;
    double hidden_motion_prob;
    int lateral_direction;
};

class PenumbraCornerRadar {
public:
    static constexpr std::size_t MAX_BINS = 128;

    void reset() noexcept {
        initialized_ = false;
        for (std::size_t i = 0; i < MAX_BINS; ++i) {
            baseline_[i] = 0.0;
            fast_ema_[i] = 0.0;
        }
    }

    PenumbraDiagnostics update(const double* luminance_profile, std::size_t count) noexcept {
        PenumbraDiagnostics out{0.0, 0.0, 0};
        if (!luminance_profile || count == 0) return out;
        const std::size_t n = (count > MAX_BINS) ? MAX_BINS : count;

        if (!initialized_) {
            for (std::size_t i = 0; i < n; ++i) {
                baseline_[i] = luminance_profile[i];
                fast_ema_[i] = luminance_profile[i];
            }
            initialized_ = true;
            return out;
        }

        double left_energy = 0.0;
        double right_energy = 0.0;
        const std::size_t mid = n / 2;

        for (std::size_t i = 0; i < n; ++i) {
            const double x = luminance_profile[i];
            fast_ema_[i] = 0.35 * x + 0.65 * fast_ema_[i];
            const double diff = std::abs(fast_ema_[i] - baseline_[i]);
            baseline_[i] = 0.96 * baseline_[i] + 0.04 * fast_ema_[i];

            if (i < mid) left_energy += diff;
            else right_energy += diff;
        }

        const double mean_delta = (left_energy + right_energy) / static_cast<double>(n);
        out.penumbra_energy = mean_delta;
        const double prob = (mean_delta - 0.0025) / 0.018;
        out.hidden_motion_prob = (prob < 0.0) ? 0.0 : ((prob > 1.0) ? 1.0 : prob);

        if (out.hidden_motion_prob > 0.35) {
            out.lateral_direction = (left_energy > right_energy * 1.15) ? -1 :
                                    ((right_energy > left_energy * 1.15) ? 1 : 0);
        }
        return out;
    }

private:
    bool initialized_ = false;
    double baseline_[MAX_BINS]{};
    double fast_ema_[MAX_BINS]{};
};

} // namespace aethersafe
