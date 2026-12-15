#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace aethersafe {

enum PenumbraTargetClass : int {
    PENUMBRA_NONE = 0,
    PENUMBRA_HUMAN = 1,    // 0.8 - 3.0 m/s coherent directional shadow/reflection wavefront
    PENUMBRA_VEHICLE = 2   // 3.0 - 15.0 m/s coherent directional shadow/headlight wavefront
};

struct PenumbraDiagnostics {
    double penumbra_energy;      // Variance-stabilized wavefront energy
    double hidden_motion_prob;   // Probability of valid human/vehicle NLOS motion
    double shadow_speed_mps;     // Estimated ego-compensated wavefront speed [m/s]
    int lateral_direction;       // -1 = left, +1 = right, 0 = none
    int target_class;            // PenumbraTargetClass
};

// Zero-heap Non-Line-of-Sight (NLOS) Penumbra & Headlight-Glow Corner Radar:
// 1) Anscombe photon shot-noise stabilization -> superior SNR in low-light & pitch darkness
// 2) Dual-polarity detection -> tracks dark shadows (day) AND advancing headlight glow/reflections (pitch dark)
// 3) 3-tap temporal median + spatial mean subtraction -> rejects 50/60Hz streetlight flicker, clouds & leaf jitter
class PenumbraCornerRadar {
public:
    static constexpr std::size_t MAX_BINS = 128;

    void reset() noexcept {
        history_count_ = 0;
        has_prev_delta_ = false;
        prev_centroid_bin_ = 0.0;
        coherent_frames_ = 0;
        prev_dir_ = 0;
        for (std::size_t i = 0; i < MAX_BINS; ++i) {
            hist0_[i] = 0.0;
            hist1_[i] = 0.0;
            baseline_[i] = 0.0;
            fast_ema_[i] = 0.0;
        }
    }

    PenumbraDiagnostics update(
        const double* luminance_profile,
        std::size_t count,
        double dt_s = 0.05,
        double span_meters = 6.0,
        double ego_lateral_speed_mps = 0.0
    ) noexcept {
        PenumbraDiagnostics out{0.0, 0.0, 0.0, 0, PENUMBRA_NONE};
        if (!luminance_profile || count < 8 || dt_s <= 1e-4) return out;
        const std::size_t n = (count > MAX_BINS) ? MAX_BINS : count;

        // 1. Anscombe Variance-Stabilizing Transform (equalizes Poisson shot noise in pitch dark & low light)
        double anscombe[MAX_BINS]{};
        double spatial_mean = 0.0;
        std::size_t saturated_bins = 0;

        for (std::size_t i = 0; i < n; ++i) {
            const double v = (luminance_profile[i] < 0.0) ? 0.0 : ((luminance_profile[i] > 1.0) ? 1.0 : luminance_profile[i]);
            if (v > 0.96) ++saturated_bins;
            // Scale to photon-count domain (~255) before Anscombe transform, then normalize
            const double photons = v * 255.0;
            anscombe[i] = (2.0 * std::sqrt(photons + 0.375)) / 32.0;
            spatial_mean += anscombe[i];
        }

        // Reject blinding direct high-beam glare saturation (>65% of sensor saturated)
        if (saturated_bins > (n * 65) / 100) {
            coherent_frames_ = 0;
            has_prev_delta_ = false;
            return out;
        }

        // Global cloud / uniform ambient shift rejection
        spatial_mean /= static_cast<double>(n);
        double norm_prof[MAX_BINS]{};
        for (std::size_t i = 0; i < n; ++i) {
            norm_prof[i] = anscombe[i] - spatial_mean;
        }

        // 2. 3-Tap Temporal Median Filter (eliminates 50/60Hz streetlight AC flicker & impulse noise)
        if (history_count_ == 0) {
            for (std::size_t i = 0; i < n; ++i) {
                hist0_[i] = norm_prof[i];
                hist1_[i] = norm_prof[i];
                baseline_[i] = norm_prof[i];
                fast_ema_[i] = norm_prof[i];
            }
            history_count_ = 1;
            return out;
        }

        double med_prof[MAX_BINS]{};
        for (std::size_t i = 0; i < n; ++i) {
            med_prof[i] = median3(hist1_[i], hist0_[i], norm_prof[i]);
            hist1_[i] = hist0_[i];
            hist0_[i] = norm_prof[i];
        }

        if (history_count_ == 1) {
            for (std::size_t i = 0; i < n; ++i) {
                baseline_[i] = med_prof[i];
                fast_ema_[i] = med_prof[i];
            }
            history_count_ = 2;
            return out;
        }

        // 3. Dual-Polarity Wavefront Extraction (captures both shadow drops & pitch-dark headlight glow)
        double weighted_bin_sum = 0.0;
        double total_diff = 0.0;
        double left_energy = 0.0;
        double right_energy = 0.0;
        const std::size_t mid = n / 2;

        for (std::size_t i = 0; i < n; ++i) {
            const double x = med_prof[i];
            fast_ema_[i] = 0.50 * x + 0.50 * fast_ema_[i];
            const double diff = std::abs(fast_ema_[i] - baseline_[i]);
            baseline_[i] = 0.93 * baseline_[i] + 0.07 * fast_ema_[i];

            total_diff += diff;
            weighted_bin_sum += static_cast<double>(i) * diff;
            if (i < mid) left_energy += diff;
            else right_energy += diff;
        }

        const double mean_delta = total_diff / static_cast<double>(n);
        out.penumbra_energy = mean_delta;
        if (mean_delta < 0.0022) {
            has_prev_delta_ = false;
            coherent_frames_ = 0;
            return out;
        }

        const double centroid_bin = weighted_bin_sum / (total_diff + 1e-12);
        const double meters_per_bin = span_meters / static_cast<double>(n);

        if (has_prev_delta_) {
            const double raw_vel = ((centroid_bin - prev_centroid_bin_) * meters_per_bin) / dt_s;
            const double ego_comp_vel = raw_vel - ego_lateral_speed_mps;
            const double abs_speed = std::abs(ego_comp_vel);
            const int cur_dir = (ego_comp_vel > 0.25) ? 1 : ((ego_comp_vel < -0.25) ? -1 : 0);

            // 4. Coherent Traveling Wavefront Gate (0.8 - 15.0 m/s human & vehicle band)
            if (cur_dir != 0 && cur_dir == prev_dir_ && abs_speed >= 0.8 && abs_speed <= 15.0) {
                ++coherent_frames_;
            } else if (cur_dir != 0) {
                coherent_frames_ = 1;
            } else {
                coherent_frames_ = 0;
            }
            prev_dir_ = cur_dir;

            if (coherent_frames_ >= 2 && abs_speed >= 0.8 && abs_speed <= 15.0) {
                out.shadow_speed_mps = abs_speed;
                out.lateral_direction = (left_energy > right_energy * 1.1) ? -1 : ((right_energy > left_energy * 1.1) ? 1 : cur_dir);
                out.target_class = (abs_speed <= 3.0) ? PENUMBRA_HUMAN : PENUMBRA_VEHICLE;
                const double energy_score = (mean_delta - 0.0022) / 0.014;
                out.hidden_motion_prob = (energy_score < 0.0) ? 0.0 : ((energy_score > 1.0) ? 1.0 : energy_score);
            }
        }

        prev_centroid_bin_ = centroid_bin;
        has_prev_delta_ = true;
        return out;
    }

private:
    static double median3(double a, double b, double c) noexcept {
        if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
        if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
        return c;
    }

    int history_count_ = 0;
    bool has_prev_delta_ = false;
    double prev_centroid_bin_ = 0.0;
    int coherent_frames_ = 0;
    int prev_dir_ = 0;
    double hist0_[MAX_BINS]{};
    double hist1_[MAX_BINS]{};
    double baseline_[MAX_BINS]{};
    double fast_ema_[MAX_BINS]{};
};

} // namespace aethersafe
