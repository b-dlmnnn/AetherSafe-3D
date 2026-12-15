#include "aethersafe/penumbra_radar.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>

int main() {
    using namespace aethersafe;

    // 1. Cloud / Global Brightness Drop Test -> Must be REJECTED (prob == 0)
    {
        PenumbraCornerRadar radar;
        double prof[64];
        for (int i = 0; i < 64; ++i) prof[i] = (i < 32) ? 0.60 : 0.65;
        for (int s = 0; s < 5; ++s) {
            for (int i = 0; i < 64; ++i) prof[i] -= 0.02;
            auto d = radar.update(prof, 64, 0.05, 6.0, 0.0);
            assert(d.hidden_motion_prob == 0.0);
            assert(d.target_class == PENUMBRA_NONE);
        }
    }

    // 2. Stationary Streetlight AC Flicker & Tree-Leaf Jitter Test -> Must be REJECTED
    {
        PenumbraCornerRadar radar;
        double prof[64];
        for (int step = 0; step < 8; ++step) {
            double flicker = (step % 2 == 0) ? 0.06 : 0.0; // Single-frame AC flicker spike
            double jitter_pos = (step % 2 == 0) ? 20.0 : 28.0;
            for (int i = 0; i < 64; ++i) {
                double p = 0.30 + ((i > 25 && i < 38) ? flicker : 0.0);
                if (std::abs(i - jitter_pos) < 3.0) p -= 0.03;
                prof[i] = p;
            }
            auto d = radar.update(prof, 64, 0.05, 6.0, 0.0);
            assert(d.hidden_motion_prob == 0.0);
        }
    }

    // 3. Daytime Walking Human Shadow Wavefront (~1.6 m/s) -> Must be DETECTED as PENUMBRA_HUMAN
    {
        PenumbraCornerRadar radar;
        double prof[64];
        for (int i = 0; i < 64; ++i) prof[i] = 0.55 + 0.02 * std::cos(i * 0.15);
        radar.update(prof, 64, 0.05, 6.4, 0.0);
        radar.update(prof, 64, 0.05, 6.4, 0.0);

        PenumbraDiagnostics last{};
        for (int step = 1; step <= 6; ++step) {
            double edge = 10.0 + step * 0.8; // 0.08 m per 0.05 s = 1.6 m/s
            for (int i = 0; i < 64; ++i) {
                double base = 0.55 + 0.02 * std::cos(i * 0.15);
                prof[i] = (i < edge) ? (base - 0.04) : base;
            }
            last = radar.update(prof, 64, 0.05, 6.4, 0.0);
        }
        assert(last.hidden_motion_prob > 0.45);
        assert(last.target_class == PENUMBRA_HUMAN);
        assert(last.shadow_speed_mps >= 0.8 && last.shadow_speed_mps <= 3.0);
    }

    // 4. Pitch-Darkness / Low-Light Approaching Corner Vehicle Headlight Glow (~6.0 m/s) -> Must be DETECTED as PENUMBRA_VEHICLE
    {
        PenumbraCornerRadar radar;
        double prof[64];
        // Near-pitch-dark baseline (~0.015 luminance)

        for (int i = 0; i < 64; ++i) prof[i] = 0.015;
        radar.update(prof, 64, 0.05, 6.4, 0.0);
        radar.update(prof, 64, 0.05, 6.4, 0.0);

        PenumbraDiagnostics last{};
        for (int step = 1; step <= 6; ++step) {
            double beam_edge = 8.0 + step * 3.0;
            for (int i = 0; i < 64; ++i) {
                prof[i] = (i < beam_edge) ? 0.045 : 0.015;
            }
            last = radar.update(prof, 64, 0.05, 6.4, 0.0);
        }
        assert(last.hidden_motion_prob > 0.45);
        assert(last.target_class == PENUMBRA_VEHICLE);
        assert(last.shadow_speed_mps > 3.0 && last.shadow_speed_mps <= 15.0);
    }

    std::printf("[PASS] PenumbraCornerRadar pitch-darkness Anscombe mode, streetlight flicker rejection & human/vehicle gating verified.\n");
    return 0;
}
