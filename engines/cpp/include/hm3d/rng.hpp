#pragma once

#include <cmath>
#include <cstdint>

namespace hm3d {

// Deterministic SplitMix64 PRNG (bit-identical between C++20 and Rust engines).
class SplitMix64 {
public:
    explicit SplitMix64(uint64_t seed) : state_(seed) {}

    uint64_t next_u64() {
        uint64_t z = (state_ += 0x9E3779B97F4A7C15ULL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }

    // Uniform in [0, 1)
    double next_uniform() {
        return static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
    }

    // Box-Muller standard normal N(0, 1)
    double next_normal() {
        constexpr double kTwoPi = 6.28318530717958647692;
        double u1 = next_uniform();
        if (u1 < 1e-12) u1 = 1e-12;
        const double u2 = next_uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2);
    }

private:
    uint64_t state_;
};

}  // namespace hm3d
